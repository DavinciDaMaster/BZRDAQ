#include "clock.h"
#include "can.h"
#include "timer.h"
#include "led.h"

// ==============================================================================
// 1. MULTI-NODE CONFIGURATION
// Define how many distinct frames this specific board needs to broadcast
// ==============================================================================
#define NUM_TX_MESSAGES 1
CAN_Frame_TypeDef tx_queue[NUM_TX_MESSAGES];

// --- TIMING & DIAGNOSTIC TRACKING ---
volatile uint32_t last_sync_time = 0;
uint32_t last_stuck_alert_time = 0;
uint8_t  stuck_alert_active = 0;

const uint32_t SYNC_TIMEOUT_MS = 20; // Network dead if no Master sync for 20ms
const uint32_t STUCK_ALERT_DURATION_MS = 500; // If a mailbox is aborted, keep the red LED on for 500ms

// --- HARDWARE LED STATE MACHINE ---
typedef enum {
    LED_STATE_OFF = 0,
    LED_STATE_HEALTHY,       // Green Breathe (Sync OK)
    LED_STATE_SYNC_TIMEOUT,  // Red Blink (Sync Missing)
    LED_STATE_BUS_STUCK      // Red Breathe (Mailbox Aborted)
} LED_State_t;

LED_State_t current_led_state = LED_STATE_OFF;

// --- GPIO REGISTER DEFINITIONS FOR ARGB LED (PORT B) ---
#define RCC_BASE           0x40021000
#define RCC_APB2PCENR      (*((volatile uint32_t *)(RCC_BASE + 0x18)))
#define GPIOB_BASE         0x40010C00
#define GPIOB_CRH          (*((volatile uint32_t *)(GPIOB_BASE + 0x04)))
#define GPIOB_BSHR         (*((volatile uint32_t *)(GPIOB_BASE + 0x10)))

#define LED_PIN_BLUE       12
#define LED_PIN_GREEN      13
#define LED_PIN_RED        14

#define LED_BLUE_ON()      (GPIOB_BSHR = (1 << (LED_PIN_BLUE + 16)))
#define LED_GREEN_ON()     (GPIOB_BSHR = (1 << (LED_PIN_GREEN + 16)))
#define LED_RED_ON()       (GPIOB_BSHR = (1 << (LED_PIN_RED + 16)))
#define LED_ALL_OFF()      (GPIOB_BSHR = (1 << LED_PIN_BLUE) | (1 << LED_PIN_GREEN) | (1 << LED_PIN_RED))


// Function Prototypes
void Node_Hardware_Init(void);
void Node_Task_Update(void);
void Update_Diagnostic_LEDs(void);
void set_LED_State(LED_State_t new_state); 


// === SYSTEM MAIN === 
int main(void) {
    // 1. Boot System Infrastructure
    SystemClock_72MHz_Init();
    Timer_Init(); // This starts the 1ms hardware interrupts for our timebase!
    CAN_Init();

    // 2. Boot User-Specific Hardware (Sensors & LEDs)
    Node_Hardware_Init();
    

    while(1) {
        // --- SYSTEM MAINTENANCE ---
        // Prune any frame stuck in arbitration > 20ms. 
        // If CAN_Prune returns > 0, mailboxes were cleared, so trigger the stuck alert LED
        if (CAN_Prune_Mailboxes(20) > 0) {
            stuck_alert_active = 1;
            last_stuck_alert_time = millis();
        }

        // --- DIAGNOSTICS ---
        Update_Diagnostic_LEDs();

        // --- USER TASKS ---
        Node_Task_Update();
    }
}


// --- USER ZONE 1: HARDWARE SETUP ---

void Node_Hardware_Init(void) {
    // 1. Initialize the ARGB LED pins
    TIM1_red_Init();
    TIM1_green_Init();
    
    // 2. Initialize magnetic encoders or here
    // ...

    // 3. Pre-configure the IDs for the multiple frames we intend to send
    tx_queue[0].id = WAL_SPEED;
    tx_queue[0].length = 4;
    
}



// --- USER ZONE 2: MAIN LOOP TASKS (Background Data Preparation) ---

void Node_Task_Update(void) {
    // Continuously read physical sensors in the background at maximum speed
    uint16_t speed_val = 0XFA51;  // e.g., Speed calculated from hall effect
    uint16_t angle_val = 0X7117; // e.g., Tie-rod geometry from SPI magnetic encoder
    
    // Load Sensor 1 into Frame 0 Bytes 1-2
    uint8_t* ptr_speed = (uint8_t*)&speed_val;

    //__disable_irq(); // Disable interrupts to prevent tearing while updating the tx_queue
    tx_queue[0].data[0] = ptr_speed[0];
    tx_queue[0].data[1] = ptr_speed[1];
    
    // Load Sensor 2 into Frame 0 Bytes 3-4
    uint8_t* ptr_angle = (uint8_t*)&angle_val;
    tx_queue[0].data[3] = ptr_angle[0];
    tx_queue[0].data[4] = ptr_angle[1];
    //__enable_irq(); // Re-enable interrupts after updating the tx_queue
}



// === USER ZONE 3: DIAGNOSTIC LED ENGINE ===

void set_LED_State(LED_State_t new_state) {
    // Prevent constantly resetting the hardware timer if we are already in this state
    if (current_led_state == new_state) {
        return; 
    }

    // 1. Cleanly shut down current TIM1 operations before switching modes
    TIM1->CTLR1 &= ~TIM_CEN;                                      // Stop Timer
    TIM1->CCER &= ~(TIM_CC1E | TIM_CC1NE | TIM_CC2E | TIM_CC2NE); // Disable outputs
    TIM1->DMAINTENR &= ~(TIM_CC1IE | TIM_CC2IE);                  // Disable interrupts
    NVIC_DisableIRQ(TIM1_CC_IRQn);                                // Block ISR

    // 2. Boot up the requested hardware animation
    if (new_state == LED_STATE_HEALTHY) {
        TIM1_green_Breathe();
    } 
    else if (new_state == LED_STATE_SYNC_TIMEOUT) {
        TIM1_red_Blink();
    } 
    else if (new_state == LED_STATE_BUS_STUCK) {
        TIM1_red_Breathe();
    }

    current_led_state = new_state; // Update the current state tracker
}

void Update_Diagnostic_LEDs(void) {
    uint32_t current_time = millis();

    // RED Breathe (Mailbox Aborted)
    if(stuck_alert_active){
        set_LED_State(LED_STATE_BUS_STUCK);
        if(current_time - last_stuck_alert_time > STUCK_ALERT_DURATION_MS){
            stuck_alert_active = 0; // Clear the alert after the duration
        }
    }
    // RED Blink (Sync Missing)
    else if(current_time - last_sync_time > SYNC_TIMEOUT_MS){
        set_LED_State(LED_STATE_SYNC_TIMEOUT);
    }
    // GREEN Breathe (Sync OK)
    else{
        set_LED_State(LED_STATE_HEALTHY);
    }
}


// ==============================================================================
// USER ZONE 4: INCOMING CAN MESSAGE HANDLER (ISR)
// ==============================================================================
__attribute__((interrupt("WCH-Interrupt-fast"))) 
void USB_LP_CAN1_RX0_IRQHandler(void) {
    CAN_Frame_TypeDef rx_frame;

    if (CAN_Receive(&rx_frame, 0)) {
        
        // --- TDMA SYNCHRONIZATION REFLEX ---
        if (CAN_Is_Sync(&rx_frame)) {
            
            // 1. Immediately reset the timeout stopwatch! (Driven by TIM2 interrupts)
            last_sync_time = millis();
            
            // 2. Iterate through the array and fire all prepared sensor frames
            for (uint8_t i = 0; i < NUM_TX_MESSAGES; i++) {
                CAN_Transmit(&tx_queue[i]);
            }
        }
    }
}