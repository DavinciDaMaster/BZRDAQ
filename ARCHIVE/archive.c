#include "clock.h"
#include "can.h"
#include "timer.h"
// ==============================================================================
// TEST CONFIGURATION SWITCH
// Set to 0 to flash the MASTER DATALOGGER (Blinks RED when sending Sync)
// Set to 1 to flash the SLAVE SENSOR NODE (Cycles B->G->R when receiving Sync)
// ==============================================================================
#define NODE_MODE 1

// --- GPIO & RCC REGISTERS FOR ARGB LED ON PORT B ---
#define RCC_BASE           0x40021000
#define RCC_APB2PCENR      (*((volatile uint32_t *)(RCC_BASE + 0x18)))

#define GPIOB_BASE         0x40010C00
#define GPIOB_CRH          (*((volatile uint32_t *)(GPIOB_BASE + 0x04)))
#define GPIOB_BSHR         (*((volatile uint32_t *)(GPIOB_BASE + 0x10)))
#define GPIOA_BASE         0x40010800
#define GPIOA_CRL          (*((volatile uint32_t *)(GPIOA_BASE + 0x00)))
#define GPIOA_BSHR         (*((volatile uint32_t *)(GPIOA_BASE + 0x10)))

// Pin assignments on Port B (Safe from SWIO/SWCLK debug pins!)
#define LED_PIN_BLUE        12
#define LED_PIN_GREEN       13
#define LED_PIN_RED         14
// UART TX on PA9 (for debugging)
#define LED_TRANSMIT_PIN      9

// --- ATOMIC COMMON ANODE LED MACROS ---
// Driving LOW (Upper 16 bits of BSHR) sinks current -> Turns LED ON
#define LED_BLUE_ON()      (GPIOB_BSHR = (1 << (LED_PIN_BLUE + 16)))
#define LED_GREEN_ON()     (GPIOB_BSHR = (1 << (LED_PIN_GREEN + 16)))
#define LED_RED_ON()       (GPIOB_BSHR = (1 << (LED_PIN_RED + 16)))

// Driving HIGH (Lower 16 bits of BSHR) stops current -> Turns LED OFF
#define LED_BLUE_OFF()     (GPIOB_BSHR = (1 << LED_PIN_BLUE))
#define LED_GREEN_OFF()    (GPIOB_BSHR = (1 << LED_PIN_GREEN))
#define LED_RED_OFF()      (GPIOB_BSHR = (1 << LED_PIN_RED))

// Turns all 3 colors OFF simultaneously
#define LED_ALL_OFF()      (GPIOB_BSHR = (1 << LED_PIN_BLUE) | (1 << LED_PIN_GREEN) | (1 << LED_PIN_RED))

static uint8_t color_state = 0;

void LED_Init(void) {
    // 1. Enable GPIOB AND Clock
    RCC_APB2PCENR |= (1 << 3);

    // 2. Configure PB12, PB13, PB14 as Push-Pull Outputs (Max 50MHz -> Mode 0x03)
    // Clear the 4-bit configuration nibbles for pins 12, 13, and 14
    GPIOB_CRH &= ~((0xF << 16) | (0xF << 20) | (0xF << 24));
    // Set each nibble to 0b0011 (0x3)
    GPIOB_CRH |=  ((0x3 << 16) | (0x3 << 20) | (0x3 << 24));

    // 3. Ensure all LEDs start in the OFF state
    LED_ALL_OFF();
}

// Simple software delay (~1ms per tick at 72MHz)
void Delay_ms(volatile uint32_t ms) {
    uint32_t start = Millis();
    
}

CAN_Frame_TypeDef tx_frame;
volatile uint32_t sync_pulses_received = 0;
volatile uint32_t sensor_packets_received = 0;
volatile float    simulated_sensor_val = 1.0f;

int main(void) {
    // Initialize Clock, CAN Peripheral, and RGB LED Pins
    SystemClock_72MHz_Init();
    LED_Init();

    LED_BLUE_ON();
    CAN_Init();
    LED_GREEN_ON();
    Delay_ms(500);
    LED_ALL_OFF();

#if (NODE_MODE == 0)
    // =========================================================================
    // MASTER DATALOGGER BEHAVIOR
    tx_frame.id = SYNC_PULSE;  
    tx_frame.length = 0;       

    CAN_Frame_TypeDef rx_frame;

    while(1) {
        // 1. Turn Red ON right before initiating the network burst
        LED_ALL_OFF();
        LED_RED_ON();
        
        // 2. Fire the Master Sync Pulse onto the bus and update LED state to Green if successful
        if (CAN_Transmit(&tx_frame) >= 0) {
            LED_ALL_OFF();
            LED_GREEN_ON();
        } else {
            LED_RED_ON(); // If transmission failed, keep Red ON
        }
        
        // 3. Keep Red illuminated during the 10ms slave arbitration/response window
        Delay_ms(1); 

        // 4. Check for incoming sensor payloads from Slave nodes
        while (CAN_Receive(&rx_frame, 0)) {
            if (rx_frame.id == IMU_ACCEL) {
                sensor_packets_received++; 
                LED_ALL_OFF();
                LED_BLUE_ON(); // Indicate successful reception of a sensor packet
                 // Briefly illuminate Blue LED
            }
        }

        // Wait ~500ms before sending the next heartbeat
        Delay_ms(900);
    }

#else
    // === SLAVE SENSOR NODE BEHAVIOR ===
    tx_frame.id = IMU_ACCEL;   
    tx_frame.length = 4;
    // The slave main loop sleeps; 100% of the logic runs inside the CAN ISR!
    while(1) {
        // __WFI(); 
    }
#endif
}

// === HARDWARE INTERRUPT ROUTINE (Fires ONLY when a message hits FIFO 0) ===

__attribute__((interrupt("WCH-Interrupt-fast"))) 
void USB_LP_CAN1_RX0_IRQHandler(void) {
    CAN_Frame_TypeDef irq_rx_frame;

    if (CAN_Receive(&irq_rx_frame, 0)) {
        if (CAN_Is_Sync(&irq_rx_frame)) {
            sync_pulses_received++; 

#if (NODE_MODE == 1)
            // --- SLAVE BEHAVIOR: Respond with Data & Cycle RGB LED ---
            
            // 1. Clear previous color
            LED_ALL_OFF();
            
            // 2. Illuminate the next color in the sequence
            if (color_state == 0){
                LED_ALL_OFF();
                LED_BLUE_ON();
            } else if (color_state == 1){
                LED_ALL_OFF();
                LED_GREEN_ON();
            } else if (color_state == 2){
                LED_ALL_OFF();
                LED_RED_ON();
            }
            // 3. Advance state machine: 0 -> 1 -> 2 -> 0...
            color_state = (color_state + 1) % 3;

            // 4. Increment and transmit our simulated float payload
            simulated_sensor_val += 0.5f; 
            uint8_t* byte_ptr = (uint8_t*)&simulated_sensor_val;
            tx_frame.data[0] = byte_ptr[0];
            tx_frame.data[1] = byte_ptr[1];
            tx_frame.data[2] = byte_ptr[2];
            tx_frame.data[3] = byte_ptr[3];

            CAN_Transmit(&tx_frame);
#endif
        }
    }
}

