#include "ch32fun.h"
#include "can.h"

// ==============================================================================
// 1. CONFIGURATION & STATE
// ==============================================================================
volatile uint32_t last_sync_time = 0;
uint32_t last_stuck_alert_time = 0;
uint8_t  stuck_alert_active = 0;

const uint32_t SYNC_TIMEOUT_MS = 20; 
const uint32_t STUCK_ALERT_DURATION_MS = 500; 

typedef enum {
    LED_STATE_OFF = 0,
    LED_STATE_HEALTHY,       
    LED_STATE_SYNC_TIMEOUT,  
    LED_STATE_BUS_STUCK      
} LED_State_t;

LED_State_t current_led_state = LED_STATE_OFF;

// Global frame ready to blast when triggered
CAN_Frame_TypeDef tx_frame;

// ==============================================================================
// 2. MILLIS() STOPWATCH (Locked to 8MHz)
// ==============================================================================
void Timer2_Stopwatch_Init(void) {
    RCC->APB1PCENR |= (1 << 0); 
    TIM2->PSC = 8 - 1;         // 8MHz / 8 = 1us tick
    TIM2->ATRLR = 0xFFFF;       
    TIM2->CTLR1 |= (1 << 0);    
}

uint32_t micros(void) {
    static uint32_t us_high = 0;
    static uint16_t last_cnt = 0;
    uint16_t current_cnt = TIM2->CNT; 
    
    if (current_cnt < last_cnt) us_high += 0x10000;
    last_cnt = current_cnt;
    
    return us_high + current_cnt;
}

uint32_t millis(void) {
    return micros() / 1000;
}

// ==============================================================================
// 3. PHYSICAL UART DRIVER (Locked to 8MHz @ 9600 Baud)
// ==============================================================================
void UART1_Debug_Init(void) {
    RCC->APB2PCENR |= (1 << 2) | (1 << 14); 
    GPIOA->CFGHR &= ~(0xF << 4); 
    GPIOA->CFGHR |=  (0xB << 4); 
    USART1->BRR = 833;          // 8MHz / 9600 Baud
    USART1->CTLR1 = (1 << 13) | (1 << 3); 
}

void UART1_SendString(const char* str) {
    while(*str) {
        while(!(USART1->STATR & (1 << 7))); 
        USART1->DATAR = *str++;
    }
}

void UART1_SendInt(uint32_t val) {
    char buffer[12];
    int i = 10;
    buffer[11] = '\0';
    if (val == 0) { UART1_SendString("0"); return; }
    while (val > 0 && i >= 0) { buffer[i--] = (val % 10) + '0'; val /= 10; }
    UART1_SendString(&buffer[i + 1]);
}

// ==============================================================================
// 4. SAFE HARDWARE PWM (Locked to 8MHz)
// ==============================================================================
void Safe_LED_PWM_Init(void) {
    RCC->APB2PCENR |= RCC_IOPBEN | RCC_AFIOEN | RCC_TIM1EN;
    GPIOB->CFGHR &= ~(0xFF << 20); 
    GPIOB->CFGHR |=  (0xBB << 20);
    
    TIM1->PSC = 8 - 1;         // 1MHz Timer
    TIM1->ATRLR = 999;         // 1kHz PWM Output
    
    TIM1->CHCTLR1 = (0x6 << 4) | (0x6 << 12) | TIM_OC1PE | TIM_OC2PE;
    TIM1->DMAINTENR = 0;
    NVIC_DisableIRQ(TIM1_CC_IRQn);
    
    // ONLY enable complementary channels to protect the PA9 UART Pin
    TIM1->CCER |= TIM_CC1NE | TIM_CC2NE; 

    TIM1->BDTR |= TIM_MOE;
    TIM1->CTLR1 |= TIM_ARPE | TIM_CEN;
    TIM1->SWEVGR |= TIM_UG;
    
    TIM1->CH1CVR = 0; 
    TIM1->CH2CVR = 0;
}

void Update_Diagnostic_LEDs(void) {
    uint32_t current_time = millis();

    if (stuck_alert_active) {
        current_led_state = LED_STATE_BUS_STUCK;
        if (current_time - last_stuck_alert_time > STUCK_ALERT_DURATION_MS) stuck_alert_active = 0; 
    }
    else if (current_time - last_sync_time > SYNC_TIMEOUT_MS) {
        current_led_state = LED_STATE_SYNC_TIMEOUT;
    }
    else {
        current_led_state = LED_STATE_HEALTHY;
    }

    static uint32_t last_anim_time = 0;
    if (current_time - last_anim_time >= 2) { 
        last_anim_time = current_time;
        
        static uint16_t anim_bright = 0;
        static uint8_t  anim_dir = 1;
        
        if(anim_dir) { if(++anim_bright >= 999) anim_dir = 0; }
        else         { if(--anim_bright <= 0)   anim_dir = 1; }
        
        if (current_led_state == LED_STATE_HEALTHY) {
            TIM1->CH1CVR = anim_bright; 
            TIM1->CH2CVR = 0;           
        }
        else {
            TIM1->CH1CVR = 0;           
            TIM1->CH2CVR = anim_bright; 
        }
    }
}

// ==============================================================================
// SYSTEM MAIN 
// ==============================================================================
int main(void) {
    Timer2_Stopwatch_Init(); 
    UART1_Debug_Init(); 
    Safe_LED_PWM_Init();
    
    // Physical hardware must be connected to transceiver!
    CAN_Init(); 
    
    tx_frame.id = WAL_SPEED; 
    tx_frame.length = 4;

    UART1_SendString("Waiting for Master Sync Pulse...\r\n");

    uint32_t last_debug_print_time = 0;

    while(1) {
        uint32_t current_time = millis();

        // 1. Pack dummy payload
        uint16_t speed_val = 0XFA51;  
        uint16_t angle_val = 0X7117; 
        
        tx_frame.data[0] = (speed_val >> 0) & 0xFF;
        tx_frame.data[1] = (speed_val >> 8) & 0xFF;
        tx_frame.data[2] = (angle_val >> 0) & 0xFF;
        tx_frame.data[3] = (angle_val >> 8) & 0xFF;

        // 2. Drive the state machine
        Update_Diagnostic_LEDs();

        // 3. Heartbeat monitor
        if (current_time - last_debug_print_time >= 500) {
            last_debug_print_time = current_time;
            UART1_SendString("Tick: "); 
            UART1_SendInt(current_time);
            UART1_SendString(" | State: "); 
            UART1_SendInt(current_led_state);
            UART1_SendString("\r\n");
        }
    }
}

// ==============================================================================
// INCOMING CAN ISR - THE HARDWARE TDMA TRIGGER
// ==============================================================================
void USB_LP_CAN1_RX0_IRQHandler(void) __attribute__((interrupt));

void USB_LP_CAN1_RX0_IRQHandler(void) {
    uint32_t rx_id;
    uint8_t rx_data[8];
    
    // Check if the interrupt was caused by a message pending in FIFO 0
    if (CAN1->RFIFO0 & CAN_RFIFO0_FMP0) {
        UART1_SendString("Interrupt Triggered due to FIFO receiving a message\r\n");

        // Pull the message out of the hardware buffer
        CAN_Receive(rx_data, &rx_id, 0);

        // IS THIS THE MASTER SYNC?
        if (rx_id == MASTER_SYNC_ID) {
            // 1. Update our watchdog timeout
            last_sync_time = millis();
            UART1_SendString("Sync pulse! Message sent\r\n");
            // 2. fire the queues message into the mailbox
            CAN_Transmit(&tx_frame);
        }
    }
}
// #include "ch32fun.h"
// #include "can.h"

// #define NUM_TX_MESSAGES 1
// CAN_Frame_TypeDef tx_queue[NUM_TX_MESSAGES];

// volatile uint32_t last_sync_time = 0;
// uint32_t last_stuck_alert_time = 0;
// uint8_t  stuck_alert_active = 0;

// const uint32_t SYNC_TIMEOUT_MS = 20; 
// const uint32_t STUCK_ALERT_DURATION_MS = 500; 

// typedef enum {
//     LED_STATE_OFF = 0,
//     LED_STATE_HEALTHY,       
//     LED_STATE_SYNC_TIMEOUT,  
//     LED_STATE_BUS_STUCK      
// } LED_State_t;

// LED_State_t current_led_state = LED_STATE_OFF;

// // ==============================================================================
// // 2. MILLIS() STOPWATCH (Locked to 8MHz)
// // ==============================================================================
// void Timer2_Stopwatch_Init(void) {
//     RCC->APB1PCENR |= (1 << 0); 
//     TIM2->PSC = 8 - 1;         // 8MHz / 8 = 1us tick
//     TIM2->ATRLR = 0xFFFF;       
//     TIM2->CTLR1 |= (1 << 0);    
// }

// uint32_t micros(void) {
//     static uint32_t us_high = 0;
//     static uint16_t last_cnt = 0;
//     uint16_t current_cnt = TIM2->CNT; 
    
//     if (current_cnt < last_cnt) us_high += 0x10000;
//     last_cnt = current_cnt;
    
//     return us_high + current_cnt;
// }

// uint32_t millis(void) {
//     return micros() / 1000;
// }

// // ==============================================================================
// // 3. PHYSICAL UART DRIVER (Locked to 8MHz @ 9600 Baud)
// // ==============================================================================
// void UART1_Debug_Init(void) {
//     RCC->APB2PCENR |= (1 << 2) | (1 << 14); 
//     GPIOA->CFGHR &= ~(0xF << 4); 
//     GPIOA->CFGHR |=  (0xB << 4); 
    
//     // 8,000,000 Hz / 9600 Baud = 833
//     USART1->BRR = 833;          
//     USART1->CTLR1 = (1 << 13) | (1 << 3); 
// }

// void UART1_SendString(const char* str) {
//     while(*str) {
//         while(!(USART1->STATR & (1 << 7))); 
//         USART1->DATAR = *str++;
//     }
// }

// void UART1_SendInt(uint32_t val) {
//     char buffer[12];
//     int i = 10;
//     buffer[11] = '\0';
//     if (val == 0) { UART1_SendString("0"); return; }
//     while (val > 0 && i >= 0) { buffer[i--] = (val % 10) + '0'; val /= 10; }
//     UART1_SendString(&buffer[i + 1]);
// }

// // ==============================================================================
// // 4. SAFE HARDWARE PWM (Locked to 8MHz)
// // ==============================================================================
// void Safe_LED_PWM_Init(void) {
//     RCC->APB2PCENR |= RCC_IOPBEN | RCC_AFIOEN | RCC_TIM1EN;
    
//     GPIOB->CFGHR &= ~(0xFF << 20); 
//     GPIOB->CFGHR |=  (0xBB << 20);
    
//     TIM1->PSC = 8 - 1;         // 1MHz Timer
//     TIM1->ATRLR = 999;         // 1kHz PWM Output
    
//     TIM1->CHCTLR1 = (0x6 << 4) | (0x6 << 12) | TIM_OC1PE | TIM_OC2PE;
//     TIM1->DMAINTENR = 0;
//     NVIC_DisableIRQ(TIM1_CC_IRQn);
//     TIM1->CCER |= TIM_CC1E | TIM_CC1NE | TIM_CC2E | TIM_CC2NE;
//     TIM1->BDTR |= TIM_MOE;
//     TIM1->CTLR1 |= TIM_ARPE | TIM_CEN;
//     TIM1->SWEVGR |= TIM_UG;
    
//     TIM1->CH1CVR = 0; 
//     TIM1->CH2CVR = 0;
// }

// void Update_Diagnostic_LEDs(void) {
//     uint32_t current_time = millis();

//     if (stuck_alert_active) {
//         current_led_state = LED_STATE_BUS_STUCK;
//         if (current_time - last_stuck_alert_time > STUCK_ALERT_DURATION_MS) stuck_alert_active = 0; 
//     }
//     else if (current_time - last_sync_time > SYNC_TIMEOUT_MS) {
//         current_led_state = LED_STATE_SYNC_TIMEOUT;
//     }
//     else {
//         current_led_state = LED_STATE_HEALTHY;
//     }

//     static uint32_t last_anim_time = 0;
//     if (current_time - last_anim_time >= 2) { 
//         last_anim_time = current_time;
        
//         static uint16_t anim_bright = 0;
//         static uint8_t  anim_dir = 1;
        
//         if(anim_dir) { if(++anim_bright >= 999) anim_dir = 0; }
//         else         { if(--anim_bright <= 0)   anim_dir = 1; }
        
//         if (current_led_state == LED_STATE_HEALTHY) {
//             TIM1->CH1CVR = anim_bright; 
//             TIM1->CH2CVR = 0;           
//         }
//         else {
//             TIM1->CH1CVR = 0;           
//             TIM1->CH2CVR = anim_bright; 
//         }
//     }
// }

// // ==============================================================================
// // 5. SENSOR DATA PREPARATION
// // ==============================================================================
// void Node_Task_Update(void) {
//     uint16_t speed_val = 0XFA51;  
//     uint16_t angle_val = 0X7117; 
    
//     uint8_t* ptr_speed = (uint8_t*)&speed_val;
//     uint8_t* ptr_angle = (uint8_t*)&angle_val;
    
//     tx_queue[0].data[0] = ptr_speed[0];
//     tx_queue[0].data[1] = ptr_speed[1];
//     tx_queue[0].data[2] = ptr_angle[0];
//     tx_queue[0].data[3] = ptr_angle[1];
// }

// // ==============================================================================
// // SYSTEM MAIN 
// // ==============================================================================
// int main(void) {
//     // Short delay for PlatformIO Monitor
//     for(volatile uint32_t i = 0; i < 1500000; i++); 

//     UART1_Debug_Init(); 
//     UART1_SendString("\r\n\r\n=== 8MHz LIVE TDMA RESPONDER ===\r\n");

//     Timer2_Stopwatch_Init(); 
//     Safe_LED_PWM_Init();
    
//     // Physical hardware must be connected to transceiver!
//     CAN_Init(); 
    
//     tx_queue[0].id = 0x021; 
//     tx_queue[0].length = 4;

//     UART1_SendString("Waiting for Master Sync Pulse...\r\n");

//     uint32_t last_debug_print_time = 0;

//     while(1) {
//         uint32_t current_time = millis();

//         // 1. Pack dummy payload
//         Node_Task_Update();

//         // 2. Drive the state machine
//         Update_Diagnostic_LEDs();

//         // 3. Heartbeat monitor
//         if (current_time - last_debug_print_time >= 500) {
//             last_debug_print_time = current_time;
//             UART1_SendString("Tick: "); 
//             UART1_SendInt(current_time);
//             UART1_SendString(" | State: "); 
//             UART1_SendInt(current_led_state);
//             UART1_SendString("\r\n");
//         }
//     }
// }

// // ==============================================================================
// // INCOMING CAN ISR - THE HARDWARE TDMA TRIGGER
// // ==============================================================================
// void USB_LP_CAN1_RX0_IRQHandler(void) __attribute__((interrupt));

// void USB_LP_CAN1_RX0_IRQHandler(void) {
//     CAN_Frame_TypeDef rx_frame;
    
//     if (CAN_Receive(&rx_frame, 0)) {
//         if (CAN_Is_Sync(&rx_frame)) {
//             last_sync_time = millis();
//             CAN_Transmit(&tx_queue[0]);
//         }
//     }
// }