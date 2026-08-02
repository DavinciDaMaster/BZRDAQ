#include "ch32fun.h"
#include "bsp.h"

// Global Payload
volatile uint32_t Payload = 0;

int main(void) 
{
    SystemInit();
    BSP_Init();
    Timer2_Stopwatch_Init();

    uint32_t pwm_counter = 0;

    while (1) 
    {
        uint32_t current_time = millis();

        // 1. STATE MACHINE EVALUATION
        // The Master sends a pulse every 10ms. If 50ms pass with no pulse, we are disconnected.
        uint8_t is_healthy = (current_time - last_sync_time < 50);

        // 2. BREATHING MATH (1000ms Cycle length -> 500ms up, 500ms down)
        uint32_t cycle = current_time % 1000; 
        uint32_t brightness = (cycle < 500) ? cycle : (1000 - cycle);

        // 3. HIGH-SPEED SOFTWARE PWM
        // Runs from 0 to 1000, resetting continuously.
        if (++pwm_counter >= 1000) pwm_counter = 0;

        if (is_healthy) 
        {
            // --- HEALTHY: BREATHING GREEN ---
            if (pwm_counter < brightness) GPIOB->BCR  = (1 << 13); // Active LOW: Turn ON Green
            else                          GPIOB->BSHR = (1 << 13); // Active LOW: Turn OFF Green

            // Pin Red and Blue HIGH (Completely OFF)
            GPIOB->BSHR = (1 << 14) | (1 << 12); 
        } 
        else 
        {
            // --- FAULT: BREATHING RED ---
            if (pwm_counter < brightness) GPIOB->BCR  = (1 << 14); // Active LOW: Turn ON Red
            else                          GPIOB->BSHR = (1 << 14); // Active LOW: Turn OFF Red
            
            // Pin Green and Blue HIGH (Completely OFF)
            GPIOB->BSHR = (1 << 13) | (1 << 12);
        }
    }
}

// ==============================================================================
// INCOMING CAN ISR - THE HARDWARE TDMA TRIGGER
// ==============================================================================
void USB_LP_CAN1_RX0_IRQHandler(void) __attribute__((interrupt));

void USB_LP_CAN1_RX0_IRQHandler(void) 
{
    uint32_t rx_id = 0;
    uint8_t rx_data[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    
    if (CAN1->RFIFO0 & CAN_RFIFO0_FMP0) 
    {
        CAN_Receive(rx_data, &rx_id, FIFO);

        // Reset the watchdog timer for the LED state machine
        last_sync_time = millis();

        // Process Payload and Fire Response
        CAN_Transmit(rx_data, 4);
    }
}