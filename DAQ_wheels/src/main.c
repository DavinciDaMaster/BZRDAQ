#include "ch32fun.h"
#include <stdio.h>
#include "spi.h"  
#include "clock.h"
#include "MT6835.h"
#include "USART2.h"
#include "bsp.h"

// === DOUBLE BUFFER ==
CAN_Frame_t tx_buffers[2];

// Buffer that CAN Interrupt is allowed to broadcast(0 or 1)
volatile uint8_t active_buffer = 1; 


int main(void) 
{
    SystemInit(); 
    // clock_init();
    UART2_Init_9600();
    SPI1_init();
    BSP_Init();
    Background_LED_Init();
    

   // Setup the CAN IDs and Data Length Codes (DLC) once
    tx_buffers[0].id  = 0x31;
    tx_buffers[0].dlc = 4;  // msg_0x31 uses 4 bytes
    
    tx_buffers[1].id  = 0x31;
    tx_buffers[1].dlc = 4;

    uint32_t raw_angle_spi = 0;
    uint16_t angle_x100_spi = 0;

    while (1) 
    {
        // 1. Determine which buffer is safe to write to
        uint8_t write_buffer = active_buffer ^ 1; 
        MT6835_TriggerRead();
         while (SPI1_IsBusy()) { /* Wait just in case */ }
        
        if (MT6835_GetRawAngleIfReady(&raw_angle_spi)) 
        {
            // MT6835 OPTIMIZATION: 21-bit pure integer math! No Floats.
            // Formula: (raw * 36000) / 2097152
            // Simplifies cleanly to: (raw * 1125) / 65536
            // Division by 65536 is a lightning-fast bit shift (>> 16)
            angle_x100_spi = (raw_angle_spi * 1125) >> 16;
        }
            
        int16_t wheel_angle_right = 0x0645;  // Bytes 1-2
        int16_t steering_angle = 0x0420;     // Bytes 3-4

        // 3. PACK THE DATA USING THE STRUCT NAMES
        // The Union automatically places these into the correct byte indices!
        tx_buffers[write_buffer].data.WAR_STEERING_0X31.wheel_angle_right = wheel_angle_right;
        tx_buffers[write_buffer].data.WAR_STEERING_0X31.steering_angle = steering_angle;
        // 4. ATOMIC COMMIT (Flip the buffer for the ISR to broadcast)
        active_buffer ^= 1;

        // Sleep/delay until next sensor polling cycle
        Delay_Ms(10);
    }
}

// === INCOMING CAN ISR ====
void USB_LP_CAN1_RX0_IRQHandler(void) __attribute__((interrupt));

void USB_LP_CAN1_RX0_IRQHandler(void) 
{
    CAN_Frame_t rx_frame;
    
    if (CAN1->RFIFO0 & CAN_RFIFO0_FMP0) 
    {
        // Pull message to clear interrupt flag
        CAN_Receive(&rx_frame, FIFO);

        // Reset the watchdog timer for the background LED state machine
        last_sync_time = system_ms;

        // INSTANT FIRE-AND-FORGET RESPONSE (Always grabs the freshest committed buffer)
        CAN_Transmit(&tx_buffers[active_buffer]);
    }
}

