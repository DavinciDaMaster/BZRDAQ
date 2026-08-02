#include "ch32fun.h"
#include "bsp.h"

// === DOUBLE BUFFER ==
CAN_Frame_t tx_buffers[2];

// Buffer that CAN Interrupt is allowed to broadcast(0 or 1)
volatile uint8_t active_buffer = 0; 

int main(void) 
{
    SystemInit();
    BSP_Init();
    Background_LED_Init();

    // 1. Initialize static data for both buffers
    tx_buffers[0].id = WAL_SPEED;
    tx_buffers[0].dlc = 4;
    
    tx_buffers[1].id = WAL_SPEED;
    tx_buffers[1].dlc = 4;

    uint32_t simulated_sensor_value = 0;

    while (1) 
    {
        // ------------------------------------------------------------------
        // 2. PACK THE BACKGROUND BUFFER
        // We write to the buffer the ISR is NOT currently looking at.
        // ------------------------------------------------------------------
        uint8_t write_buffer = active_buffer ^ 1; 

        simulated_sensor_value++;

        tx_buffers[write_buffer].data.bytes[0] = 0xDE;
        tx_buffers[write_buffer].data.bytes[1] = 0xAD;
        tx_buffers[write_buffer].data.bytes[2] = 0xBE;
        tx_buffers[write_buffer].data.bytes[3] = (simulated_sensor_value & 0xFF);

        // ------------------------------------------------------------------
        // 3. THE ATOMIC COMMIT
        // Flipping a single bit instantly points the ISR to the new data.
        // ------------------------------------------------------------------
        active_buffer ^= 1;

        // The CPU is now completely free. Read sensors, calculate logic, etc.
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