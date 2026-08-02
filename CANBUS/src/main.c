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

   // Setup the CAN IDs and Data Length Codes (DLC) once
    tx_buffers[0].id  = 0x12;
    tx_buffers[0].dlc = 6;  // msg_0x12 uses 6 bytes
    
    tx_buffers[1].id  = 0x12;
    tx_buffers[1].dlc = 6;

    while (1) 
    {
        // 1. Determine which buffer is safe to write to
        uint8_t write_buffer = active_buffer ^ 1; 

        // 2. Read your physical sensors (Mocked here)
        uint16_t current_rpm  = Read_Engine_RPM();
        int16_t  current_ect  = Read_Coolant_Temp();
        uint8_t  current_gear = Get_Current_Gear();
        uint8_t  current_batt = Read_Battery_Voltage();

        // 3. PACK THE DATA USING THE STRUCT NAMES
        // The Union automatically places these into the correct byte indices!
        tx_buffers[write_buffer].data.msg_0x12_engine.rpm       = current_rpm;
        tx_buffers[write_buffer].data.msg_0x12_engine.ect       = current_ect;
        tx_buffers[write_buffer].data.msg_0x12_engine.gear      = current_gear;
        tx_buffers[write_buffer].data.msg_0x12_engine.battery_v = current_batt;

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