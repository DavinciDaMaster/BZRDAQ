#include "clock.h"
#include "can.h"

// ==============================================================================
// TEST CONFIGURATION SWITCH
// Set to 0 to flash the MASTER DATALOGGER (Sends Sync Pulse every ~500ms)
// Set to 1 to flash the SLAVE SENSOR NODE (Listens for Sync, responds with data)
// ==============================================================================
#define NODE_MODE 0  

// Simple software delay for testing without setting up hardware timers
void Delay_ms(volatile uint32_t ms) {
    while(ms--) {
        volatile uint32_t i = 9000; // Approx 1ms at 72MHz
        while(i--);
    }
}

// Global transmit frame
CAN_Frame_TypeDef tx_frame;

// Volatile test counters so you can watch them live in your debugger!
volatile uint32_t sync_pulses_received = 0;
volatile uint32_t sensor_packets_received = 0;
volatile float    simulated_sensor_val = 1.0f;

int main(void) {
    // 1. Initialize System Clock to 72MHz and start CAN
    SystemClock_72MHz_Init();
    CAN_Init();

#if (NODE_MODE == 0)
    // =========================================================================
    // MASTER DATALOGGER BEHAVIOR
    // =========================================================================
    tx_frame.id = SYNC_PULSE;  // 0x001
    tx_frame.length = 0;       // Sync pulse needs 0 payload bytes!

    CAN_Frame_TypeDef rx_frame;

    while(1) {
        // 1. Fire the Master Sync Pulse onto the bus
        CAN_Transmit(&tx_frame);
        
        // 2. Give the slave nodes a brief window to arbitrate and respond
        Delay_ms(10); 

        // 3. Check if we got a response back from the Slave Node in FIFO 0
        while (CAN_Receive(&rx_frame, 0)) {
            if (rx_frame.id == IMU_ACCEL) {
                sensor_packets_received++; // Breakpoint here in debugger!
                
                // Optional: Unpack the float data sent by the slave
                float* received_val = (float*)rx_frame.data;
                (void)received_val; // Inspect this in your watch window
            }
        }

        // 4. Wait ~500ms before firing the next sync pulse (for easy visual debugging)
        Delay_ms(500);
    }

#else
    // =========================================================================
    // SLAVE SENSOR NODE BEHAVIOR (e.g., IMU Node)
    // =========================================================================
    tx_frame.id = IMU_ACCEL;   // 0x001 from your header
    tx_frame.length = 4;       // Sending a 4-byte float

    // The slave main loop does literally nothing! 
    // It sleeps while the CAN hardware filter and ISR do 100% of the work.
    while(1) {
        // __WFI(); // Optional: Put RISC-V core into low-power sleep
    }
#endif
}

// =============================================================================
// HARDWARE INTERRUPT ROUTINE (Fires ONLY when a message hits FIFO 0)
// This must be in main.c so each node can execute its own custom behavior
// =============================================================================
__attribute__((interrupt("WCH-Interrupt-fast"))) 
void USB_LP_CAN1_RX0_IRQHandler(void) {
    CAN_Frame_TypeDef irq_rx_frame;

    // Read message out of FIFO 0 (This also releases the hardware buffer)
    if (CAN_Receive(&irq_rx_frame, 0)) {
        
        // Did the Master Datalogger just drop a Sync Pulse?
        if (CAN_Is_Sync(&irq_rx_frame)) {
            sync_pulses_received++; // Breakpoint here on the Slave board!

#if (NODE_MODE == 1)
            // --- We are the Slave! Immediately respond with sensor data ---
            simulated_sensor_val += 0.5f; // Increment fake data to see it change
            
            // Pack the float into the 4-byte payload
            uint8_t* byte_ptr = (uint8_t*)&simulated_sensor_val;
            tx_frame.data[0] = byte_ptr[0];
            tx_frame.data[1] = byte_ptr[1];
            tx_frame.data[2] = byte_ptr[2];
            tx_frame.data[3] = byte_ptr[3];

            // Fire it back across the wire!
            CAN_Transmit(&tx_frame);
#endif
        }
    }

    // Clear the core interrupt pending flag so we don't loop infinitely
    NVIC_ClearPendingIRQ(USB_LP_CAN1_RX0_IRQn);
}