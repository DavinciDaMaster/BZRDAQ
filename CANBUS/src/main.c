#include "ch32fun.h"
#include "bsp.h"

// === LOCK-FREE DOUBLE BUFFER ===
// Note: 'volatile' guarantees the ISR always reads physical SRAM
volatile CAN_Frame_t tx_buffers[2];
volatile uint8_t active_buffer = 0; 

// === TEAM: ADD GLOBAL SENSOR VARIABLES HERE ===
int16_t global_wheel_angle = 0;      
int16_t global_steering = 0;           

// === FUNCTION PROTOTYPES ===
void Sensor_Hardware_Init(void);
void Poll_Sensors(void);

int main(void) 
{
    SystemInit();
    BSP_Init();               
    Background_LED_Init();

    // 1. Team adds their specific I2C/SPI/ADC setups here
    Sensor_Hardware_Init();

    // 2. Setup the CAN Headers for this specific node
    // Example: Configuring this node to broadcast 0x31 (WAR & Steering)
    tx_buffers[0].id  = 0x31;
    tx_buffers[0].dlc = 4;  
    
    tx_buffers[1].id  = 0x31;
    tx_buffers[1].dlc = 4;

    uint32_t last_sensor_poll = 0;

    while (1) 
    {
        // ==========================================================
        // NON-BLOCKING TIMER (1000Hz)
        // Limits polling speed to protect hardware from race conditions.
        // ==========================================================
        if (system_ms - last_sensor_poll >= 1) 
        {
            last_sensor_poll = system_ms;
            
            // 1. Team updates their global variables inside this function
            Poll_Sensors();  

            // 2. Grab the background memory buffer
            uint8_t write_buffer = active_buffer ^ 1; 

            // 3. Pack data into the Mega Struct
            // IMPORTANT: Use __builtin_bswap16() on 16-bit integers to flip 
            // the Little-Endian memory to Big-Endian (Motorola) for the Master!
            tx_buffers[write_buffer].data.WAR_STEERING_0X31.wheel_angle_right = 
                (int16_t)__builtin_bswap16((uint16_t)global_wheel_angle);  
                
            tx_buffers[write_buffer].data.WAR_STEERING_0X31.steering_angle = 
                (int16_t)__builtin_bswap16((uint16_t)global_steering); 

            // 4. Atomic Commit (Points CAN ISR to the new data instantly)
            active_buffer ^= 1;
        }
    }
}

// ==============================================================================
// TEAM IMPLEMENTATION SHELLS
// ==============================================================================

void Sensor_Hardware_Init(void)
{
    // Team: Add I2C, SPI, or ADC initialization code here.
    // Ensure you do not conflict with PA1 (CAN STBY) or PB12/13/14 (LEDs).
}

void Poll_Sensors(void)
{
    // Team: Read your physical sensors and assign them to the global variables.
    // Example (Mocked Data):
    global_wheel_angle = 1250; // e.g., 12.50 degrees
    global_steering    = -450; // e.g., -4.50 degrees
}

// ==============================================================================
// INCOMING CAN ISR (THE MASTER SYNC TRIGGER)
// ==============================================================================
void USB_LP_CAN1_RX0_IRQHandler(void) __attribute__((interrupt));
void USB_LP_CAN1_RX0_IRQHandler(void) 
{
    CAN_Frame_t rx_frame;
    
    if (CAN1->RFIFO0 & CAN_RFIFO0_FMP0) 
    {
        CAN_Receive(&rx_frame, FIFO);
        last_sync_time = system_ms;
        
        // Discard 'volatile' qualifier safely for the transmit function
        CAN_Transmit((CAN_Frame_t*)&tx_buffers[active_buffer]);
    }
}