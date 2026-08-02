#ifndef BSP_H
#define BSP_H

#include "ch32fun.h"
#include <stdint.h>
#include <stddef.h>

// === CONFIGURATION & MACROS ===
#define SYNC_PULSE      0x000
#define WAL_SPEED       0x021
#define WAR_STEERING    0x022


#define FIFO            0
#define BAUD_500kbps    ( (2 << 24) | (13 << 16) | (2 << 20) | (7) )

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    union {
        // The Raw Memory Doors
        uint8_t  bytes[8];
        uint16_t halfwords[4];
        uint32_t words[2];

        // --------------------------------------------------
        // NODE 1: CHASSIS & DYNAMICS
        // --------------------------------------------------
        struct __attribute__((packed)) {
            int16_t accel_x; // Bytes 1-2
            int16_t accel_y; // Bytes 3-4
            int16_t accel_z; // Bytes 5-6
        } msg_0x01_accel;

        struct __attribute__((packed)) {
            uint8_t speed;              // Byte 1
            int16_t wheel_angle_left;   // Bytes 2-3
        } msg_0x21_speed_angle;

        struct __attribute__((packed)) {
            int16_t wheel_angle_right;  // Bytes 1-2
            int16_t steering_angle;     // Bytes 3-4
        } msg_0x31_steering;

        struct __attribute__((packed)) {
            uint16_t front_bpt;         // Bytes 1-2
            uint8_t  bias_percentage;   // Byte 3
        } msg_0x41_brake_front;

        struct __attribute__((packed)) {
            uint16_t rear_bpt;          // Bytes 1-2
        } msg_0x51_brake_rear;

        // --------------------------------------------------
        // NODE 2: POWERTRAIN
        // --------------------------------------------------
        struct __attribute__((packed)) {
            uint8_t coolant_flow;       // Byte 1
            uint8_t fuel_flow;          // Byte 2
            int16_t inlet_temp;         // Bytes 3-4
            int16_t outlet_temp;        // Bytes 5-6
        } msg_0x02_cooling;

        struct __attribute__((packed)) {
            uint8_t  battery_v;         // Byte 1 (e.g., 142 = 14.2V)
            uint8_t  gear;              // Byte 2
            int16_t  ect;               // Bytes 3-4 (Engine Coolant Temp)
            uint16_t rpm;               // Bytes 5-6
        } msg_0x12_engine;

    } data;
} CAN_Frame_t;

// Global timeout tracked by the background LED timer
extern volatile uint32_t last_sync_time;
extern volatile uint32_t system_ms;

// === FUNCTION PROTOTYPES ===
void BSP_Init(void);
void Background_LED_Init(void);

// Frame-based CAN functions
void CAN_Receive(CAN_Frame_t *frame, uint8_t fifo);
int  CAN_Transmit(const CAN_Frame_t *frame);
#endif // BSP_H