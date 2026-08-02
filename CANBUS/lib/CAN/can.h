#ifndef CAN_H
#define CAN_H

#include "ch32fun.h"
#include <stdint.h>
#include <stddef.h>

// --- TDMA CONFIGURATION ---
// Define the specific ID the Master node transmits to trigger the slaves
#define SYNC_PULSE          0X000
#define ACCEL               0X001
#define GYRO                0X011
#define WAL_SPEED           0X021
#define WAR_STEERING        0X031
#define BPTF_BIAS           0X041
#define BPTR                0X051
#define POWERTRAIN          0X002
#define FLOW_TEMP           0x012

// Our payload structure
typedef struct {
    uint32_t id;
    uint8_t  data[8];
    uint8_t  length;
} CAN_Frame_TypeDef;

// Function Prototypes
void CAN_Init(void);
int CAN_Transmit(CAN_Frame_TypeDef *frame);
size_t CAN_Receive(uint8_t *dst, uint32_t *id, uint8_t fifo);

#endif

// #ifndef CAN_H
// #define CAN_H

// #include <stdint.h>
// #include <clock.h>

// // === CANBUS ID CLUSTER === 
// /* 

// 0th Nibble => Sub commands
// 1st Nibble => Subsytem, 0 for Master Device
// 2nd Nibble => Left 0 for future expansion
// */
// #define SYNC_PULSE          0X000
// #define ACCEL               0X001
// #define GYRO                0X011
// #define WAL_SPEED           0X021
// #define WAR_STEERING        0X031
// #define BPTF_BIAS           0X041
// #define BPTR                0X051
// #define POWERTRAIN          0X002
// #define FLOW_TEMP           0x012

// // === ENABLE SENSOR FUSION ===
// #define ENABLE_SENSOR_FUSION 0

// #if ENABLE_SENSOR_FUSION
//     #define FUSION_TARGET_NODE WHEEL_SPEED
// #endif

// //=== BAUD RATE CONFIGURATION ===
// // Assumes Sys_clock
// #define BAUD_125kbps ( ( 3 << 24 ) | ( 10 << 16 ) | ( 3 << 20 ) | ( 35 ) )
// // 500kbps: SJW = 3tq, TS1 = 14tq, TS2 = 3tq, BRP = 8 (Total = 18tq, Sample = 83.3%)
// // #define BAUD_500kbps ( ( 2 << 24 ) | ( 13 << 16 ) | ( 2 << 20 ) | ( 7 ) )
// // 8MHz APB1 Clock -> 500kbps (16 Time Quanta: 1 Sync, 12 BS1, 3 BS2)
// #define BAUD_500kbps ( ( 0 << 24 ) | ( 2 << 20 ) | ( 11 << 16 ) | ( 0 ) )
// // 750kbps: SJW = 3tq, TS1 = 8tq, TS2 = 3tq, BRP = 8 (Total = 12tq, Sample = 75%)
// #define BAUD_750kbps ( ( 2 << 24 ) | ( 7 << 16 ) | ( 2 << 20 ) | ( 7 ) )

// #define BAUD_1Mbps ( ( 13 << 16 ) | ( 2 << 20 ) | ( 3 ) )

// // === REMAP CAN PERIPHERAL ===
// #define CAN_REMAP   0x01


// typedef struct{
//     uint32_t id; // 11-bit CAN Message ID
//     uint8_t data[8]; // 8 byte payload
//     uint8_t length; // Data length in bytes from 0 to 8
// } CAN_Frame_TypeDef;

// void CAN_Init(void);

// int8_t CAN_Transmit(const CAN_Frame_TypeDef* msg); // Transmit function declaration. Returns mailbox used for transmission, or -1 in case it failed.

// uint8_t CAN_Receive(CAN_Frame_TypeDef* msg, uint8_t fifo_num); // Receive function declaration. Returns 1 if a message was received, 0 if FIFO is empty.

// uint8_t CAN_Prune_Mailboxes(uint32_t timeout_ms); // Prune mailboxes that have been waiting for transmission for longer than the specified timeout in milliseconds.

// static inline uint8_t CAN_Is_Sync(const CAN_Frame_TypeDef* msg) {
//     return (msg->id == SYNC_PULSE);
// }  // Sync pulse detector helper function. Returns 1 if the received message was the Master Sync pulse.

// #endif