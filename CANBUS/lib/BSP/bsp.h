#ifndef BSP_H
#define BSP_H

#include "ch32fun.h"
#include <stdint.h>
#include <stddef.h>

// ==============================================================================
// CONFIGURATION & MACROS
// ==============================================================================
#define SYNC_PULSE      0x000
#define WAL_SPEED       0x021
#define WAR_STEERING    0x022

#define TRANSMIT_ID  WAR_STEERING

#define FIFO            0
#define BAUD_500kbps    ( (2 << 24) | (13 << 16) | (2 << 20) | (7) )

// Global Timeout Tracking
extern volatile uint32_t last_sync_time;

// ==============================================================================
// FUNCTION PROTOTYPES
// ==============================================================================
void BSP_Init(void);
size_t CAN_Receive(uint8_t *dst, uint32_t *id, uint8_t fifo);
int CAN_Transmit(const uint8_t *src, size_t size);

// Timekeeping
void Timer2_Stopwatch_Init(void);
uint32_t micros(void);
uint32_t millis(void);

#endif // BSP_H