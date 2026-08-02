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
        uint8_t  bytes[8];
        uint16_t halfwords[4];
        uint32_t words[2];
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