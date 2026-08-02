#include "bsp.h"

// Allocate memory for the shared sync timer
volatile uint32_t last_sync_time = 0;

void BSP_Init(void) 
{
    RCC->APB2PCENR |= RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOB;
    RCC->APB1PCENR |= RCC_APB1Periph_CAN1;

    funGpioInitAll(); 

    AFIO->PCFR1 &= ~(3 << 13); 
    AFIO->PCFR1 |=  (2 << 13); 

    funPinMode(PB8, GPIO_CFGLR_IN_FLOAT);         // CAN RX
    funPinMode(PB9, GPIO_CFGLR_OUT_50Mhz_AF_PP);  // CAN TX
    funPinMode(PA4, GPIO_CFGLR_OUT_10Mhz_PP);     // Transceiver STBY
    
    // --- RGB LED SETUP (PB12 = Red, PB13 = Green, PB14 = Blue) ---
    funPinMode(PB12, GPIO_CFGLR_OUT_10Mhz_PP);    
    funPinMode(PB13, GPIO_CFGLR_OUT_10Mhz_PP);    
    funPinMode(PB14, GPIO_CFGLR_OUT_10Mhz_PP);    
    
    // Active Low: Write HIGH to turn LEDs OFF initially
    GPIOB->BSHR = (1 << 12) | (1 << 13) | (1 << 14); 

    funDigitalWrite(PA4, FUN_LOW); // Wake up transceiver

    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_SLEEP;
    CAN1->CTLR |= CAN_CTLR_INRQ;
    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_NART;

    while (!(CAN1->STATR & CAN_STATR_INAK));
    
    CAN1->BTIMR = BAUD_500kbps;

    CAN1->FCTLR |= FCTLR_FINIT; 
    CAN1->sFilterRegister[0].FR1 = (SYNC_PULSE << 21);
    CAN1->sFilterRegister[0].FR2 = 0xFFFFFFFF; 
    CAN1->FAFIFOR = (FIFO << 0); 
    CAN1->FMCFGR  = (0 << 0); 
    CAN1->FSCFGR  = (1 << 0); 
    CAN1->FWR     = (1 << 0); 
    CAN1->FCTLR &= ~FCTLR_FINIT; 

    CAN1->INTENR |= CAN_INTENR_FMPIE0;      
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);   

    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_INRQ;
    while (CAN1->STATR & CAN_STATR_INAK);
}

// --- STOPWATCH ENGINE ---
void Timer2_Stopwatch_Init(void) {
    RCC->APB1PCENR |= (1 << 0); 
    TIM2->PSC = 72 - 1;         // 1MHz timer clock (Assumes 72MHz SYSCLK)
    TIM2->ATRLR = 0xFFFF;       
    TIM2->CTLR1 |= (1 << 0);    
}

uint32_t micros(void) {
    static uint32_t us_high = 0;
    static uint16_t last_cnt = 0;
    uint16_t current_cnt = TIM2->CNT; 
    
    if (current_cnt < last_cnt) us_high += 0x10000;
    last_cnt = current_cnt;
    
    return us_high + current_cnt;
}

uint32_t millis(void) {
    return micros() / 1000;
}

// --- CAN HELPERS ---
size_t CAN_Receive(uint8_t *dst, uint32_t *id, uint8_t fifo) {
    if (CAN_RXMI0R_IDE & CAN1->sFIFOMailBox[fifo].RXMIR)
        *id = (CAN_RXMI0R_EXID & (uint32_t)CAN1->sFIFOMailBox[fifo].RXMIR) >> 3;
    else
        *id = (CAN_RXMI0R_STID & (uint32_t)CAN1->sFIFOMailBox[fifo].RXMIR) >> 21;

    size_t size = CAN_RXMDT0R_DLC & CAN1->sFIFOMailBox[fifo].RXMDTR;
    for (size_t i = 0; i < size; i++) {
        if (i < 4) dst[i] = CAN1->sFIFOMailBox[fifo].RXMDLR >> (i * 8);
        else       dst[i] = CAN1->sFIFOMailBox[fifo].RXMDHR >> ((i - 4) * 8);
    }
    if (fifo == 0) CAN1->RFIFO0 |= CAN_RFIFO0_RFOM0;
    else           CAN1->RFIFO1 |= CAN_RFIFO1_RFOM1;
    return size;
}

int CAN_Transmit(const uint8_t *src, size_t size) {
    int mailbox = -1;
    if (CAN1->TSTATR & CAN_TSTATR_TME0)      mailbox = 0;
    else if (CAN1->TSTATR & CAN_TSTATR_TME1) mailbox = 1;
    else if (CAN1->TSTATR & CAN_TSTATR_TME2) mailbox = 2;

    if (mailbox != -1) {
        CAN1->sTxMailBox[mailbox].TXMIR = (TRANSMIT_ID << 21) & CAN_TXMI0R_STID;
        CAN1->sTxMailBox[mailbox].TXMDTR = size & 0x0F;
        CAN1->sTxMailBox[mailbox].TXMDLR = 0;
        CAN1->sTxMailBox[mailbox].TXMDHR = 0;
        for (size_t i = 0; i < size; i++) {
            CAN1->sTxMailBox[mailbox].TXMDLR |= ((uint32_t)src[i] << (i * 8));
            // else       CAN1->sTxMailBox[mailbox].TXMDHR |= ((uint32_t)src[i] << ((i - 4) * 8));
        }
        CAN1->sTxMailBox[mailbox].TXMIR |= CAN_TXMI0R_TXRQ;
    }
    return mailbox;
}