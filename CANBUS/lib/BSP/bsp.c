#include "bsp.h"

// --- Global Timers ---
volatile uint32_t last_sync_time = 0;
volatile uint32_t system_ms = 0;
volatile uint32_t timer2_10k_ticks = 0;

// ==============================================================================
// 1. UNIFIED CORE HARDWARE INITIALIZATION
// ==============================================================================
void BSP_Init(void) 
{
    // --- ENABLE CORE CLOCKS ---
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO;
    RCC->APB1PCENR |= RCC_APB1Periph_CAN1;

    // Force CAN RX/TX Alternate Function Remap to PB8/PB9
    AFIO->PCFR1 &= ~(3 << 13); 
    AFIO->PCFR1 |=  (2 << 13); 

    // --- GPIOA: CAN STBY ---
    GPIOA->CFGLR &= ~(0xF << (1*4));
    GPIOA->CFGLR |=  (0x1 << (1*4));  // PA1: CAN STBY (10MHz Push-Pull)

    // --- GPIOB: CAN & RGB LEDs ---
    GPIOB->CFGHR &= ~((0xF << (0 * 4)) | (0xF << (1 * 4)) | (0xF << (4 * 4)) | (0xF << (5 * 4)) | (0xF << (6 * 4)));
    GPIOB->CFGHR |=  ((0x4 << (0 * 4)) | (0xB << (1 * 4)) | (0x1 << (4 * 4)) | (0x1 << (5 * 4)) | (0x1 << (6 * 4)));

    // --- DEFAULT PIN STATES ---
    GPIOA->BCR  = (1 << 1);  // CAN STBY LOW (Wakes up transceiver)
    GPIOB->BSHR = (1 << 12) | (1 << 13) | (1 << 14); // LEDs OFF

    // --- CAN1 SETUP ---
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

// ==============================================================================
// 2. BACKGROUND TIMERS & LEDS
// ==============================================================================
void Background_LED_Init(void) {
    RCC->APB1PCENR |= RCC_APB1Periph_TIM2;
    TIM2->PSC = 72 - 1;         // 1MHz clock
    TIM2->ATRLR = 100 - 1;      // 10kHz interrupt trigger (100us)
    TIM2->DMAINTENR|= (1 << 0); 
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CTLR1 |= TIM_CEN;
}

void TIM2_IRQHandler(void) __attribute__((interrupt));
void TIM2_IRQHandler(void) {
    if(TIM2->INTFR & TIM_UIF) {
        TIM2->INTFR = ~TIM_UIF; 
        
        timer2_10k_ticks++;
        if (timer2_10k_ticks % 10 == 0) system_ms++; // 1ms system tick

        uint8_t is_healthy = (system_ms - last_sync_time < 50);
        uint32_t cycle = system_ms % 2000; 
        uint32_t brightness = (cycle < 1000) ? cycle : (2000 - cycle);

        uint32_t scaled_brightness = brightness / 10;
        static uint16_t pwm_counter = 0;
        if (++pwm_counter >= 100) pwm_counter = 0;

        if (is_healthy) {
            if (pwm_counter < scaled_brightness) GPIOB->BCR  = (1 << 13);
            else                                 GPIOB->BSHR = (1 << 13); 
            GPIOB->BSHR = (1 << 12) | (1 << 14); 
        } else {
            if (pwm_counter < scaled_brightness) GPIOB->BCR  = (1 << 12); // Red ON
            else                                 GPIOB->BSHR = (1 << 12); // Red OFF
            GPIOB->BSHR = (1 << 13) | (1 << 14); 
        }
    }
}

// ==============================================================================
// 3. CAN TRANSMISSION CONTROLLERS
// ==============================================================================
void CAN_Receive(CAN_Frame_t *frame, uint8_t fifo) {
    if (CAN_RXMI0R_IDE & CAN1->sFIFOMailBox[fifo].RXMIR)
        frame->id = (CAN_RXMI0R_EXID & CAN1->sFIFOMailBox[fifo].RXMIR) >> 3;
    else
        frame->id = (CAN_RXMI0R_STID & CAN1->sFIFOMailBox[fifo].RXMIR) >> 21;

    frame->dlc = CAN_RXMDT0R_DLC & CAN1->sFIFOMailBox[fifo].RXMDTR;
    frame->data.words[0] = CAN1->sFIFOMailBox[fifo].RXMDLR;
    frame->data.words[1] = CAN1->sFIFOMailBox[fifo].RXMDHR;

    if (fifo == 0) CAN1->RFIFO0 |= CAN_RFIFO0_RFOM0;
    else           CAN1->RFIFO1 |= CAN_RFIFO1_RFOM1;
}

int CAN_Transmit(const CAN_Frame_t *frame) {
    int mailbox = -1;

    if (CAN1->TSTATR & CAN_TSTATR_TME0)      mailbox = 0;
    else if (CAN1->TSTATR & CAN_TSTATR_TME1) mailbox = 1;
    else if (CAN1->TSTATR & CAN_TSTATR_TME2) mailbox = 2;

    if (mailbox != -1) {
        CAN1->sTxMailBox[mailbox].TXMIR = (frame->id << 21) & CAN_TXMI0R_STID;
        CAN1->sTxMailBox[mailbox].TXMDTR = frame->dlc & 0x0F;
        
        CAN1->sTxMailBox[mailbox].TXMDLR = frame->data.words[0];
        CAN1->sTxMailBox[mailbox].TXMDHR = frame->data.words[1];
        CAN1->sTxMailBox[mailbox].TXMIR |= CAN_TXMI0R_TXRQ;
    }
    return mailbox;
}