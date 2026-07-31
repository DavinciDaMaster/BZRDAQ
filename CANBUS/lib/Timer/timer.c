#include "timer.h"

// --- TIM2 REGISTER DEFINITIONS ---
#define TIM2_BASE          0x40000000
#define TIM2_CTLR1         (*((volatile uint32_t *)(TIM2_BASE + 0x00)))
#define TIM2_DIER          (*((volatile uint32_t *)(TIM2_BASE + 0x0C)))
#define TIM2_STATR         (*((volatile uint32_t *)(TIM2_BASE + 0x10)))
#define TIM2_PSC           (*((volatile uint32_t *)(TIM2_BASE + 0x28)))
#define TIM2_ATRL          (*((volatile uint32_t *)(TIM2_BASE + 0x2C)))

// --- RCC REGISTER DEFINITIONS FOR TIM2 ---
#define RCC_BASE           0x40021000
#define RCC_APB1PCENR      (*((volatile uint32_t *)(RCC_BASE + 0x1C)))

#define PFIC_IENR0         (*((volatile uint32_t *)0xE000E100))

static volatile uint32_t sys_tick_millis = 0;

void Timer_Init(void) {
    // 1. Enable TIM2 clock (APB1ENR bit 0)
    RCC_APB1PCENR |= (1 << 0 );

    // 2. Set prescaler to divide by 72000 (PSC = 72000 - 1)
    TIM2_PSC = 72000 - 1;

    // 3. Set auto-reload value for 1ms tick (ARR = 1 - 1)
    TIM2_ATRL = 1 - 1;

    // 4. Enable update interrupt
    TIM2_DIER |= (1 << 0);

    // 5. Enable TIM2 counter
    TIM2_CTLR1 |= (1 << 0);

    // 6. Enable TIM2 interrupt in NVIC
    PFIC_IENR0 |= (1 << 28); // TIM2 global interrupt is IRQ28
}

uint32_t millis(void){
    return sys_tick_millis;
}

void TIM2_IRQHandler(void) __attribute__((interrupt));
void TIM2_IRQHandler(void)
{
    if(TIM2_STATR & (1 << 0)) { // Check if update interrupt flag is set
        TIM2_STATR &= ~(1 << 0); // Clear the update interrupt flag
        sys_tick_millis++; // Increment the millisecond counter
    }
}