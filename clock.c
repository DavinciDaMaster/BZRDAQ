#include <clock.h>
/* --- FLASH PERIPHERAL DEFINITIONS --- */
#define FLASH_BASE             0x40022000
#define FLASH_ACTLR            (*((volatile uint32_t *)(FLASH_BASE + 0x00)))
#define FLASH_LATENCY_MASK     (0x07) // Bits 0-2 control latency
#define FLASH_LATENCY_2        (0x02) // 2 wait states for >72MHz
/* --- RCC PERIPHERAL DEFINITIONS --- */
#define RCC_BASE 0x40021000 // Base address for RCC registers
#define RCC_CTLR (*(volatile uint32_t *)(RCC_BASE + 0x00))) // Control register
#define RCC_CFGR0 (*(volatile uint32_t *)(RCC_BASE + 0x04))) // Configuration register 0
#define RCC_HSEON      (1 << 16) // HSE clock enable
#define RCC_HSERDY     (1 << 17) // HSE ready flag
#define RCC_PLLON      (1 << 24) // PLL enable
#define RCC_PLLRDY     (1 << 25) // PLL ready flag
#define RCC_SW_PLL     (0x02) // System clock switch to PLL
#define RCC_SWS_PLL    (2 << 2) //System clock status
/* PRESCALERS*/
#define RCC_HPRE_DIV1          (0 << 4)
#define RCC_PPRE1_DIV1         (0 << 8)
#define RCC_PPRE2_DIV1         (0 << 11)
#define RCC_PLLSRC_HSE         (1 << 16)
// 8MHz HSE x 9 = 72MHz.
// In RCC_CFGR0 bits [21:18], the value 0111 (7) represents x9
#define RCC_PLLMULL9           (7 << 18)

void SystemClock_144MHz_Init(void) {
    // 1. Enable HSE and wait for it to stabilize
    RCC->CTLR |= RCC_HSEON;
    while((RCC->CTLR & RCC_HSERDY) == 0); // Block until crystal is ready

    // 2. Configure Flash wait states for 144MHz
    // 2 wait states are required for frequencies > 72MHz
    FLASH->ACTLR = (FLASH->ACTLR & ~FLASH_ACTLR_LATENCY) | FLASH_ACTLR_LATENCY_2;

    // 3. Configure Bus Prescalers
    // Your CAN configuration macros rely on APB1 running at the full 144MHz
    RCC->CFGR0 = (RCC->CFGR0 & ~(RCC_HPRE | RCC_PPRE1 | RCC_PPRE2)) | 
                 (RCC_HPRE_DIV1 | RCC_PPRE1_DIV1 | RCC_PPRE2_DIV1);

    // 4. Configure PLL: Source = HSE, Multiplier = 18x
    // Clear existing PLL config bits
    RCC->CFGR0 &= ~(RCC_PLLSRC | RCC_PLLXTPRE | RCC_PLLMULL);
    // Apply new config: HSE as source (no pre-divider), x18 multiplier
    RCC->CFGR0 |= RCC_PLLSRC_HSE | RCC_PLLMULL18;

    // 5. Turn on the PLL and wait for it to lock
    RCC->CTLR |= RCC_PLLON;
    while((RCC->CTLR & RCC_PLLRDY) == 0); 

    // 6. Switch system clock to use the PLL
    RCC->CFGR0 = (RCC->CFGR0 & ~RCC_SW) | RCC_SW_PLL;
    
    // Wait for the hardware to confirm the switch is complete
    while((RCC->CFGR0 & RCC_SWS) != RCC_SWS_PLL); 
}