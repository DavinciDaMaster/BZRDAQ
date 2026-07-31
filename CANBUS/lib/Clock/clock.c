#include "clock.h"

// ==============================================================================
// 1. FLASH PERIPHERAL DEFINITIONS
// ==============================================================================
#define FLASH_BASE             0x40022000
#define FLASH_ACTLR            (*((volatile uint32_t *)(FLASH_BASE + 0x00)))

#define FLASH_LATENCY_MASK     (0x07 << 0) // Bits [2:0] control wait states
#define FLASH_LATENCY_2        (0x02 << 0) // 2 wait states required for 48MHz - 72MHz

// ==============================================================================
// 2. RCC PERIPHERAL DEFINITIONS
// ==============================================================================
#define RCC_BASE               0x40021000
#define RCC_CTLR               (*((volatile uint32_t *)(RCC_BASE + 0x00)))
#define RCC_CFGR0              (*((volatile uint32_t *)(RCC_BASE + 0x04)))

// CTLR Register Bits
#define RCC_HSEON              (1 << 16)   // HSE clock enable
#define RCC_HSERDY             (1 << 17)   // HSE ready flag
#define RCC_PLLON              (1 << 24)   // PLL enable
#define RCC_PLLRDY             (1 << 25)   // PLL ready flag

// CFGR0 Register Masks (Required for bitwise clearing '& ~')
#define RCC_SW_MASK            (0x03 << 0) // System clock switch mask
#define RCC_SWS_MASK           (0x03 << 2) // System clock status mask
#define RCC_HPRE_MASK          (0x0F << 4) // AHB prescaler mask
#define RCC_PPRE1_MASK         (0x07 << 8) // APB1 prescaler mask
#define RCC_PPRE2_MASK         (0x07 << 11)// APB2 prescaler mask
#define RCC_PLLSRC_MASK        (1 << 16)   // PLL source mask
#define RCC_PLLXTPRE_MASK      (1 << 17)   // HSE divider for PLL entry mask
#define RCC_PLLMULL_MASK       (0x0F << 18)// PLL multiplier mask

// CFGR0 Configuration Values
#define RCC_SW_PLL             (0x02 << 0) // Switch system clock to PLL
#define RCC_SWS_PLL            (0x02 << 2) // Confirm system clock is PLL
#define RCC_HPRE_DIV1          (0x00 << 4) // AHB = SYSCLK / 1 (72MHz)
#define RCC_PPRE1_DIV1         (0x00 << 8) // APB1 = HCLK / 1 (72MHz)
#define RCC_PPRE2_DIV1         (0x00 << 11)// APB2 = HCLK / 1 (72MHz)
#define RCC_PLLSRC_HSE         (1 << 16)   // Select HSE as PLL source
#define RCC_PLLMULL9           (0x07 << 18)// 8MHz HSE x 9 = 72MHz (Value 7 represents x9)


void SystemClock_72MHz_Init(void) {
    // 0. UNLOCK THE PLL: Revert to internal HSI and disable PLL first!
    // Switch system clock source back to HSI (0b00)
    RCC_CFGR0 &= ~RCC_SW_MASK;
    while((RCC_CFGR0 & RCC_SWS_MASK) != 0); // Wait until SYSCLK confirms HSI
    
    // Turn OFF the PLL so configuration registers become writable
    RCC_CTLR &= ~RCC_PLLON;
    while((RCC_CTLR & RCC_PLLRDY) != 0);    // Wait until PLL is fully stopped

    // 1. Enable HSE (High Speed External 8MHz crystal) and wait for it to stabilize
    RCC_CTLR |= RCC_HSEON;
    while((RCC_CTLR & RCC_HSERDY) == 0); // Block until crystal is ready

    // 2. Configure Flash wait states for 72MHz
    // 2 wait states are required for frequencies between 48MHz and 72MHz
    FLASH_ACTLR = (FLASH_ACTLR & ~FLASH_LATENCY_MASK) | FLASH_LATENCY_2;

    // 3. Configure Bus Prescalers (AHB, APB1, APB2 all set to divide-by-1 = 72MHz)
    // CAN configuration macros rely on APB1 running at the full 72MHz
    RCC_CFGR0 = (RCC_CFGR0 & ~(RCC_HPRE_MASK | RCC_PPRE1_MASK | RCC_PPRE2_MASK)) | 
                (RCC_HPRE_DIV1 | RCC_PPRE1_DIV1 | RCC_PPRE2_DIV1);

    // 4. Configure PLL: Source = HSE (8MHz), Multiplier = 9x (Target = 72MHz)
    // Clear existing PLL configuration bits first
    RCC_CFGR0 &= ~(RCC_PLLSRC_MASK | RCC_PLLXTPRE_MASK | RCC_PLLMULL_MASK);
    // Apply new config: HSE as source (no pre-divider), x9 multiplier
    RCC_CFGR0 |= (RCC_PLLSRC_HSE | RCC_PLLMULL9);

    // 5. Turn on the PLL and wait for it to lock
    RCC_CTLR |= RCC_PLLON;
    while((RCC_CTLR & RCC_PLLRDY) == 0); 

    // 6. Switch system clock source to use the PLL
    RCC_CFGR0 = (RCC_CFGR0 & ~RCC_SW_MASK) | RCC_SW_PLL;
    
    // Wait for the hardware status bits to confirm the switch to PLL is complete
    while((RCC_CFGR0 & RCC_SWS_MASK) != RCC_SWS_PLL); 
}