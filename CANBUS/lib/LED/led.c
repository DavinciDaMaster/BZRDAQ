

#include "led.h"

volatile uint16_t brightness = 0;
volatile int8_t direction = 1;

void TIM1_red_Init(void)
{
    /* Enable Peripheral Clocks */
    RCC->APB2PCENR |= RCC_IOPBEN;
    RCC->APB2PCENR |= RCC_AFIOEN;
    RCC->APB2PCENR |= RCC_TIM1EN;

    /* PB14 -> Alternate Function Push-Pull */
    GPIOB->CFGHR &= ~(0xF << ((14 - 8) * 4));
    GPIOB->CFGHR |=  (0xB << ((14 - 8) * 4));
}


void TIM1_green_Init(void)
{
    /* Enable Peripheral Clocks */
    RCC->APB2PCENR |= RCC_IOPBEN;
    RCC->APB2PCENR |= RCC_AFIOEN;
    RCC->APB2PCENR |= RCC_TIM1EN;

    /* PB13 -> Alternate Function Push-Pull */
    GPIOB->CFGHR &= ~(0xF << ((13 - 8) * 4));
    GPIOB->CFGHR |=  (0xB << ((13 - 8) * 4));
}


void TIM1_red_Blink(void)
{
    /* Timer Configuration */
    TIM1->PSC = 14399;
    TIM1->ATRLR = 1249;

    /* Compare Register */
    TIM1->CH2CVR = 1249;

    /* Channel 2 Output Compare
       Toggle on Compare Match */
    TIM1->CHCTLR1 &= ~(0xFF << 8);
    TIM1->CHCTLR1 |=  (0x3 << 12);

    /* Enable Complementary Output */
    TIM1->CCER |= TIM_CC2NE;

    /* Main Output Enable */
    TIM1->BDTR |= TIM_MOE;

    /* Load Registers */
    TIM1->SWEVGR |= TIM_UG;

    /* Start Timer */
    TIM1->CTLR1 |= TIM_CEN;
}


void TIM1_green_Blink(void)
{
    /* Timer Configuration */
    TIM1->PSC = 14399;
    TIM1->ATRLR = 1249;

    /* Compare Register */
    TIM1->CH1CVR = 1249;

    /* Channel 1 Output Compare
       Toggle on Compare Match */
    TIM1->CHCTLR1 &= ~(0xFF);
    TIM1->CHCTLR1 |=  (0x3 << 4);

    /* Enable Complementary Output */
    TIM1->CCER |= TIM_CC1NE;

    /* Main Output Enable */
    TIM1->BDTR |= TIM_MOE;

    /* Load Registers */
    TIM1->SWEVGR |= TIM_UG;

    /* Start Timer */
    TIM1->CTLR1 |= TIM_CEN;
}


void TIM1_red_Breathe(void)
{
    /* Timer Configuration */
    TIM1->PSC   = PWM_PSC;
    TIM1->ATRLR = PWM_ATRLR;

    /* PWM Mode 1 on CH2 */
    TIM1->CHCTLR1 &= ~(0xF << 12);
    TIM1->CHCTLR1 |=  (0x6 << 12);
    TIM1->CHCTLR1 |= TIM_OC2PE;

    /* Initial Duty Cycle */
    brightness = 0;
    direction  = 1;
    TIM1->CH2CVR = brightness;

    /* Enable Outputs */
    TIM1->CCER |= TIM_CC2E;
    TIM1->CCER |= TIM_CC2NE;
    TIM1->BDTR |= TIM_MOE;

    /* Enable ARR Preload */
    TIM1->CTLR1 |= TIM_ARPE;

    /* Enable Compare Interrupt */
    TIM1->DMAINTENR |= TIM_CC2IE;

    /* Enable NVIC Interrupt */
    NVIC_EnableIRQ(TIM1_CC_IRQn);

    /* Enable Global Interrupts */
    __enable_irq();

    /* Load Registers */
    TIM1->SWEVGR |= TIM_UG;

    /* Start Timer */
    TIM1->CTLR1 |= TIM_CEN;
}


void TIM1_green_Breathe(void)
{
    /* Timer Configuration */
    TIM1->PSC   = PWM_PSC;
    TIM1->ATRLR = PWM_ATRLR;

    /* PWM Mode 1 on CH1 */
    TIM1->CHCTLR1 &= ~(0xF << 4);
    TIM1->CHCTLR1 |=  (0x6 << 4);
    TIM1->CHCTLR1 |= TIM_OC1PE;

    /* Initial Duty Cycle */
    brightness = 0;
    direction  = 1;
    TIM1->CH1CVR = brightness;

    /* Enable Outputs */
    TIM1->CCER |= TIM_CC1E;
    TIM1->CCER |= TIM_CC1NE;
    TIM1->BDTR |= TIM_MOE;

    /* Enable ARR Preload */
    TIM1->CTLR1 |= TIM_ARPE;

    /* Enable Compare Interrupt */
    TIM1->DMAINTENR |= TIM_CC1IE;

    /* Enable NVIC Interrupt */
    NVIC_EnableIRQ(TIM1_CC_IRQn);

    /* Enable Global Interrupts */
    __enable_irq();

    /* Load Registers */
    TIM1->SWEVGR |= TIM_UG;

    /* Start Timer */
    TIM1->CTLR1 |= TIM_CEN;
}

void TIM1_CC_IRQHandler(void) __attribute__((interrupt));

void TIM1_CC_IRQHandler(void)
{
    /* Channel 1 Compare Interrupt (Green LED) */
    if (TIM1->INTFR & TIM_CC1IF)
    {
        TIM1->INTFR &= ~TIM_CC1IF;

        if (direction)
        {
            if (brightness < PWM_ATRLR)
                brightness++;
            else
                direction = 0;
        }
        else
        {
            if (brightness > 0)
                brightness--;
            else
                direction = 1;
        }

        TIM1->CH1CVR = brightness;
    }

    /* Channel 2 Compare Interrupt (Red LED) */
    if (TIM1->INTFR & TIM_CC2IF)
    {
        TIM1->INTFR &= ~TIM_CC2IF;

        if (direction)
        {
            if (brightness < PWM_ATRLR)
                brightness++;
            else
                direction = 0;
        }
        else
        {
            if (brightness > 0)
                brightness--;
            else
                direction = 1;
        }

        TIM1->CH2CVR = brightness;
    }
}

 void clock_init(void)
    {
        /* 1. Enable HSE */
        RCC->CTLR |= (1 << 16);               // HSEON = 1

        /* 2. Wait until HSE is ready */
        while (!(RCC->CTLR & (1 << 17)))
        {
        }

        /* 3. Disable PLL before configuring it */
        RCC->CTLR &= ~(1 << 24);              // PLLON = 0

        /* 4. Clear PLL configuration */
        RCC->CFGR0 &= ~RCC_PLLSRC;             // Clear PLL source
        RCC->CFGR0 &= ~RCC_PLLXTPRE;           // Clear HSE prescaler
        RCC->CFGR0 &= ~RCC_PLLMULL;            // Clear PLL multiplier

        /* 5. Configure PLL */
        /* 5. Configure PLL */
        RCC->CFGR0 |= RCC_PLLSRC;          // PLL source = HSE
        RCC->CFGR0 |= (0x0F << 18);        // PLL multiplier = x18

        /* 6. Configure bus prescalers */
        RCC->CFGR0 &= ~((0x0F << 4) |          // Clear HPRE
                        (0x07 << 8) |          // Clear PPRE1
                        (0x07 << 11));         // Clear PPRE2

        RCC->CFGR0 |= (0x04 << 8);             // PPRE1 = HCLK / 2

        /* 7. Configure Flash wait states */
        FLASH->ACTLR &= ~(0x07);
        FLASH->ACTLR |=  (0x02);               // 2 wait states

        /* 8. Enable PLL */
        RCC->CTLR |= (1 << 24);                // PLLON = 1

        /* 9. Wait until PLL is ready */
        while (!(RCC->CTLR & (1 << 25)))
        {
        }

        /* 10. Select PLL as system clock */
        RCC->CFGR0 &= ~(0x03);                 // Clear SW[1:0]
        RCC->CFGR0 |=  (0x02);                 // SW = 10 -> PLL

        /* 11. Wait until PLL is used as system clock */
        while (((RCC->CFGR0 >> 2) & 0x03) != 0x02)
        {
        }
    }

void delay_ms(uint32_t ms)
{
    while(ms--)
    {
        for(volatile uint32_t i = 0; i < 50000; i++);
    }
}
