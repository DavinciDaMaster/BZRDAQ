#include "led.h"

volatile uint16_t brightness = 0;
volatile int8_t direction = 1;
// Ronak was here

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

    /* ========================================================== */
    /* FIX 1: SET OUTPUT IDLE STATES TO HIGH (LEDs OFF)           */
    /* ========================================================== */
    TIM1->CTLR2 |= (1 << 9) | (1 << 11);

    /* Turn OFF Green (CH1) */
    TIM1->CCER &= ~(TIM_CC1E | TIM_CC1NE);

    /* ========================================================== */
    /* FIX 2: ENABLE RED (CH2) AND SET POLARITY TO ACTIVE LOW     */
    /* ========================================================== */
    TIM1->CCER |= TIM_CC2NE | (1 << 7);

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

    /* ========================================================== */
    /* FIX 1: SET OUTPUT IDLE STATES TO HIGH (LEDs OFF)           */
    /* ========================================================== */
    TIM1->CTLR2 |= (1 << 9) | (1 << 11);

    /* Turn OFF Red (CH2) */
    TIM1->CCER &= ~(TIM_CC2E | TIM_CC2NE);

    /* ========================================================== */
    /* FIX 2: ENABLE GREEN (CH1) AND SET POLARITY TO ACTIVE LOW   */
    /* ========================================================== */
    TIM1->CCER |= TIM_CC1NE | (1 << 3);

    /* Main Output Enable */
    TIM1->BDTR |= TIM_MOE;

    /* Load Registers */
    TIM1->SWEVGR |= TIM_UG;

    /* Start Timer */
    TIM1->CTLR1 |= TIM_CEN;
}

void TIM1_red_Breathe(void)
{
    TIM1->PSC   = PWM_PSC;
    TIM1->ATRLR = PWM_ATRLR;

    /* PWM Mode 1 on CH2 */
    TIM1->CHCTLR1 &= ~(0xF << 12);
    TIM1->CHCTLR1 |=  (0x6 << 12);
    TIM1->CHCTLR1 |= TIM_OC2PE;

    brightness = 0;
    direction  = 1;
    TIM1->CH2CVR = brightness;

    /* ========================================================== */
    /* FIX 1: SET OUTPUT IDLE STATES TO HIGH (LEDs OFF)           */
    /* Bit 9 is OIS1N (Green Idle), Bit 11 is OIS2N (Red Idle)    */
    /* ========================================================== */
    TIM1->CTLR2 |= (1 << 9) | (1 << 11); 

    /* Turn OFF Green (CH1) */
    TIM1->CCER &= ~(TIM_CC1E | TIM_CC1NE);

    /* ========================================================== */
    /* FIX 2: ENABLE RED (CH2) AND SET POLARITY TO ACTIVE LOW     */
    /* Bit 7 is CC2NP (Channel 2 Complementary Polarity)          */
    /* ========================================================== */
    TIM1->CCER |= TIM_CC2E | TIM_CC2NE | (1 << 7);
    
    TIM1->BDTR |= TIM_MOE;
    TIM1->CTLR1 |= TIM_ARPE;
    TIM1->DMAINTENR |= TIM_CC2IE;
    NVIC_EnableIRQ(TIM1_CC_IRQn);
    
    TIM1->SWEVGR |= TIM_UG;
    TIM1->CTLR1 |= TIM_CEN;
}

void TIM1_green_Breathe(void)
{
    TIM1->PSC   = PWM_PSC;
    TIM1->ATRLR = PWM_ATRLR;

    /* PWM Mode 1 on CH1 */
    TIM1->CHCTLR1 &= ~(0xF << 4);
    TIM1->CHCTLR1 |=  (0x6 << 4);
    TIM1->CHCTLR1 |= TIM_OC1PE;

    brightness = 0;
    direction  = 1;
    TIM1->CH1CVR = brightness;

    /* ========================================================== */
    /* FIX 1: SET OUTPUT IDLE STATES TO HIGH (LEDs OFF)           */
    /* ========================================================== */
    TIM1->CTLR2 |= (1 << 9) | (1 << 11); 

    /* Turn OFF Red (CH2) */
    TIM1->CCER &= ~(TIM_CC2E | TIM_CC2NE);

    /* ========================================================== */
    /* FIX 2: ENABLE GREEN (CH1) AND SET POLARITY TO ACTIVE LOW   */
    /* Bit 3 is CC1NP (Channel 1 Complementary Polarity)          */
    /* ========================================================== */
    TIM1->CCER |= TIM_CC1E | TIM_CC1NE | (1 << 3);
    
    TIM1->BDTR |= TIM_MOE;
    TIM1->CTLR1 |= TIM_ARPE;
    TIM1->DMAINTENR |= TIM_CC1IE;
    NVIC_EnableIRQ(TIM1_CC_IRQn);

    TIM1->SWEVGR |= TIM_UG;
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
