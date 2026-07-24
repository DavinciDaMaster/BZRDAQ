#ifndef SYSTEM_CLOCK_H
#define SYSTEM_CLOCK_H

#include <stdint.h>

// Expose the core clock speed for CAN baud rate and timer calculations
#define SYSTEM_CORE_CLOCK 72000000 

// Initializes the system clock to 72MHz using the 8MHz HSE + 9x PLL
void SystemClock_72MHz_Init(void);

#endif // SYSTEM_CLOCK_H