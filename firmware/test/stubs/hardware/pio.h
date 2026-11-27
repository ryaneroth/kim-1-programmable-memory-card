#pragma once
#include <stdint.h>
typedef struct { uint32_t irq; } pio_hw_t;
extern pio_hw_t test_pio0;
#define pio0 (&test_pio0)
