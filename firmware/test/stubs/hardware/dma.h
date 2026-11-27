#pragma once
#include <stdint.h>
typedef volatile uint32_t io_rw_32;
typedef struct { uint32_t ints0; } dma_hw_t;
extern dma_hw_t test_dma_hw;
#define dma_hw (&test_dma_hw)
