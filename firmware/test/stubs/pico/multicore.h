#pragma once
#include <stddef.h>
#include <stdint.h>
static inline void multicore_reset_core1( void ) {}
static inline void multicore_launch_core1( void (*fn)( void ) ) { (void)fn; }
static inline void multicore_launch_core1_with_stack( void (*fn)( void ), uint32_t *stack, size_t size )
{
    (void)fn; (void)stack; (void)size;
}
