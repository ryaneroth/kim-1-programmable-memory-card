#pragma once
static inline void multicore_reset_core1( void ) {}
static inline void multicore_launch_core1( void (*fn)( void ) ) { (void)fn; }
