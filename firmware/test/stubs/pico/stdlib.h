/* Host stand-in for the Pico SDK (KIMNET tests) */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
typedef uint64_t absolute_time_t;
extern uint64_t test_now_us;
static inline absolute_time_t get_absolute_time( void ) { return test_now_us; }
static inline int64_t absolute_time_diff_us( absolute_time_t a, absolute_time_t b ) { return (int64_t)( b - a ); }
#define __not_in_flash_func(f) f
