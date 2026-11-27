#pragma once
#define PIO0_IRQ_0 7
#define DMA_IRQ_0 11
static inline void irq_set_exclusive_handler( int n, void (*fn)( void ) ) { (void)n; (void)fn; }
static inline void irq_set_enabled( int n, bool on ) { (void)n; (void)on; }
static inline void irq_set_priority( int n, int p ) { (void)n; (void)p; }
