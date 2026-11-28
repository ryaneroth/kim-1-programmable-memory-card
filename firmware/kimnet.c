/*
 * KIMNET: a network port for the KIM-1 on the programmable memory card.
 * See kimnet.h for the register block and how the 6502 uses it.
 *
 * Two lock-free single-producer/single-consumer rings join the two cores:
 * rx (core 0 -> 6502: SLIP bytes of packets for the KIM-1) is filled by
 * the network side and emptied by the bus interrupts; tx (6502 -> core 0)
 * the other way round.  Only the bus interrupts write the STATUS and RX
 * registers once the port is active.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation, Version 3.
 */

#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/sync.h"

#include "config.h"
#include "picowi.h"
#include "debug.h"
#include "kimnet.h"

extern MACADDR my_mac, bcast_mac;
extern IPADDR my_ip, router_ip;

#define SLIP_END        0xC0
#define SLIP_ESC        0xDB
#define SLIP_ESC_END    0xDC
#define SLIP_ESC_ESC    0xDD

#define RX_SIZE         4096        // powers of two
#define TX_SIZE         2048
#define MAX_PACKET      1500
#define ARP_RETRY_MS    1000
#define ARP_TRIES       3

typedef struct {
    volatile uint32_t head;         // written by the producer only
    volatile uint32_t tail;         // written by the consumer only
} ring_t;

static uint8_t rx_buf[RX_SIZE];
static uint8_t tx_buf[TX_SIZE];
static ring_t  rx, tx;

static uint16_t *mm;                // the memory map
static volatile bool active;
static volatile uint8_t st_static;  // KIMNET_ST_ACTIVE / KIMNET_ST_LINK
static uintptr_t a_status, a_rx, a_tx;   // addresses of the registers' mem_map entries

static io_rw_32 *bus_read_addr;
static int bus_dma_channel;

static IPADDR kim_ip, net_mask;

// SLIP decoding of the 6502's bytes
static uint8_t pkt[MAX_PACKET];
static int pkt_len;
static bool pkt_esc, pkt_over;

// A packet waiting for an ARP reply
static uint8_t pend[MAX_PACKET];
static int pend_len;
static IPADDR pend_hop;
static absolute_time_t pend_time;
static int pend_tries;

static uint8_t frame[sizeof(ETHERHDR) + MAX_PACKET];

/* ------------------------------------------------------------------ rings */

static inline uint32_t ring_used( ring_t *r, uint32_t size )
{
    return ( r->head - r->tail ) & ( size - 1 );
}

static inline uint32_t ring_free( ring_t *r, uint32_t size )
{
    return size - 1 - ring_used( r, size );
}

/* --------------------------------------------- bus side (core 1, IRQs) */

static inline void set_reg( uintptr_t addr, uint8_t value )
{
    volatile uint16_t *p = (volatile uint16_t *)addr;
    *p = ( *p & ~MEM_DATA_MASK ) | value;
}

static inline uint8_t get_reg( uintptr_t addr )
{
    return *(volatile uint16_t *)addr & MEM_DATA_MASK;
}

static inline uint8_t status_value( bool rxready )
{
    return st_static | ( rxready ? KIMNET_ST_RXREADY : 0 )
                     | ( ring_free( &tx, TX_SIZE ) ? KIMNET_ST_TXROOM : 0 );
}

// Present the next received byte in RX, if there is one
static inline bool rx_next( void )
{
    if ( rx.head == rx.tail )
    {
        return false;
    }
    __dmb();
    set_reg( a_rx, rx_buf[rx.tail] );
    __dmb();
    rx.tail = ( rx.tail + 1 ) & ( RX_SIZE - 1 );
    return true;
}

void __not_in_flash_func(kimnet_bus_read)( uintptr_t addr )
{
    if ( !active )
    {
        return;
    }
    if ( addr == a_status )
    {
        // Get the next byte ready for the 6502's next look
        bool ready = get_reg( a_status ) & KIMNET_ST_RXREADY;
        if ( !ready )
        {
            ready = rx_next();
        }
        set_reg( a_status, status_value( ready ) );
    }
    else if ( addr == a_rx )
    {
        if ( get_reg( a_status ) & KIMNET_ST_RXREADY )
        {
            set_reg( a_status, status_value( rx_next() ) );
        }
    }
}

void __not_in_flash_func(kimnet_bus_write)( uintptr_t addr )
{
    if ( !active || addr != a_tx )
    {
        return;
    }
    if ( ring_free( &tx, TX_SIZE ) )
    {
        tx_buf[tx.head] = get_reg( a_tx );
        __dmb();
        tx.head = ( tx.head + 1 ) & ( TX_SIZE - 1 );
    }
    set_reg( a_status, status_value( get_reg( a_status ) & KIMNET_ST_RXREADY ) );
}

void kimnet_set_bus( io_rw_32 *read_addr, int dma_write_channel )
{
    bus_read_addr   = read_addr;
    bus_dma_channel = dma_write_channel;
}

static void __not_in_flash_func(read_irq)( void )
{
    kimnet_bus_read( *bus_read_addr );
    pio0->irq = 1u << 0;
}

static void __not_in_flash_func(write_irq)( void )
{
    kimnet_bus_write( *bus_read_addr );
    dma_hw->ints0 = 1u << bus_dma_channel;
}

static void core1_main( void )
{
    irq_set_exclusive_handler( PIO0_IRQ_0, read_irq );
    irq_set_enabled( PIO0_IRQ_0, true );
    irq_set_exclusive_handler( DMA_IRQ_0, write_irq );
    irq_set_enabled( DMA_IRQ_0, true );
    irq_set_priority( PIO0_IRQ_0, 0 );
    irq_set_priority( DMA_IRQ_0, 0 );

    while ( true )
    {
        __wfi();
    }
}

// Core 1's stack: not the SDK default, which core 0's stack runs into (see
// fdc.c)
static uint32_t core1_stack[1024];          // 4 KB

void kimnet_start_core1( void )
{
    multicore_reset_core1();
    multicore_launch_core1_with_stack( core1_main, core1_stack, sizeof( core1_stack ) );
}

/* ----------------------------------------------- network side (core 0) */

static uint8_t reg_byte( int off )
{
    return mm[KIMNET_BASE + off] & MEM_DATA_MASK;
}

static bool signature_present( void )
{
    return reg_byte( KIMNET_SIG ) == 'K' && reg_byte( KIMNET_SIG + 1 ) == 'N'
        && reg_byte( KIMNET_SIG + 2 ) == 'E' && reg_byte( KIMNET_SIG + 3 ) == 'T';
}

static void activate( void )
{
    int i;

    for ( i = 0; i < 4; i++ )
    {
        kim_ip[i]   = reg_byte( KIMNET_IP + i );
        net_mask[i] = reg_byte( KIMNET_MASK + i );
    }
    if ( IP_IS_ZERO( net_mask ) )
    {
        net_mask[0] = net_mask[1] = net_mask[2] = 255;
        net_mask[3] = 0;
    }
    rx.head = rx.tail = 0;
    tx.head = tx.tail = 0;
    pkt_len = 0;
    pkt_esc = pkt_over = false;
    pend_len = 0;

    // STATUS and RX read only, TX write only (as RAM), all enabled
    mm[KIMNET_BASE + KIMNET_STATUS] = MEM_ATTR_ENABLED | MEM_ATTR_RDONLY;
    mm[KIMNET_BASE + KIMNET_RX]     = MEM_ATTR_ENABLED | MEM_ATTR_RDONLY;
    mm[KIMNET_BASE + KIMNET_TX]     = MEM_ATTR_ENABLED | MEM_ATTR_WRITEABLE;

    st_static = KIMNET_ST_ACTIVE;
    set_reg( a_status, st_static | KIMNET_ST_TXROOM );
    __dmb();
    active = true;
    debug_printf( DBG_INFO, "KIMNET active at 0x%4.4X, KIM-1 IP %u.%u.%u.%u\n",
                  KIMNET_BASE, kim_ip[0], kim_ip[1], kim_ip[2], kim_ip[3] );
}

// SLIP-encode a packet into the rx ring, all or nothing
static void rx_packet( const uint8_t *p, int len )
{
    uint32_t h;
    int i;

    if ( ring_free( &rx, RX_SIZE ) < (uint32_t)( 2 * len + 2 ) )
    {
        return;                     // no room: drop it (TCP will resend)
    }
    h = rx.head;
#define PUT(b)  do { rx_buf[h] = (b); h = ( h + 1 ) & ( RX_SIZE - 1 ); } while ( 0 )
    PUT( SLIP_END );
    for ( i = 0; i < len; i++ )
    {
        if ( p[i] == SLIP_END )
        {
            PUT( SLIP_ESC ); PUT( SLIP_ESC_END );
        }
        else if ( p[i] == SLIP_ESC )
        {
            PUT( SLIP_ESC ); PUT( SLIP_ESC_ESC );
        }
        else
        {
            PUT( p[i] );
        }
    }
    PUT( SLIP_END );
#undef PUT
    __dmb();
    rx.head = h;
}

static void send_arp_reply( const ARPKT *req )
{
    int n = ip_add_eth( frame, (BYTE *)req->smac, my_mac, PCOL_ARP );
    ARPKT *arp = (ARPKT *)&frame[n];

    arp->hrd = htons( HTYPE );
    arp->pro = htons( ARPPRO );
    arp->hln = MACLEN;
    arp->pln = sizeof( DWORD );
    arp->op  = htons( ARPRESP );
    MAC_CPY( arp->smac, my_mac );       // we stand in for the KIM-1
    IP_CPY( arp->sip, kim_ip );
    MAC_CPY( arp->dmac, req->smac );
    IP_CPY( arp->dip, (BYTE *)req->sip );
    ip_tx_eth( frame, n + sizeof( ARPKT ) );
}

// Frames from the network: claim ARP requests and IP packets for the KIM-1
static int rx_frame_handler( EVENT_INFO *eip )
{
    ETHERHDR *eh;

    if ( !active || eip->chan != SDPCM_CHAN_DATA || eip->dlen < (int)sizeof( ETHERHDR ) )
    {
        return 0;
    }
    eh = (ETHERHDR *)eip->data;
    if ( htons( eh->ptype ) == PCOL_ARP
         && eip->dlen >= (int)( sizeof( ETHERHDR ) + sizeof( ARPKT ) ) )
    {
        ARPKT *arp = (ARPKT *)&eip->data[sizeof( ETHERHDR )];

        if ( !IP_IS_ZERO( kim_ip ) && IP_CMP( arp->dip, kim_ip ) )
        {
            ip_save_arp( arp->smac, arp->sip );     // we will want to answer
            if ( htons( arp->op ) == ARPREQ )
            {
                send_arp_reply( arp );
            }
            return 1;
        }
        return 0;
    }
    if ( htons( eh->ptype ) == PCOL_IP
         && eip->dlen >= (int)( sizeof( ETHERHDR ) + sizeof( IPHDR ) ) )
    {
        IPHDR *ip = (IPHDR *)&eip->data[sizeof( ETHERHDR )];
        int len;

        if ( IP_IS_ZERO( kim_ip ) || !IP_CMP( ip->dip, kim_ip ) )
        {
            return 0;
        }
        len = htons( ip->len );
        if ( len > eip->dlen - (int)sizeof( ETHERHDR ) )
        {
            len = eip->dlen - sizeof( ETHERHDR );
        }
        rx_packet( (uint8_t *)ip, len );
        return 1;
    }
    return 0;
}

static void send_frame( const uint8_t *p, int len, const MACADDR dmac )
{
    int n = ip_add_eth( frame, (BYTE *)dmac, my_mac, PCOL_IP );

    memcpy( &frame[n], p, len );
    ip_tx_eth( frame, n + len );
}

// The next hop for a destination: itself on the local net, else the router
static bool next_hop( const IPADDR dip, IPADDR hop )
{
    int i;
    bool local = true;

    for ( i = 0; i < 4; i++ )
    {
        if ( ( dip[i] & net_mask[i] ) != ( my_ip[i] & net_mask[i] ) )
        {
            local = false;
        }
    }
    if ( local )
    {
        IP_CPY( hop, (BYTE *)dip );
    }
    else
    {
        IP_CPY( hop, router_ip );
    }
    return !IP_IS_ZERO( hop );
}

static bool is_broadcast( const IPADDR dip )
{
    int i;
    bool all = true, net = true;

    for ( i = 0; i < 4; i++ )
    {
        all &= dip[i] == 0xFF;
        net &= dip[i] == ( my_ip[i] | (uint8_t)~net_mask[i] );
    }
    return all || net;
}

// A whole packet from the 6502: send it on
static void tx_packet( const uint8_t *p, int len )
{
    const IPHDR *ip = (const IPHDR *)p;
    MACADDR mac;
    IPADDR hop;

    if ( len < (int)sizeof( IPHDR ) || ( ip->vhl >> 4 ) != 4 )
    {
        return;
    }
    if ( IP_IS_ZERO( kim_ip ) && !IP_IS_ZERO( ip->sip ) )
    {
        IP_CPY( kim_ip, (BYTE *)ip->sip );      // learn the KIM-1's address
        debug_printf( DBG_INFO, "KIMNET: KIM-1 IP %u.%u.%u.%u\n",
                      kim_ip[0], kim_ip[1], kim_ip[2], kim_ip[3] );
    }
    if ( is_broadcast( ip->dip ) )
    {
        send_frame( p, len, bcast_mac );
        return;
    }
    if ( !next_hop( ip->dip, hop ) )
    {
        return;
    }
    if ( ip_find_arp( hop, mac ) )
    {
        send_frame( p, len, mac );
        return;
    }
    // Ask, and hold the packet (one at a time; a newer one replaces it)
    memcpy( pend, p, len );
    pend_len   = len;
    IP_CPY( pend_hop, hop );
    pend_tries = 1;
    pend_time  = get_absolute_time();
    ip_tx_arp( bcast_mac, hop, ARPREQ );
}

static void pending_poll( void )
{
    MACADDR mac;

    if ( !pend_len )
    {
        return;
    }
    if ( ip_find_arp( pend_hop, mac ) )
    {
        send_frame( pend, pend_len, mac );
        pend_len = 0;
    }
    else if ( absolute_time_diff_us( pend_time, get_absolute_time() ) > ARP_RETRY_MS * 1000 )
    {
        if ( pend_tries++ >= ARP_TRIES )
        {
            pend_len = 0;           // nobody answers: give up
        }
        else
        {
            pend_time = get_absolute_time();
            ip_tx_arp( bcast_mac, pend_hop, ARPREQ );
        }
    }
}

// Take the 6502's bytes from the tx ring and decode SLIP
static void tx_poll( void )
{
    while ( tx.tail != tx.head )
    {
        uint8_t b;

        __dmb();
        b = tx_buf[tx.tail];
        __dmb();
        tx.tail = ( tx.tail + 1 ) & ( TX_SIZE - 1 );

        if ( b == SLIP_END )
        {
            if ( pkt_len && !pkt_over )
            {
                tx_packet( pkt, pkt_len );
            }
            pkt_len  = 0;
            pkt_esc  = pkt_over = false;
            continue;
        }
        if ( pkt_esc )
        {
            b = b == SLIP_ESC_END ? SLIP_END : b == SLIP_ESC_ESC ? SLIP_ESC : b;
            pkt_esc = false;
        }
        else if ( b == SLIP_ESC )
        {
            pkt_esc = true;
            continue;
        }
        if ( pkt_len < MAX_PACKET )
        {
            pkt[pkt_len++] = b;
        }
        else
        {
            pkt_over = true;
        }
    }
}

void kimnet_init( uint16_t *mem_map )
{
    mm = mem_map;
    a_status = (uintptr_t)&mm[KIMNET_BASE + KIMNET_STATUS];
    a_rx     = (uintptr_t)&mm[KIMNET_BASE + KIMNET_RX];
    a_tx     = (uintptr_t)&mm[KIMNET_BASE + KIMNET_TX];
    add_event_handler( rx_frame_handler );
}

void kimnet_poll( void )
{
    if ( !mm )
    {
        return;
    }
    if ( !active )
    {
        // The signature can arrive in a new memory map at any time
        if ( signature_present() )
        {
            activate();
        }
        return;
    }
    if ( !signature_present() )
    {
        active = false;             // the map was changed
        return;
    }
    st_static = KIMNET_ST_ACTIVE
              | ( link_check() > 0 && !IP_IS_ZERO( my_ip ) ? KIMNET_ST_LINK : 0 );
    tx_poll();
    pending_poll();
}
