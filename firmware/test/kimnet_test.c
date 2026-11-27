/*
 * Host test of the KIMNET network port (kimnet.c): plays the 6502 (reading
 * and writing the registers, as the bus interrupts would see it) and the
 * network (frames in, frames out).
 *
 *   make -C firmware/test
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "picowi.h"
#include "kimnet.h"

uint64_t test_now_us;
pio_hw_t test_pio0;
dma_hw_t test_dma_hw;

static uint16_t mem_map[0x10000];
static int failures;

#define CHECK(cond, ...) do { if ( !( cond ) ) { printf( "FAIL %s:%d: ", __FILE__, __LINE__ ); \
    printf( __VA_ARGS__ ); printf( "\n" ); failures++; } } while ( 0 )

/* ------------------------------------------------- picowi stand-ins */

MACADDR my_mac = { 0x28, 0xcd, 0xc1, 0x00, 0x00, 0x01 };
MACADDR bcast_mac = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
IPADDR my_ip = { 192, 168, 0, 133 }, router_ip = { 192, 168, 0, 1 };

static event_handler_t handler;
bool add_event_handler( event_handler_t fn ) { handler = fn; return true; }
int link_check( void ) { return 1; }
void ip_cpy( BYTE *d, BYTE *s ) { memcpy( d, s, 4 ); }
WORD htons( WORD w ) { return (WORD)( ( w << 8 ) | ( w >> 8 ) ); }

int ip_add_eth( BYTE *buff, MACADDR dmac, MACADDR smac, WORD pcol )
{
    ETHERHDR *e = (ETHERHDR *)buff;
    memcpy( e->dest, dmac, 6 );
    memcpy( e->srce, smac, 6 );
    e->ptype = htons( pcol );
    return sizeof( ETHERHDR );
}

// Frames sent
static uint8_t sent[16][1600];
static int sent_len[16], nsent;
int ip_tx_eth( BYTE *buff, int len )
{
    memcpy( sent[nsent], buff, len );
    sent_len[nsent++] = len;
    return len;
}

// ARP cache
static struct { IPADDR ip; MACADDR mac; } arps[8];
static int narps;
void ip_save_arp( MACADDR mac, IPADDR addr )
{
    memcpy( arps[narps].ip, addr, 4 );
    memcpy( arps[narps++].mac, mac, 6 );
}
bool ip_find_arp( IPADDR addr, MACADDR mac )
{
    for ( int i = 0; i < narps; i++ )
    {
        if ( !memcmp( arps[i].ip, addr, 4 ) )
        {
            memcpy( mac, arps[i].mac, 6 );
            return true;
        }
    }
    return false;
}
static int arp_requests;
static IPADDR arp_asked;
int ip_tx_arp( MACADDR mac, IPADDR addr, WORD op )
{
    (void)mac;
    if ( op == ARPREQ )
    {
        arp_requests++;
        memcpy( arp_asked, addr, 4 );
    }
    return 1;
}

/* --------------------------------------------------------- the 6502 */

#define REG(off) ( KIMNET_BASE + (off) )

static uint8_t cpu_read( int addr )
{
    uint8_t v = mem_map[addr] & 0xFF;
    kimnet_bus_read( (uintptr_t)&mem_map[addr] );    // the interrupt after the read
    return v;
}

static void cpu_write( int addr, uint8_t v )
{
    if ( mem_map[addr] & ( 1 << 9 ) )               // writeable
    {
        mem_map[addr] = ( mem_map[addr] & ~0xFF ) | v;
    }
    kimnet_bus_write( (uintptr_t)&mem_map[addr] );
}

static void cpu_send( const uint8_t *p, int len )
{
    uint8_t enc[4000];
    int n = 0;
    enc[n++] = 0xC0;
    for ( int i = 0; i < len; i++ )
    {
        if ( p[i] == 0xC0 ) { enc[n++] = 0xDB; enc[n++] = 0xDC; }
        else if ( p[i] == 0xDB ) { enc[n++] = 0xDB; enc[n++] = 0xDD; }
        else enc[n++] = p[i];
    }
    enc[n++] = 0xC0;
    for ( int i = 0; i < n; i++ )
    {
        int spins = 0;
        while ( !( cpu_read( REG( KIMNET_STATUS ) ) & KIMNET_ST_TXROOM ) )
        {
            kimnet_poll();          // core 0 empties the ring meanwhile
            if ( ++spins > 10 ) { CHECK( 0, "no room to send" ); return; }
        }
        cpu_write( REG( KIMNET_TX ), enc[i] );
    }
}

// Receive one SLIP packet (polling STATUS); returns its length, -1 if none
static int cpu_receive( uint8_t *p, int max )
{
    int len = 0, idle = 0;
    bool esc = false, started = false;
    while ( idle < 20 )
    {
        if ( !( cpu_read( REG( KIMNET_STATUS ) ) & KIMNET_ST_RXREADY ) )
        {
            idle++;
            continue;
        }
        idle = 0;
        uint8_t b = cpu_read( REG( KIMNET_RX ) );
        if ( b == 0xC0 )
        {
            if ( started && len ) return len;
            started = true;
            continue;
        }
        if ( esc ) { b = b == 0xDC ? 0xC0 : b == 0xDD ? 0xDB : b; esc = false; }
        else if ( b == 0xDB ) { esc = true; continue; }
        if ( len < max ) p[len++] = b;
    }
    return -1;
}

/* ---------------------------------------------------------- packets */

static int make_ip( uint8_t *p, const uint8_t src[4], const uint8_t dst[4], int datalen )
{
    IPHDR *ip = (IPHDR *)p;
    memset( p, 0, sizeof( IPHDR ) );
    ip->vhl = 0x45;
    ip->len = htons( (WORD)( sizeof( IPHDR ) + datalen ) );
    ip->ttl = 64;
    ip->pcol = PICMP;
    memcpy( ip->sip, src, 4 );
    memcpy( ip->dip, dst, 4 );
    for ( int i = 0; i < datalen; i++ )     // include SLIP's special bytes
        p[sizeof( IPHDR ) + i] = (uint8_t)( i * 7 ) ^ ( i % 5 == 0 ? 0xC0 : i % 7 == 0 ? 0xDB : 0 );
    return sizeof( IPHDR ) + datalen;
}

static int deliver( const uint8_t *frame, int len )
{
    static uint8_t buf[1600];
    EVENT_INFO ei;
    memset( &ei, 0, sizeof( ei ) );
    memcpy( buf, frame, len );
    ei.chan = SDPCM_CHAN_DATA;
    ei.data = buf;
    ei.dlen = len;
    return handler( &ei );
}

static const uint8_t kim[4] = { 192, 168, 0, 134 };
static const uint8_t pc[4] = { 192, 168, 0, 10 };
static const uint8_t far[4] = { 8, 8, 8, 8 };
static const MACADDR pc_mac = { 0x00, 0x11, 0x22, 0x33, 0x44, 0x55 };
static const MACADDR router_mac = { 0x00, 0xaa, 0xbb, 0xcc, 0xdd, 0xee };

static void setup_block( const uint8_t *ip )
{
    memset( mem_map, 0, sizeof( mem_map ) );
    for ( int i = 0; i < 16; i++ )
        mem_map[REG( i )] = 1 << 9;                 // RAM, as the yaml makes it
    for ( int i = 0; i < 4; i++ )
        mem_map[REG( KIMNET_IP + i )] |= ip[i];
    const char *sig = "KNET";
    for ( int i = 0; i < 4; i++ )
        mem_map[REG( KIMNET_SIG + i )] |= (uint8_t)sig[i];
}

int main( void )
{
    uint8_t pkt[1600], got[1600];
    int len, n;

    /* Not active without the signature */
    memset( mem_map, 0, sizeof( mem_map ) );
    kimnet_init( mem_map );
    kimnet_poll();
    CHECK( ( mem_map[REG( 0 )] & 0xFF ) == 0, "status set without signature" );

    /* Active with it */
    setup_block( kim );
    kimnet_poll();
    uint8_t st = mem_map[REG( KIMNET_STATUS )] & 0xFF;
    CHECK( st & KIMNET_ST_ACTIVE, "not active: status %02x", st );
    CHECK( st & KIMNET_ST_TXROOM, "no tx room: status %02x", st );
    kimnet_poll();
    cpu_read( REG( KIMNET_STATUS ) );       // STATUS is refreshed after each read
    CHECK( cpu_read( REG( KIMNET_STATUS ) ) & KIMNET_ST_LINK, "no link flag" );

    /* 6502 -> local host: ARP first, then the packet */
    len = make_ip( pkt, kim, pc, 200 );
    cpu_send( pkt, len );
    kimnet_poll();
    CHECK( arp_requests == 1 && !memcmp( arp_asked, pc, 4 ), "no ARP request for the local host" );
    CHECK( nsent == 0, "sent before ARP answered" );
    ip_save_arp( (BYTE *)pc_mac, (BYTE *)pc );
    kimnet_poll();
    CHECK( nsent == 1, "pending packet not sent (%d)", nsent );
    CHECK( sent_len[0] == (int)sizeof( ETHERHDR ) + len, "frame length %d", sent_len[0] );
    CHECK( !memcmp( sent[0], pc_mac, 6 ) && !memcmp( sent[0] + 6, my_mac, 6 ), "frame MACs" );
    CHECK( !memcmp( sent[0] + sizeof( ETHERHDR ), pkt, len ), "frame payload differs" );

    /* 6502 -> far host: through the router */
    ip_save_arp( (BYTE *)router_mac, router_ip );
    len = make_ip( pkt, kim, far, 1000 );
    cpu_send( pkt, len );
    kimnet_poll();
    CHECK( nsent == 2 && !memcmp( sent[1], router_mac, 6 ), "not sent to the router" );
    CHECK( !memcmp( sent[1] + sizeof( ETHERHDR ), pkt, len ), "far payload differs" );

    /* network -> 6502 */
    uint8_t frame[1600];
    len = make_ip( frame + sizeof( ETHERHDR ), pc, kim, 300 );
    ip_add_eth( frame, my_mac, (BYTE *)pc_mac, PCOL_IP );
    CHECK( deliver( frame, sizeof( ETHERHDR ) + len ) == 1, "frame for the KIM-1 not claimed" );
    n = cpu_receive( got, sizeof( got ) );
    CHECK( n == len && !memcmp( got, frame + sizeof( ETHERHDR ), len ), "received %d of %d", n, len );

    /* two packets back to back */
    int len2 = make_ip( pkt + 800, pc, kim, 40 );
    ip_add_eth( pkt, my_mac, (BYTE *)pc_mac, PCOL_IP );
    memcpy( pkt + sizeof( ETHERHDR ), pkt + 800, len2 );
    deliver( frame, sizeof( ETHERHDR ) + len );
    deliver( pkt, sizeof( ETHERHDR ) + len2 );
    n = cpu_receive( got, sizeof( got ) );
    CHECK( n == len, "first of two: %d", n );
    n = cpu_receive( got, sizeof( got ) );
    CHECK( n == len2 && !memcmp( got, pkt + sizeof( ETHERHDR ), len2 ), "second of two: %d", n );

    /* not for us: left alone */
    len = make_ip( frame + sizeof( ETHERHDR ), pc, far, 20 );
    CHECK( deliver( frame, sizeof( ETHERHDR ) + len ) == 0, "claimed someone else's packet" );

    /* ARP request for the KIM-1: answered with our MAC and its IP */
    {
        uint8_t req[64];
        int k = ip_add_eth( req, bcast_mac, (BYTE *)pc_mac, PCOL_ARP );
        ARPKT *a = (ARPKT *)( req + k );
        memset( a, 0, sizeof( *a ) );
        a->op = htons( ARPREQ );
        memcpy( a->smac, pc_mac, 6 );
        memcpy( a->sip, pc, 4 );
        memcpy( a->dip, kim, 4 );
        nsent = 0;
        CHECK( deliver( req, k + sizeof( ARPKT ) ) == 1, "ARP request not claimed" );
        CHECK( nsent == 1, "no ARP reply" );
        ARPKT *r = (ARPKT *)( sent[0] + sizeof( ETHERHDR ) );
        CHECK( htons( r->op ) == ARPRESP && !memcmp( r->sip, kim, 4 ) && !memcmp( r->smac, my_mac, 6 )
               && !memcmp( r->dip, pc, 4 ) && !memcmp( sent[0], pc_mac, 6 ), "bad ARP reply" );
    }

    /* Learning the address from the first packet */
    setup_block( (const uint8_t[]){ 0, 0, 0, 0 } );
    // re-activate: drop the signature for a poll, then restore it
    mem_map[REG( KIMNET_SIG )] &= ~0xFF;
    kimnet_poll();
    setup_block( (const uint8_t[]){ 0, 0, 0, 0 } );
    kimnet_poll();
    len = make_ip( frame + sizeof( ETHERHDR ), pc, kim, 20 );
    ip_add_eth( frame, my_mac, (BYTE *)pc_mac, PCOL_IP );
    CHECK( deliver( frame, sizeof( ETHERHDR ) + len ) == 0, "claimed before the address is known" );
    len = make_ip( pkt, kim, pc, 20 );
    nsent = 0;
    cpu_send( pkt, len );
    kimnet_poll();
    CHECK( nsent == 1, "learned-address packet not sent" );
    len = make_ip( frame + sizeof( ETHERHDR ), pc, kim, 20 );
    CHECK( deliver( frame, sizeof( ETHERHDR ) + len ) == 1, "address not learned" );
    CHECK( cpu_receive( got, sizeof( got ) ) == len, "learned-address packet not received" );

    /* A full receive ring drops whole packets, never a half */
    {
        int received = 0;
        len = make_ip( frame + sizeof( ETHERHDR ), pc, kim, 1400 );
        for ( int i = 0; i < 10; i++ )
            deliver( frame, sizeof( ETHERHDR ) + len );
        while ( ( n = cpu_receive( got, sizeof( got ) ) ) > 0 )
        {
            CHECK( n == len && !memcmp( got, frame + sizeof( ETHERHDR ), len ), "damaged packet %d", n );
            received++;
        }
        CHECK( received >= 1 && received < 10, "ring did not fill as expected: %d", received );
    }

    printf( failures ? "%d FAILED\n" : "all passed\n", failures );
    return failures != 0;
}
