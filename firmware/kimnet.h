/*
 * KIMNET: a network port for the KIM-1 on the programmable memory card
 *
 * The 6502 sees a byte-wide serial port in the emulated memory and speaks
 * SLIP (RFC 1055) over it; the Pico carries the IP packets to and from the
 * WiFi network, answering ARP for the KIM-1's own IP address on its behalf
 * (proxy ARP), so the KIM-1 is a host of its own on the LAN.
 *
 * The port is enabled by the memory map itself: a 16-byte block at
 * KIMNET_BASE ending with the signature "KNET".  Without it nothing
 * changes.  The block:
 *
 *   +0      STATUS  read only: KIMNET_ST_* flags
 *   +1      RX      read only: the received byte, valid while
 *                   KIMNET_ST_RXREADY is set; reading it moves on
 *   +2      TX      write only: a byte to send (when KIMNET_ST_TXROOM)
 *   +3      (unused)
 *   +4..7   the KIM-1's IP address; 0.0.0.0: learn it from the first
 *           packet the KIM-1 sends
 *   +8..11  the netmask; 0.0.0.0 means 255.255.255.0
 *   +12..15 "KNET"
 *
 * Read STATUS until KIMNET_ST_RXREADY is set, then read RX; write TX while
 * KIMNET_ST_TXROOM is set.  Bytes are SLIP: packets end with $C0.  STATUS
 * is brought up to date just after each read of it (by the bus interrupt),
 * so a change shows one read later: poll it.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation, Version 3.
 */

#ifndef KIMNET_H
#define KIMNET_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/dma.h"

#define KIMNET_BASE         0xFBF0  // register block in the KIM-1 address space

// Offsets in the block
#define KIMNET_STATUS       0
#define KIMNET_RX           1
#define KIMNET_TX           2
#define KIMNET_IP           4
#define KIMNET_MASK         8
#define KIMNET_SIG          12      // "KNET"

#define KIMNET_ST_RXREADY   0x80    // RX holds a received byte
#define KIMNET_ST_TXROOM    0x40    // a byte may be written to TX
#define KIMNET_ST_LINK      0x20    // the WiFi link is up
#define KIMNET_ST_ACTIVE    0x01    // the port is enabled

// Memory emulation side (core 1, bus interrupts)
void kimnet_set_bus( io_rw_32 *read_addr, int dma_write_channel );
void kimnet_bus_read( uintptr_t addr );      // after every bus read
void kimnet_bus_write( uintptr_t addr );     // after every bus write
void kimnet_start_core1( void );            // when the FDC is not using core 1

// Network side (core 0)
void kimnet_init( uint16_t *mem_map );
void kimnet_poll( void );

#endif
