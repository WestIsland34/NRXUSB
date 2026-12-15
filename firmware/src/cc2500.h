/*
 * cc2500.h - TI CC2500 SPI driver for NRXUSB (CH32X035F8U6, ch32fun, SPI1 polled)
 *
 * Ported from rcstick-f (https://github.com/opiopan/rcstick-f) firmware/Inc/cc2500.h
 * Copyright opiopan, Licensed under the Apache License, Version 2.0 (see LICENSE-rcstick-f.txt)
 * Modifications 2026: NRX01 (XIAO MG24) version ported to CH32V006 for NRX04, then used for NRXUSB (CH32X035).
 *
 * RECEIVE ONLY: the transmit strobes STX / SFSTXON are deliberately not defined.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define CC2500_WRITE_SINGLE     0x00
#define CC2500_WRITE_BURST      0x40
#define CC2500_READ_SINGLE      0x80
#define CC2500_READ_BURST       0xC0

#define CC2500_0A_CHANNR        0x0A
#define CC2500_0C_FSCTRL0       0x0C
#define CC2500_23_FSCAL3        0x23
#define CC2500_24_FSCAL2        0x24
#define CC2500_25_FSCAL1        0x25
#define CC2500_30_PARTNUM       0x30   // status registers: read with CC2500_READ_BURST
#define CC2500_31_VERSION       0x31
#define CC2500_3B_RXBYTES       0x3B
#define CC2500_3F_RXFIFO        0x3F

#define CC2500_SRES             0x30
#define CC2500_SCAL             0x33
#define CC2500_SRX              0x34
#define CC2500_SIDLE            0x36
#define CC2500_SFRX             0x3A
#define CC2500_SNOP             0x3D

#define CC2500_STATUS_CHIP_RDYn_BM              0x80
#define CC2500_STATUS_STATE_BM                  0x70
#define CC2500_STATUS_FIFO_BYTES_AVAILABLE_BM   0x0F
#define CC2500_STATE_IDLE                       0x00
#define CC2500_STATE_RX_OVERFLOW                0x60

#define CC2500_PARTNUM_VALUE    0x80
#define CC2500_BULKOPSMAX       40

typedef struct {
    int      bufpos;
    uint8_t  buf[CC2500_BULKOPSMAX];    // in place: command bytes out, response bytes back
} CC2500CTX;

bool cc2500_init(CC2500CTX *ctx, uint8_t *partnum, uint8_t *version);
int  cc2500_strobe(CC2500CTX *ctx, uint8_t strobe);
int  cc2500_writeRegister(CC2500CTX *ctx, uint8_t addr, uint8_t value);
int  cc2500_readRegister(CC2500CTX *ctx, uint8_t addr, uint8_t *value);
int  cc2500_writeRegisterBurst(CC2500CTX *ctx, uint8_t addr, const uint8_t *values, int len);
int  cc2500_readStatusRegister(CC2500CTX *ctx, uint8_t addr, uint8_t *value);
int  cc2500_waitForState(CC2500CTX *ctx, uint8_t state, uint32_t timeoutUs);

void     cc2500_beginMultipleOps(CC2500CTX *ctx);
void     cc2500_commitMultipleOps(CC2500CTX *ctx);
uint8_t *cc2500_addStrobeOps(CC2500CTX *ctx, uint8_t strobe);
uint8_t *cc2500_addWriteRegisterOps(CC2500CTX *ctx, uint8_t addr, uint8_t value);
uint8_t *cc2500_addReadFIFOOps(CC2500CTX *ctx, int length);   // returns [status, data...]
