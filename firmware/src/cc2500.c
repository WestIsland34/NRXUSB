/*
 * cc2500.c - TI CC2500 SPI driver for NRXUSB (CH32X035F8U6, ch32fun, SPI1 polled)
 *
 * Ported from rcstick-f (https://github.com/opiopan/rcstick-f) firmware/Src/cc2500.c
 * Copyright opiopan, Licensed under the Apache License, Version 2.0 (see LICENSE-rcstick-f.txt)
 * Modifications 2026: STM32 HAL -> CH32V006 SPI1 registers, DMA removed, timeouts added (NRX04);
 *                    pins changed for NRXUSB (CH32X035).
 *
 * NRXUSB: SPI1 default mapping SCK PA5, MOSI PA7 (SI), MISO PA6 (SO) to NRX01 on J1. CSn = PA0.
 * Mode 0, 48 MHz / 16 = 3 MHz (CC2500 burst max 6.5 MHz).
 */
#include <string.h>
#include "ch32fun.h"
#include "cc2500.h"
#include "board.h"

#define PIN_CSN PA0

static inline void csDown(void) { funDigitalWrite(PIN_CSN, FUN_LOW); }
static inline void csUp(void)   { funDigitalWrite(PIN_CSN, FUN_HIGH); }

static uint8_t xfer(uint8_t b)
{
    while (!(SPI1->STATR & SPI_STATR_TXE)) {}
    SPI1->DATAR = b;
    while (!(SPI1->STATR & SPI_STATR_RXNE)) {}
    return (uint8_t)SPI1->DATAR;
}

static void xferBuf(uint8_t *p, int n)            // in place
{
    for (int i = 0; i < n; i++) p[i] = xfer(p[i]);
    while (SPI1->STATR & SPI_STATR_BSY) {}
}

bool cc2500_init(CC2500CTX *ctx, uint8_t *partnum, uint8_t *version)
{
    ctx->bufpos = 0;
    RCC->APB2PCENR |= RCC_APB2Periph_SPI1 | RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO;
    csUp();
    funPinMode(PIN_CSN, GPIO_CFGLR_OUT_10Mhz_PP);
    funPinMode(PA5, GPIO_CFGLR_OUT_10Mhz_AF_PP);      // SCK
    funPinMode(PA7, GPIO_CFGLR_OUT_10Mhz_AF_PP);      // MOSI
    funPinMode(PA6, GPIO_CFGLR_IN_FLOAT);             // MISO
    AFIO->PCFR1 &= ~AFIO_PCFR1_SPI1_REMAP;               // default mapping
    SPI1->CTLR1 = 0;
    SPI1->CTLR1 = SPI_CTLR1_MSTR | SPI_CTLR1_SSM | SPI_CTLR1_SSI | (3u << 3);   // BR = 011: /16, CPOL 0, CPHA 0, MSB first
    SPI1->CTLR1 |= SPI_CTLR1_SPE;

    // reset: SRES, then SO stays high until the chip is ready
    csDown();
    xfer(CC2500_SRES);
    uint32_t t0 = micros();
    uint8_t r;
    do { r = xfer(CC2500_SNOP); } while (r == 0xFF && micros() - t0 < 10000);
    while (SPI1->STATR & SPI_STATR_BSY) {}
    csUp();

    uint8_t p = 0, v = 0;
    cc2500_readStatusRegister(ctx, CC2500_30_PARTNUM, &p);
    cc2500_readStatusRegister(ctx, CC2500_31_VERSION, &v);
    if (partnum) *partnum = p;
    if (version) *version = v;
    cc2500_strobe(ctx, CC2500_SIDLE);
    return p == CC2500_PARTNUM_VALUE;
}

int cc2500_strobe(CC2500CTX *ctx, uint8_t strobe)
{
    (void)ctx;
    uint8_t b = (uint8_t)(strobe | CC2500_READ_SINGLE);
    csDown(); xferBuf(&b, 1); csUp();
    return b;
}

int cc2500_writeRegister(CC2500CTX *ctx, uint8_t addr, uint8_t value)
{
    (void)ctx;
    uint8_t b[2] = { (uint8_t)(addr | CC2500_WRITE_SINGLE), value };
    csDown(); xferBuf(b, 2); csUp();
    return b[0];
}

int cc2500_readRegister(CC2500CTX *ctx, uint8_t addr, uint8_t *value)
{
    (void)ctx;
    uint8_t b[2] = { (uint8_t)(addr | CC2500_READ_SINGLE), 0 };
    csDown(); xferBuf(b, 2); csUp();
    *value = b[1];
    return b[0];
}

int cc2500_readStatusRegister(CC2500CTX *ctx, uint8_t addr, uint8_t *value)
{
    (void)ctx;
    uint8_t b[2] = { (uint8_t)(addr | CC2500_READ_BURST), 0 };
    csDown(); xferBuf(b, 2); csUp();
    *value = b[1];
    return b[0];
}

int cc2500_writeRegisterBurst(CC2500CTX *ctx, uint8_t addr, const uint8_t *values, int len)
{
    (void)ctx;
    uint8_t b[1 + 47];
    if (len > 47) return 0x80;
    b[0] = addr | CC2500_WRITE_BURST;
    memcpy(b + 1, values, len);
    csDown(); xferBuf(b, len + 1); csUp();
    return b[0];
}

int cc2500_waitForState(CC2500CTX *ctx, uint8_t state, uint32_t timeoutUs)
{
    (void)ctx;
    uint32_t t0 = micros();
    uint8_t r;
    csDown();
    do { r = xfer(CC2500_SNOP | CC2500_READ_SINGLE); }
    while ((r & CC2500_STATUS_STATE_BM) != state && micros() - t0 < timeoutUs);
    while (SPI1->STATR & SPI_STATR_BSY) {}
    csUp();
    return r;
}

void cc2500_beginMultipleOps(CC2500CTX *ctx) { ctx->bufpos = 0; }

void cc2500_commitMultipleOps(CC2500CTX *ctx)
{
    if (ctx->bufpos) { csDown(); xferBuf(ctx->buf, ctx->bufpos); csUp(); }
    ctx->bufpos = 0;
}

uint8_t *cc2500_addStrobeOps(CC2500CTX *ctx, uint8_t strobe)
{
    if (ctx->bufpos + 1 > CC2500_BULKOPSMAX) return 0;
    uint8_t *p = ctx->buf + ctx->bufpos;
    p[0] = strobe | CC2500_READ_SINGLE;
    ctx->bufpos += 1;
    return p;
}

uint8_t *cc2500_addWriteRegisterOps(CC2500CTX *ctx, uint8_t addr, uint8_t value)
{
    if (ctx->bufpos + 2 > CC2500_BULKOPSMAX) return 0;
    uint8_t *p = ctx->buf + ctx->bufpos;
    p[0] = addr | CC2500_WRITE_SINGLE;
    p[1] = value;
    ctx->bufpos += 2;
    return p;
}

uint8_t *cc2500_addReadFIFOOps(CC2500CTX *ctx, int length)
{
    if (ctx->bufpos + length + 1 > CC2500_BULKOPSMAX) return 0;
    uint8_t *p = ctx->buf + ctx->bufpos;
    p[0] = CC2500_3F_RXFIFO | CC2500_READ_BURST;
    memset(p + 1, 0, length);
    ctx->bufpos += length + 1;
    return p;
}
