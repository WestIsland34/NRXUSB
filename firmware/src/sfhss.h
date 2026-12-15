/*
 * sfhss.h - Futaba S-FHSS receiver state machine (receive only), NRX04 (CH32V006) version, also used by NRXUSB (CH32X035)
 *
 * Ported from rcstick-f (https://github.com/opiopan/rcstick-f) firmware/Inc/sfhss.h
 * Copyright opiopan, Licensed under the Apache License, Version 2.0 (see LICENSE-rcstick-f.txt)
 * Modifications 2026: the NRX01 (XIAO MG24) version Ver1.01 ported to C for the CH32V006 (8 KB RAM):
 * the diagnostic statistics (FREQEST log, per-channel counters, tuning log) are left out, the protocol
 * logic is the same.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "cc2500.h"
#include "board.h"

#define SFHSS_COARSE                0
#define SFHSS_FREQ0_VAL             0xC4
#define SFHSS_CHNUM                 30
#define SFHSS_CH(ctx)               ((ctx)->ch * 6 + 16)
#define SFHSS_CALDATA(ctx)          ((ctx)->caldata[(ctx)->ch])
#define SFHSS_START_BINDING(ctx)    ((ctx)->phase = SFHSS_CALIBRATED)

#define SFHSS_CENTERPOS_WIDTH       1520
#define SFHSS_NCH                   8

typedef enum {
    SFHSS_INIT = 0,
    SFHSS_CALIBRATED,
    SFHSS_START_BINDING,
    SFHSS_FINDING_RADIO,
    SFHSS_TUNE_COARSE,
    SFHSS_TUNE_UP,
    SFHSS_TUNE_DOWN,
    SFHSS_BINDING,
    SFHSS_BINDED,
    SFHSS_CONNECTING1,
    SFHSS_CONNECTING2,
    SFHSS_CONNECTED,
    SFHSS_PAKCET_RECEIVING,
    SFHSS_HOPPING,
    SFHSS_ABNORMAL_HOPPING,
} SFHSS_PHASE;

typedef enum {
    SFHSSEV_NONE = 0,
    SFHSSEV_START_FINDING,
    SFHSSEV_START_BINDING,
    SFHSSEV_BINDED,
    SFHSSEV_START_CONNECTING,
    SFHSSEV_CONNECTED,
    SFHSSEV_LOST,
    SFHSSEV_TUNED,
} SFHSS_EVENT;

typedef struct {
    uint32_t rcv;
    uint32_t lost;
    uint32_t failsafe;
    uint32_t badcrc;
    uint32_t otherTx;
    uint32_t resyncMoves;
} SFHSS_STAT;

typedef struct {
    CC2500CTX*          cc2500;
    int                 ch;
    volatile int        received;       // set by the GDO0 interrupt (or the RXBYTES poll)
    volatile int32_t    rtime;          // micros() at the interrupt
    volatile uint8_t    rtimePolled;    // rtime is only the time the poll found the packet (late)
    int32_t             ptime[2];
    int32_t             interval[2];
    int32_t             intervalSum[2];
    int                 measureCount[2];
    int                 skipCount;
    uint8_t*            pktbuf;
    int32_t             txaddr;
    int32_t             fixedTxaddr;
    SFHSS_PHASE         phase;
    uint8_t             packetPos;
    uint16_t            data[SFHSS_NCH];
    uint8_t             hopcode;
    uint8_t             rssi;
    int32_t             lastValid;
    uint32_t            validSeq;
    uint32_t            pairSeq;
    uint32_t            missSeq;
    int32_t             syncStart;
    uint8_t             bindFails;
    int8_t              trim;
    int8_t              tuneBase, tuneFound, tuneGood, tuneMin, tuneMax;
    uint8_t             tuneK;
    int32_t             tuneT;
    uint8_t             lqi;
    uint8_t             tuneLqiMax;
    uint8_t             lastFail;
    SFHSS_STAT          stat;
    uint8_t             caldata[SFHSS_CHNUM][3];
} SFHSSCTX;

void sfhss_init(SFHSSCTX *ctx, CC2500CTX *cc2500, int32_t fixedTxaddr);
void sfhss_calibrate(SFHSSCTX *ctx);
SFHSS_EVENT sfhss_schedule(SFHSSCTX *ctx, int32_t now);

static inline void sfhss_onPacketInterrupt(SFHSSCTX *ctx)
{
    ctx->rtime = (int32_t)micros();
    ctx->rtimePolled = 0;
    ctx->received = 1;
}
