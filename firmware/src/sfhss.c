/*
 * sfhss.c - Futaba S-FHSS receiver state machine (receive only), NRX04 (CH32V006) version, also used by NRXUSB (CH32X035)
 *
 * Ported from rcstick-f (https://github.com/opiopan/rcstick-f) firmware/Src/sfhss.c
 * Copyright opiopan, Licensed under the Apache License, Version 2.0 (see LICENSE-rcstick-f.txt)
 * Modifications 2026 for NRX01 / NRX04: see sfhss.h. The protocol logic (register set, channel plan,
 * hopping, packet layout, binding by interval measurement) is unchanged from rcstick-f.
 *
 * The CC2500 is never put into TX: no STX / SFSTXON strobe exists in this code and PA power is 0.
 */
#include <string.h>
#include "sfhss.h"

#define BINDING_MEASURE_COUNT 15
// 2026-11-29: tolerance widened from +-612 us (0.3 %) to +-2 %. On the XIAO MG24, micros() measured
// 205644 us for this interval (0.8 % long, probably the RC-based low-frequency clock behind micros()).
// Only this check uses the absolute value; the hopping timing uses the measured intervals.
#define LONG_INTERVAL_MAX (6801 * 30 + 4080)
#define LONG_INTERVAL_MIN (6801 * 30 - 4080)
#define LONG_INTERVAL_NOM (6801 * 30)
#define HOPPING_TIMEOUT 200
#define FALLBACK_COUNT 30
// 2026-11-29: resync used to wait on channel 0 only. Upstairs (multipath) channel 0 could be dead
// for a long time -> 46 s of failsafe while the other channels were fine. Now the resync channel
// moves on when nothing could be synchronised within RESYNC_MOVE_US (the transmitter visits every
// channel once in 30 frames = 204 ms, so 300 ms is enough to see a working channel twice).
#define RESYNC_MOVE_US 300000
#define RESYNC_STEP    11                       // next resync channel = (ch + 11) % 30: visits all 30

// 2026-11-30: bind-time frequency tuning (same method as Betaflight src/main/rx/cc2500_sfhss.c).
// Measured: the range that works is only ~25 steps wide and its centre differs per transmitter
// (NRX01 No1: Bumblebee -30, T-PRO -55), so a fixed FSCTRL0 cannot serve every transmitter.
#define TUNE_COARSE_STEP 16             // smaller than the working range, so one value hits it
#define TUNE_COARSE_US   220000         // the transmitter visits each channel once per 204 ms
#define TUNE_COARSE_KMAX 33             // base, +16, -16, +32, -32 ... covers -128..127 from any base
#define TUNE_FINE_STEP   4
#define TUNE_EDGE_US     880000         // no packet for 4 visits: past the edge

#define PACKET_LENGTH 15           // 13 data bytes + RSSI + LQI/CRC_OK (APPEND_STATUS)

// CC2500 registers 0x00..0x26 (see rcstick-f sfhss.c for the meaning of each value).
// Changed: IOCFG2 = 0x2E (GDO2 tri-state), IOCFG0 = 0x07 (GDO0 high when a packet with CRC OK is in the FIFO).
//          rcstick-f used GDO2 for the interrupt and a XOSC/192 clock on GDO0.
//          2026-11-30 MDMCFG2 0x83 -> 0x03 (DC blocking filter on, as Betaflight cc2500_sfhss.c). With the
//          filter off a weak signal was received only for FSCTRL0 -79..-31 (strong: -77..-9), so the
//          bind-time tuning gave -55 or -43 depending on the distance. With it on: -77..-9 at both, and
//          -31 lost 0.8 % instead of 67 % (range check, NRX01 No1 + T-PRO).
//          2026-11-30 starting point for the tests: every value that can be is now the one of Betaflight
//          src/main/rx/cc2500_sfhss.c (a receiver). The rcstick-f table was DeviationTX's TRANSMITTER table
//          (its comments: receive settings "irrelevant for TX"), so the receive-side values were never chosen
//          for receiving. Changed: 17 MCSM1 3C->0F, 1A BSCFG 1C->6C, (1B AGCCTRL2 43->03, undone), 1E WOREVT1 57->87
//          (reset value, WOR unused), 21 FREND1 B6->56, 23 FSCAL3 EA->A9, 25 FSCAL1 11->00.
//          Kept on purpose: 00 IOCFG2 2E (GDO2 not connected), 02 IOCFG0 07 (packet interrupt),
//          PATABLE 0 (never transmit: no technical conformity).
//          NRX01 Ver1.01 (2026-12-13): 07 PKTCTRL1 0C -> 04 (APPEND_STATUS only, as Betaflight). The datasheet says
//          CRC_AUTOFLUSH cannot be used with PKTCTRL0.CC2400_EN = 1 (S-FHSS needs it), and it did nothing:
//          the 2026-11-30 range tests still counted thousands of bad-CRC packets (stat.badcrc). Bad packets
//          are dropped by the CRC_OK bit of the appended status (parsePacket).
//          TEST2/TEST1/TEST0/FSTEST: Betaflight writes the reset values 88/31/0B/59, so they are not written.
//          2026-11-30 (range test, T-PRO 7 m away, RSSI about -68 dBm): AGCCTRL2 back to 0x43
//          (MAX_DVGA_GAIN = 01: the highest DVGA gain step is not used). Betaflight's 0x03 lost 20-39 %
//          of the packets there, 0x43 2-4 % (both receivers). BSCFG 6C and FREND1 56 were no worse.
//          Results: tools/range_test_2026-11-30_7m_regs.txt
static const uint8_t SFHSS_init_values[] = {
  /* 00 */ 0x2e, 0x2e, 0x07, 0x07, 0xD3, 0x91, 0x0D, 0x04,   // 07 PKTCTRL1: 0x04 = APPEND_STATUS (NRX01 Ver1.01; was 0x0C with CRC_AUTOFLUSH)
  /* 08 */ 0x0c, 0x29, 0x10, 0x06, 0x00, 0x5c, 0x4e, SFHSS_FREQ0_VAL + SFHSS_COARSE,
  /* 10 */ 0x7c, 0x43, 0x03, 0x23, 0x3b, 0x44, 0x07, 0x0f,   // 12 MDMCFG2: 0x03 = DC blocking filter ON; 17 MCSM1 0x0F (Betaflight)
  /* 18 */ 0x08, 0x1d, 0x6c, 0x43, 0x40, 0x91, 0x87, 0x6b,   // 1A BSCFG 0x6C (Betaflight), 1B AGCCTRL2 0x43 (NOT Betaflight, see below)
  /* 20 */ 0xf8, 0x56, 0x10, 0xa9, 0x0a, 0x00, 0x11          // 21 FREND1 0x56, 23 FSCAL3 0xA9, 25 FSCAL1 0x00 (Betaflight)
};

static void tuneChannel(SFHSSCTX *ctx)              // full calibration on one channel
{
    cc2500_beginMultipleOps(ctx->cc2500);
    cc2500_addStrobeOps(ctx->cc2500, CC2500_SIDLE);
    cc2500_addWriteRegisterOps(ctx->cc2500, CC2500_0A_CHANNR, SFHSS_CH(ctx));
    cc2500_addStrobeOps(ctx->cc2500, CC2500_SCAL);
    cc2500_commitMultipleOps(ctx->cc2500);
}

#define CC2500_23_FSCAL3 0x23
#define CC2500_24_FSCAL2 0x24

static void addCalWrites(SFHSSCTX *ctx)             // 2026-11-30: FSCAL3/2/1 of this channel (as Betaflight)
{
    cc2500_addWriteRegisterOps(ctx->cc2500, CC2500_23_FSCAL3, SFHSS_CALDATA(ctx)[0]);
    cc2500_addWriteRegisterOps(ctx->cc2500, CC2500_24_FSCAL2, SFHSS_CALDATA(ctx)[1]);
    cc2500_addWriteRegisterOps(ctx->cc2500, CC2500_25_FSCAL1, SFHSS_CALDATA(ctx)[2]);
}

static void tuneChannelFast(SFHSSCTX *ctx)          // use the stored calibration value
{
    cc2500_beginMultipleOps(ctx->cc2500);
    addCalWrites(ctx);
    cc2500_addWriteRegisterOps(ctx->cc2500, CC2500_0A_CHANNR, SFHSS_CH(ctx));
    cc2500_commitMultipleOps(ctx->cc2500);
}

static void tuneChannelFastWithFIFOFlush(SFHSSCTX *ctx)
{
    cc2500_beginMultipleOps(ctx->cc2500);
    cc2500_addStrobeOps(ctx->cc2500, CC2500_SIDLE);
    addCalWrites(ctx);
    cc2500_addWriteRegisterOps(ctx->cc2500, CC2500_0A_CHANNR, SFHSS_CH(ctx));
    cc2500_addStrobeOps(ctx->cc2500, CC2500_SFRX);
    cc2500_addStrobeOps(ctx->cc2500, CC2500_SRX);
    cc2500_commitMultipleOps(ctx->cc2500);
}

static void nextChannel(SFHSSCTX *ctx, uint8_t hopcode)
{
    uint8_t ch = ctx->ch;
    ch += hopcode + 2;
    if (ch > 29) {
        if (ch < 31)
            ch += hopcode + 2;
        ch -= 31;
    }
    ctx->ch = ch;
}

static void readPacket(SFHSSCTX *ctx)
{
    cc2500_beginMultipleOps(ctx->cc2500);
    ctx->pktbuf = cc2500_addReadFIFOOps(ctx->cc2500, PACKET_LENGTH);
    cc2500_commitMultipleOps(ctx->cc2500);
}

static void restartRx(SFHSSCTX *ctx)
{
    cc2500_strobe(ctx->cc2500, CC2500_SIDLE);
    cc2500_strobe(ctx->cc2500, CC2500_SFRX);
    tuneChannelFast(ctx);
    ctx->received = 0;
    cc2500_strobe(ctx->cc2500, CC2500_SRX);
}

static void setTrim(SFHSSCTX *ctx, int v, int32_t now)     // 2026-11-30: frequency tuning
{
    if (v < -128) v = -128;
    if (v > 127) v = 127;
    ctx->trim = (int8_t)v;
    cc2500_writeRegister(ctx->cc2500, 0x0C, (uint8_t)ctx->trim);   // FSCTRL0
    restartRx(ctx);                                               // IDLE -> RX: the synthesizer uses the new offset
    ctx->tuneT = now;
}

static int coarseValue(SFHSSCTX *ctx, int k)        // k = 0, 1, 2 ... -> base, base+16, base-16, base+32 ...
{
    int s = (k + 1) / 2;
    return ctx->tuneBase + ((k & 1) ? s : -s) * TUNE_COARSE_STEP;
}

static bool parsePacket(SFHSSCTX *ctx, uint8_t *cmd)
{
    ctx->received = 0;
    int32_t rtime = ctx->rtime;

    int rc = ctx->pktbuf[0];
    if (rc & CC2500_STATUS_CHIP_RDYn_BM) {
        ctx->lastFail = 1;
        return false;
    }
    if ((rc & CC2500_STATE_RX_OVERFLOW) == CC2500_STATE_RX_OVERFLOW) {
        cc2500_strobe(ctx->cc2500, CC2500_SFRX);    // overflow -> SFRX leaves the radio in IDLE
        cc2500_strobe(ctx->cc2500, CC2500_SRX);     // 2026-11-29: so go back to RX
        ctx->lastFail = 2;
        return false;
    }
    if ((rc & CC2500_STATUS_FIFO_BYTES_AVAILABLE_BM) < PACKET_LENGTH) {
        ctx->lastFail = 3;
        return false;
    }

    uint8_t *pkt = ctx->pktbuf + 1;
    if (!(pkt[14] & 0x80)) {                         // LQI byte bit 7 = CRC_OK
        ctx->stat.badcrc++;
        ctx->lastFail = 4;
        return false;
    }
    ctx->lqi = pkt[14] & 0x7F;                       // 2026-11-30: link quality (lower = better)
    uint16_t txaddr = (uint16_t)pkt[1] << 8 | pkt[2];
    uint8_t hopcode = ((pkt[11] & 0x7) << 2) | ((pkt[12] & 0xc0) >> 6);
    *cmd = pkt[12] & 0x3f;

    if (ctx->txaddr < 0) {
        ctx->txaddr = txaddr;
    }
    if (ctx->txaddr != txaddr) {
        ctx->stat.otherTx++;
        ctx->lastFail = 5;
        return false;
    }
    ctx->hopcode = hopcode;
    ctx->rssi = pkt[13];

    uint16_t data[4];
    data[0] = (((uint16_t)pkt[5] & 0x07) << 9) | ((uint16_t)pkt[6] << 1) | (((uint16_t)pkt[7] & 0x80) >> 7);
    data[1] = (((uint16_t)pkt[7] & 0x7f) << 5) | (((uint16_t)pkt[8] & 0xf8) >> 3);
    data[2] = (((uint16_t)pkt[8] & 0x07) << 9) | ((uint16_t)pkt[9] << 1) | (((uint16_t)pkt[10] & 0x80) >> 7);
    data[3] = (((uint16_t)pkt[10] & 0x7f) << 5) | (((uint16_t)pkt[11] & 0xf8) >> 3);

    // 2026-11-29 (tested with a Multiprotocol module, S-FHSS):
    //  - cmd bit 0x08 selects CH5..8 (cmd 0x0A / 0x0B), not bit 0x01. Bit 0x01 is only the first /
    //    second packet of the pair on one channel; both packets carry the same half.
    //  - the values are inverted: throttle low arrived as 2017, stick right / up as about 1024.
    //    out = 3040 - raw puts them the normal way round (centre 1520 stays 1520).
    for (int i = 0; i < 4; i++) data[i] = data[i] < 3040 ? (uint16_t)(3040 - data[i]) : 0;
    if (*cmd & 4) {
        ctx->stat.failsafe++;                         // failsafe positions from the transmitter: not applied
    } else {
        int offset = (*cmd & 0x08) ? 4 : 0;
        for (int i = 0; i < 4; i++) {
            ctx->data[offset + i] = data[i];
        }
    }

    if (ctx->phase == SFHSS_BINDING) {
        // 2026-11-29: slot = the packet's own position (cmd & 1), and a revisit of the channel that was
        // missed (interval = 2..4 cycles of 30 frames) is divided back to one cycle instead of failing.
        // With half the packets lost (upstairs) 16 revisits in a row never happened before.
        int s = *cmd & 1;
        if (ctx->rtimePolled) {
            // found by the RXBYTES poll: the time is late. Do not time it; the next interval just spans
            // two cycles (k = 2).
        } else if (ctx->measureCount[s] > 0) {
            int32_t raw = rtime - ctx->ptime[s];
            int32_t k = (raw + LONG_INTERVAL_NOM / 2) / LONG_INTERVAL_NOM;
            ctx->interval[s] = (k >= 1 && k <= 4) ? raw / k : raw;
            ctx->intervalSum[s] += ctx->interval[s];
        }
        if (!ctx->rtimePolled) {
            ctx->measureCount[s] += 1;
            ctx->ptime[s] = rtime;
        }
    } else {
        ctx->ptime[ctx->packetPos] = rtime;
    }
    ctx->packetPos = 1 - (*cmd & 1);
    ctx->lastValid = rtime;
    ctx->validSeq++;
    if (*cmd & 1) ctx->pairSeq++;
    return true;
}

void sfhss_init(SFHSSCTX *ctx, CC2500CTX *cc2500, int32_t fixedTxaddr)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->cc2500 = cc2500;
    ctx->phase = SFHSS_INIT;
    ctx->txaddr = -1;
    ctx->fixedTxaddr = fixedTxaddr;
    ctx->tuneLqiMax = 127;
    for (int i = 0; i < SFHSS_NCH; i++) ctx->data[i] = SFHSS_CENTERPOS_WIDTH;
    cc2500_writeRegisterBurst(ctx->cc2500, 0, SFHSS_init_values, sizeof(SFHSS_init_values));
}

void sfhss_calibrate(SFHSSCTX *ctx)
{
    for (int i = 0; i < SFHSS_CHNUM; i++) {
        ctx->ch = i;
        tuneChannel(ctx);
        cc2500_waitForState(ctx->cc2500, CC2500_STATE_IDLE, 2000);
        cc2500_readRegister(ctx->cc2500, CC2500_23_FSCAL3, &SFHSS_CALDATA(ctx)[0]);
        cc2500_readRegister(ctx->cc2500, CC2500_24_FSCAL2, &SFHSS_CALDATA(ctx)[1]);
        cc2500_readRegister(ctx->cc2500, CC2500_25_FSCAL1, &SFHSS_CALDATA(ctx)[2]);
    }
    ctx->phase = SFHSS_CALIBRATED;
}

SFHSS_EVENT sfhss_schedule(SFHSSCTX *ctx, int32_t now)
{
    SFHSS_EVENT rc = SFHSSEV_NONE;

    switch ((int)ctx->phase) {

    case SFHSS_CALIBRATED:
        ctx->ch = 0;
        if (ctx->fixedTxaddr < 0) {                    // 2026-11-30: new transmitter: tune the frequency first
            ctx->txaddr = -1;                          // learn the first transmitter heard; edges only count it
            ctx->packetPos = 0;
            ctx->tuneBase = ctx->trim;
            ctx->tuneK = 0;
            setTrim(ctx, ctx->tuneBase, now);
            ctx->phase = SFHSS_TUNE_COARSE;
            break;
        }
        restartRx(ctx);
        ctx->phase = SFHSS_START_BINDING;
        break;

    case SFHSS_TUNE_COARSE:                            // 2026-11-30: find any value that receives
        if (ctx->received) {
            uint8_t cmd;
            readPacket(ctx);
            if (parsePacket(ctx, &cmd)) {
                ctx->tuneFound = ctx->tuneGood = ctx->trim;
                ctx->phase = SFHSS_TUNE_UP;
                setTrim(ctx, ctx->trim + TUNE_FINE_STEP, now);
            }
        } else if (now - ctx->tuneT > TUNE_COARSE_US) {
            int v;
            do {
                if (++ctx->tuneK > TUNE_COARSE_KMAX) {     // nothing at any value: try another channel
                    ctx->tuneK = 0;
                    ctx->ch = (ctx->ch + RESYNC_STEP) % SFHSS_CHNUM;
                    ctx->stat.resyncMoves++;
                }
                v = coarseValue(ctx, ctx->tuneK);
            } while (v < -128 || v > 127);
            setTrim(ctx, v, now);
        }
        break;

    case SFHSS_TUNE_UP:                                // 2026-11-30: upper edge, then the lower edge
    case SFHSS_TUNE_DOWN: {
        bool up = ctx->phase == SFHSS_TUNE_UP;
        bool edge = false;
        if (ctx->received) {
            uint8_t cmd;
            readPacket(ctx);
            if (parsePacket(ctx, &cmd)) {
                if (ctx->lqi > ctx->tuneLqiMax) break;             // poor quality: wait for a better one (or the timeout)
                ctx->tuneGood = ctx->trim;
                int next = ctx->trim + (up ? TUNE_FINE_STEP : -TUNE_FINE_STEP);
                if (next < -128 || next > 127) edge = true;
                else setTrim(ctx, next, now);
            }
        } else if (now - ctx->tuneT > TUNE_EDGE_US) {
            edge = true;
        }
        if (!edge) break;
        if (up) {
            ctx->tuneMax = ctx->tuneGood;
            ctx->tuneGood = ctx->tuneFound;
            ctx->phase = SFHSS_TUNE_DOWN;
            setTrim(ctx, ctx->tuneFound - TUNE_FINE_STEP, now);
        } else {
            ctx->tuneMin = ctx->tuneGood;
            setTrim(ctx, ((int)ctx->tuneMin + (int)ctx->tuneMax) / 2, now);
            ctx->bindFails = 0;
            ctx->phase = SFHSS_START_BINDING;          // on the channel that worked
            rc = SFHSSEV_TUNED;
        }
        break;
    }

    case SFHSS_START_BINDING:
        if (ctx->bindFails >= 2) {                     // 2026-11-29: this channel does not work: try another
            ctx->ch = (ctx->ch + RESYNC_STEP) % SFHSS_CHNUM;
            ctx->bindFails = 0;
            ctx->stat.resyncMoves++;
        }
        ctx->syncStart = now;
        ctx->txaddr = ctx->fixedTxaddr;               // -1 = learn the first transmitter heard
        ctx->measureCount[0] = ctx->measureCount[1] = 0;
        ctx->interval[0] = ctx->interval[1] = 0;
        ctx->intervalSum[0] = ctx->intervalSum[1] = 0;
        ctx->packetPos = 0;                           // 2026-11-29: start clean: no stale packets in the FIFO
        restartRx(ctx);
        ctx->phase = SFHSS_FINDING_RADIO;
        rc = SFHSSEV_START_FINDING;
        break;

    case SFHSS_FINDING_RADIO:
        if (!ctx->received && now - ctx->syncStart > RESYNC_MOVE_US) {   // 2026-11-29: nothing here: another channel
            ctx->ch = (ctx->ch + RESYNC_STEP) % SFHSS_CHNUM;
            restartRx(ctx);
            ctx->syncStart = now;
            ctx->stat.resyncMoves++;
            break;
        }
        if (ctx->received) {
            ctx->phase = SFHSS_BINDING;
            rc = SFHSSEV_START_BINDING;
        }
        break;

    case SFHSS_BINDING:                                // stay on channel 0 and measure the packet intervals
        if (ctx->received) {
            uint8_t cmd;
            readPacket(ctx);
            if (!parsePacket(ctx, &cmd)) {
                break;
            }
            if (ctx->measureCount[cmd & 1] > 1) {
                int32_t interval = ctx->interval[cmd & 1];
                if (!(interval > LONG_INTERVAL_MIN && interval < LONG_INTERVAL_MAX)) {
                    ctx->bindFails++;
                    ctx->phase = SFHSS_START_BINDING;
                }
            }
            if (ctx->measureCount[0] > BINDING_MEASURE_COUNT &&
                ctx->measureCount[1] > BINDING_MEASURE_COUNT) {
                ctx->interval[0] = ctx->intervalSum[0] / (ctx->measureCount[0] - 1) / 30;
                ctx->interval[1] = ctx->intervalSum[1] / (ctx->measureCount[1] - 1) / 30;
                ctx->bindFails = 0;
                ctx->phase = SFHSS_BINDED;
                rc = SFHSSEV_BINDED;
            }
        } else if (now - ctx->rtime > 4 * LONG_INTERVAL_MAX) {   // 2026-11-29: up to 3 missed revisits are fine
            ctx->bindFails++;
            ctx->phase = SFHSS_START_BINDING;
        }
        break;

    case SFHSS_BINDED:
        // 2026-11-29: synchronise on the channel that just worked (binding) / where the signal was lost,
        // not always on channel 0 (it may be the dead one); the resync moves on if nothing comes.
        restartRx(ctx);
        ctx->syncStart = now;
        ctx->phase = SFHSS_CONNECTING1;
        rc = SFHSSEV_START_CONNECTING;
        break;

    case SFHSS_CONNECTING1:
        if (!ctx->received && now - ctx->syncStart > RESYNC_MOVE_US) {   // nothing usable here: try another channel
            ctx->ch = (ctx->ch + RESYNC_STEP) % SFHSS_CHNUM;
            restartRx(ctx);
            ctx->syncStart = now;
            ctx->stat.resyncMoves++;
            break;
        }
        if (ctx->received) {
            uint8_t cmd;
            readPacket(ctx);
            if (parsePacket(ctx, &cmd) && !(cmd & 1)) {
                ctx->phase = SFHSS_CONNECTING2;
            }
        }
        break;

    case SFHSS_CONNECTING2:
        if (!ctx->received && now - ctx->syncStart > RESYNC_MOVE_US) {   // the second packet never came here
            ctx->ch = (ctx->ch + RESYNC_STEP) % SFHSS_CHNUM;
            restartRx(ctx);
            ctx->syncStart = now;
            ctx->stat.resyncMoves++;
            ctx->phase = SFHSS_CONNECTING1;
            break;
        }
        if (ctx->received) {
            uint8_t cmd;
            readPacket(ctx);
            if (parsePacket(ctx, &cmd) && (cmd & 1)) {
                if (ctx->ptime[1] - ctx->ptime[0] > ctx->interval[0] / 2) {
                    ctx->phase = SFHSS_CONNECTING1;
                } else {
                    ctx->phase = SFHSS_CONNECTED;
                    ctx->skipCount = 0;
                    nextChannel(ctx, ctx->hopcode);
                    tuneChannelFast(ctx);
                    rc = SFHSSEV_CONNECTED;
                }
            }
        }
        break;

    case SFHSS_CONNECTED:
        if (ctx->received) {
            uint8_t cmd;
            readPacket(ctx);
            if (parsePacket(ctx, &cmd)) {
                ctx->stat.rcv++;
                if (ctx->skipCount > 0) {
                    ctx->skipCount = 0;
                    ctx->ptime[((cmd & 1) + 1) & 1] = now;
                }
                if (cmd & 1) {                         // second packet of the pair: hop
                    nextChannel(ctx, ctx->hopcode);
                    tuneChannelFast(ctx);
                }
            } else {
                // 2026-11-29: a rejected packet (bad CRC, cut short) is NOT a reason to hop. Hopping here
                // put the receiver ahead of the transmitter; there it heard the neighbouring channel
                // (bad CRC again), hopped again ... 30 times -> "signal lost". Stay on the channel with a
                // clean FIFO; only the timeout below hops.
                restartRx(ctx);
            }
        } else {
            int32_t elapse = now - ctx->ptime[ctx->packetPos];
            int32_t limit = (ctx->interval[ctx->packetPos] * (ctx->skipCount + 1)) + HOPPING_TIMEOUT;
            if (elapse > limit) {
                ctx->phase = SFHSS_ABNORMAL_HOPPING;
            }
        }
        break;

    case SFHSS_ABNORMAL_HOPPING: {                     // a packet was missed: hop blindly
        int skipnum = ctx->packetPos == 0 ? 2 : 1;
        // 2026-11-29: the second packet of the pair was missed, so ptime[0] is the first packet of THIS
        // frame and the next first packet is due one frame after it. The deadline below is
        // ptime[0] + interval * (skipCount + 1), one frame too late here: when the next first packet
        // was missed as well, the receiver stayed a frame too long, then followed the transmitter one
        // channel behind until "signal lost". Move the anchor back one frame to make it right.
        if (ctx->packetPos == 1) ctx->ptime[0] -= ctx->interval[0];
        ctx->skipCount++;
        ctx->missSeq++;                                // 2026-12-03 (1.6): the S.BUS output follows this
        if (ctx->skipCount < FALLBACK_COUNT) {
            ctx->stat.lost += skipnum;
            ctx->packetPos = 0;
            nextChannel(ctx, ctx->hopcode);
            tuneChannelFastWithFIFOFlush(ctx);
            ctx->phase = SFHSS_CONNECTED;
        } else {
            ctx->phase = SFHSS_BINDED;                 // resynchronise on channel 0, keep the transmitter
            rc = SFHSSEV_LOST;
        }
        break;
    }
    }
    return rc;
}
