/*
 * NRXUSB_SFHSS_RX - Futaba S-FHSS receiver as a PC USB joystick: NRX01 (CC2500 module, J1) on NRXUSB
 * (CH32X035F8U6 + USB-A plug)
 *
 * RECEIVE ONLY. The CC2500 is never switched to transmit (no STX strobe in this code, PA power 0),
 * because NRX01 has no radio certification. Do not add any transmit function.
 * Protocol code ported from rcstick-f by opiopan (Apache-2.0, see LICENSE-rcstick-f.txt) through the
 * NRX01 (XIAO MG24) firmware Ver1.01 and the NRX04 firmware Ver1.00 (../NRX04_SFHSS_RX).
 * USB: ch32fun extralibs/fsusb (USBFS), descriptors in include/usb_config.h.
 *
 * Build: pio run
 * Write: WCH-LinkE -> J3 (1 GND, 2 3V3, 3 SWDIO, 4 SWCLK): pio run -t upload
 *        or over USB: short JP1 (BOOT) while plugging in, release, then pio run -e nrxusb_isp -t upload
 *
 * Pins (U1 CH32X035F8U6, see ../../NRXUSB/NRXUSB.kicad_sch rev 0.8)
 *   PA5 SCK / PA7 MOSI (SI) / PA6 MISO (SO)  SPI1 to NRX01 on J1
 *   PA0 CSn, PA4 GDO0 (EXTI4, rising = packet with CRC OK in the FIFO)
 *   PC16 D- / PC17 D+  USB (D+ pull-up inside, VDD 3.3 V setting)
 *   PA2 UART TX (USART2, J3 pin 5): status line every 0.5 s, 115200 8N1
 *   PB12 BIND (SW1 to GND, internal pull-up)
 *   PB3 LED_R, PB0 LED_G, PB1 LED_B (low = on)
 *   HSI 48 MHz (no crystal; USB uses the HSI as well)
 *
 * USB (HID joystick, same layout as the NRX01 BLE gamepad)
 *   8 axes 0..4096: X = CH1, Y = CH2, Z = CH3, Rx = CH4, Ry = CH5, Rz = CH6, Dial = CH7, Slider = CH8
 *   (the same values and axes as the Futaba WSC-1, measured side by side:
 *   value = 2048 - 3.2 * (us - 1520), rounded down, i.e. reversed: 880 us = 4096, 1520 us = 2048, 2160 us = 0). 8 buttons: 1..4 = CH5..CH8 above 1700 us, 5..8 = CH5..CH8 below 1340 us.
 *   Sent when a value changes (at most every 2 ms) and at least every 100 ms.
 *   Before the transmitter has been connected once: all axes centred.
 *   Signal lost for 1 s: failsafe. CH3 (throttle on Futaba) goes to 1100 us, the others hold.
 *
 * Binding
 *   No transmitter stored (first start): the first S-FHSS transmitter heard is bound.
 *   To bind again: hold BIND (SW1) while plugging in, or hold it for 1 s while running,
 *   or send the text "BIND" as feature report 0 (SET_REPORT; the test page has a button for it).
 *   Binding first tunes the frequency (FSCTRL0) to the transmitter, then measures the hopping timing.
 *   The transmitter ID and FSCTRL0 are kept in the last flash page (0x0800F700, 256 bytes).
 *
 * Version
 *   GET_REPORT (feature report, no report ID, 32 bytes) returns FW_REV as text: the test page shows it.
 *   SET_REPORT on the same feature report with the text "BIND" starts binding (see Binding).
 *
 * LED
 *   blue on: looking for the transmitter / blue fast blink: tuning the frequency /
 *   blue slow blink: measuring (binding) / green: connected / red fast blink: failsafe /
 *   (all colours are dimmed: switched on and off at 1 kHz by TIM3; green LED_G_DUTY %, red/blue LED_RB_DUTY % on)
 *   red slow blink: CC2500 not found (check NRX01 on J1)
 */
#include <stdio.h>
#include <string.h>
#include "ch32fun.h"
#include "fsusb.h"           // extralibs/fsusb.c is compiled through src/fsusb_build.c
#include "cc2500.h"
#include "sfhss.h"
#include "board.h"

#define FW_REV "NRXUSB S-FHSS RX Ver1.00"  // see ../../更新履歴.xlsx (sheet NRXUSB+NRX01)

#define PIN_GDO0   PA4
#define PIN_BIND   PB12
#define PIN_LED_R  PB3
#define PIN_LED_G  PB0
#define PIN_LED_B  PB1

#define FAILSAFE_US     1000000         // no valid packet for 1 s -> failsafe
#define LOG_US          500000
#define BIND_HOLD_US    1000000
#define HID_MIN_US      2000            // reports at most every 2 ms ...
#define HID_REFRESH_US  100000          // ... and at least every 100 ms
static const int16_t FAILSAFE_US_CH[SFHSS_NCH] = { -1, -1, 1100, -1, -1, -1, -1, -1 };   // -1 = hold

static CC2500CTX g_cc;
static SFHSSCTX  g_sf;
static uint8_t   g_everConnected, g_failsafe;
static uint16_t  g_out[SFHSS_NCH];
static volatile uint8_t g_ledOn;                             // bit0 red, bit1 green, bit2 blue (dimmed by TIM3)

// ---------------------------------------------------------------- interrupts on / off
static inline uint32_t irqSave(void)
{
    uint32_t m;
    __asm__ volatile ("csrrci %0, mstatus, 8" : "=r"(m) :: "memory");
    return m;
}
static inline void irqRestore(uint32_t m)
{
    if (m & 8) __asm__ volatile ("csrsi mstatus, 8" ::: "memory");
}

// ---------------------------------------------------------------- micros(): SysTick (48 MHz) -> us, 32 bit
// Only the low 32 bits of the 64-bit SysTick counter are used; they wrap after 89 s and are extended here.
static uint32_t s_usLastCnt, s_usAcc, s_usRem;
uint32_t micros(void)
{
    uint32_t m = irqSave();
    uint32_t c = SysTick->CNTL;
    s_usRem += c - s_usLastCnt;
    s_usLastCnt = c;
    uint32_t q = s_usRem / 48;
    s_usAcc += q;
    s_usRem -= q * 48;
    uint32_t r = s_usAcc;
    irqRestore(m);
    return r;
}

// ---------------------------------------------------------------- status UART (USART2 TX = PA2, J3 pin 5)
static char     s_lq[256];
static volatile uint8_t s_lqHead, s_lqTail;
void USART2_IRQHandler(void) INTERRUPT_DECORATOR;
void USART2_IRQHandler(void)
{
    if (s_lqTail != s_lqHead) {
        USART2->DATAR = (uint8_t)s_lq[s_lqTail];
        s_lqTail++;
    } else {
        USART2->CTLR1 &= ~USART_CTLR1_TXEIE;
    }
}
static void logInit(void)
{
    RCC->APB1PCENR |= RCC_APB1Periph_USART2;
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO;
    AFIO->PCFR1 &= ~AFIO_PCFR1_USART2_REMAP;                 // 000: TX PA2, RX PA3
    funPinMode(PA2, GPIO_CFGLR_OUT_10Mhz_AF_PP);
    USART2->BRR = (FUNCONF_SYSTEM_CORE_CLOCK + 57600) / 115200;
    USART2->CTLR1 = USART_CTLR1_UE | USART_CTLR1_TE;
    NVIC_EnableIRQ(USART2_IRQn);
}
static void logStr(const char *s)                            // never waits: drops what does not fit
{
    while (*s) {
        uint8_t n = (uint8_t)(s_lqHead + 1);
        if (n == s_lqTail) break;
        s_lq[s_lqHead] = *s++;
        s_lqHead = n;
    }
    USART2->CTLR1 |= USART_CTLR1_TXEIE;
}
#define LOGF(...) do { char _b[120]; snprintf(_b, sizeof(_b), __VA_ARGS__); logStr(_b); } while (0)

// ---------------------------------------------------------------- USB HID joystick report
static uint16_t usToAxis(uint16_t us)                        // same values as the Futaba WSC-1
{
    // WSC-1 (USB 1008:000A) and NRXUSB read side by side from one transmitter (CH1/CH2/CH4,
    // 2,200+ points each): w = floor(6912 - 3.2 * us) exactly. 1520 us -> 2048, larger us -> smaller value.
    int v = (34560 - 16 * (int)us) / 5;                      // = 6912 - 3.2 us, floor for v >= 0
    if (34560 - 16 * (int)us < 0) v = 0;
    return (uint16_t)(v > 4096 ? 4096 : v);
}
static void makeReport(uint8_t *r, const uint16_t *us)
{
    uint8_t buttons = 0;
    for (int i = 0; i < SFHSS_NCH; i++) {
        uint16_t v = usToAxis(us[i]);
        r[2 * i] = (uint8_t)v;
        r[2 * i + 1] = (uint8_t)(v >> 8);
    }
    for (int i = 0; i < 4; i++) {                            // CH5..CH8 as switches
        if (us[4 + i] > 1700) buttons |= (uint8_t)(1u << i);
        if (us[4 + i] < 1340) buttons |= (uint8_t)(1u << (4 + i));
    }
    r[16] = buttons;
}
// GET_REPORT (feature, no report ID) returns FW_REV, so the test page can show the version.
// SET_REPORT (feature, no report ID) with the text "BIND" asks the main loop to bind again.
// Everything else is stalled.
static uint8_t s_feature[NRXUSB_FEATURE_LEN];
int HandleHidUserGetReportSetup(struct _USBState *ctx, tusb_control_request_t *req)
{
    if ((req->wValue >> 8) != 3 || (req->wValue & 0xFF) != 0) return -1;   // feature report 0 only
    memset(s_feature, 0, sizeof(s_feature));
    strncpy((char *)s_feature, FW_REV, sizeof(s_feature) - 1);
    ctx->pCtrlPayloadPtr = s_feature;
    return req->wLength < sizeof(s_feature) ? req->wLength : (int)sizeof(s_feature);
}
static uint8_t s_cmd[NRXUSB_FEATURE_LEN];
static volatile uint8_t g_webBind;                           // set by SET_REPORT "BIND", cleared by the main loop
int HandleHidUserSetReportSetup(struct _USBState *ctx, tusb_control_request_t *req)
{
    if ((req->wValue >> 8) != 3 || (req->wValue & 0xFF) != 0) return -1;   // feature report 0 only
    memset(s_cmd, 0, sizeof(s_cmd));
    ctx->pCtrlPayloadPtr = s_cmd;                            // fsusb copies the data stage here
    return req->wLength < sizeof(s_cmd) ? req->wLength : (int)sizeof(s_cmd);
}
void HandleHidUserReportDataOut(struct _USBState *ctx, uint8_t *data, int len) { (void)ctx; (void)data; (void)len; }
int HandleHidUserReportDataIn(struct _USBState *ctx, uint8_t *data, int len) { (void)ctx; (void)data; return len; }
void HandleHidUserReportOutComplete(struct _USBState *ctx)
{
    (void)ctx;
    if (memcmp(s_cmd, "BIND", 4) == 0) g_webBind = 1;
}
static int usbConfigured(void) { return USBFSCTX.USBFS_DevEnumStatus != 0; }
static void hidSend(const uint16_t *us, uint32_t now)
{
    static uint8_t prev[NRXUSB_REPORT_LEN];
    static uint32_t last;
    static uint8_t sentOnce;
    if (!usbConfigured()) { sentOnce = 0; return; }
    uint32_t el = now - last;
    if (el < HID_MIN_US) return;
    uint8_t r[NRXUSB_REPORT_LEN];
    makeReport(r, us);
    if (sentOnce && !memcmp(r, prev, sizeof(r)) && el < HID_REFRESH_US) return;
    uint8_t *buf = USBFS_GetEPBufferIfAvailable(1);
    if (!buf) return;                                        // the PC has not read the last one yet
    memcpy(buf, r, sizeof(r));
    if (USBFS_SendEndpoint(1, sizeof(r)) == 0) {
        memcpy(prev, r, sizeof(r));
        last = now;
        sentOnce = 1;
    }
}

// ---------------------------------------------------------------- settings in the last flash page
// CH32X035: 256-byte pages, fast erase / fast page program (as WCH's FLASH_ErasePage_Fast /
// FLASH_ProgramPage_Fast). The program reads 62 KB at most, so the last page 0x0800F700 is free.
#define CFG_ADDR   0x0800F700u
#define CFG_WORDS  64
#define CFG_TXA    0xA5A50000u                               // word 0: 0xA5A5xxxx = transmitter ID xxxx
#define CFG_TRIM   0x5A5A0000u                               // word 1: 0x5A5A00nn = FSCTRL0 nn
#define FSCTRL0_DEFAULT (-30)                                // first NRX01; binding tunes it anyway
static int32_t cfgTxaddr(void)
{
    uint32_t w = ((volatile uint32_t *)CFG_ADDR)[0];
    return (w & 0xFFFF0000u) == CFG_TXA ? (int32_t)(w & 0xFFFF) : -1;
}
static int8_t cfgTrim(void)
{
    uint32_t w = ((volatile uint32_t *)CFG_ADDR)[1];
    return (w & 0xFFFFFF00u) == CFG_TRIM ? (int8_t)(w & 0xFF) : FSCTRL0_DEFAULT;
}
static void cfgSave(int32_t txaddr, int8_t trim)             // a few ms with interrupts off
{
    uint32_t w0 = txaddr >= 0 ? (CFG_TXA | (uint16_t)txaddr) : 0xFFFFFFFFu;
    uint32_t w1 = CFG_TRIM | (uint8_t)trim;
    uint32_t m = irqSave();
    FLASH->KEYR = FLASH_KEY1; FLASH->KEYR = FLASH_KEY2;
    FLASH->MODEKEYR = FLASH_KEY1; FLASH->MODEKEYR = FLASH_KEY2;
    // erase the page
    FLASH->CTLR = CR_PAGE_ER;
    FLASH->ADDR = CFG_ADDR;
    FLASH->CTLR = CR_PAGE_ER | CR_STRT_Set;
    while (FLASH->STATR & FLASH_STATR_BSY) {}
    FLASH->STATR = FLASH_STATR_EOP;
    // program the whole page. The CH32X035 works like the CH32V003 (as ch32fun's minichlink writes it):
    // reset the page buffer, load it one word at a time (BUF_LOAD after each word), then ADDR + STRT.
    // (The CH32V20x start bit, CTLR bit 21, does nothing here.)
    FLASH->CTLR = CR_PAGE_PG;
    FLASH->CTLR = CR_PAGE_PG | FLASH_CTLR_BUFRST;
    while (FLASH->STATR & FLASH_STATR_BSY) {}
    for (int i = 0; i < CFG_WORDS; i++) {
        ((volatile uint32_t *)CFG_ADDR)[i] = i == 0 ? w0 : (i == 1 ? w1 : 0xFFFFFFFFu);
        FLASH->CTLR = CR_PAGE_PG | FLASH_CTLR_BUFLOAD;
        while (FLASH->STATR & FLASH_STATR_BSY) {}
    }
    FLASH->ADDR = CFG_ADDR;
    FLASH->CTLR = CR_PAGE_PG | CR_STRT_Set;
    while (FLASH->STATR & FLASH_STATR_BSY) {}
    FLASH->STATR = FLASH_STATR_EOP;
    FLASH->CTLR = 0;
    FLASH->CTLR = CR_LOCK_Set | FLASH_CTLR_FLOCK;
    irqRestore(m);
}

// ---------------------------------------------------------------- watchdog (about 1 s)
static void wdgInit(void)
{
    IWDG->CTLR = 0x5555;
    IWDG->PSCR = 3;                                          // LSI / 32
    IWDG->RLDR = 4000;
    IWDG->CTLR = 0xAAAA;
    IWDG->CTLR = 0xCCCC;
}
static inline void wdgFeed(void) { IWDG->CTLR = 0xAAAA; }

// ---------------------------------------------------------------- LED (low = on)
// The LEDs are too bright at full current: TIM3 switches them at 1 kHz.
// Each period starts with the wanted colours on; CC1 switches green off, CC2 red and blue.
#define LED_G_DUTY      25              // % on time of the green LED (100 = always on)
#define LED_RB_DUTY     50              // % on time of the red and blue LEDs
#define LED_PWM_US      1000            // 1 kHz, too fast to see
static void led(int r, int g, int b)
{
    uint8_t m = (uint8_t)((r ? 1 : 0) | (g ? 2 : 0) | (b ? 4 : 0));
    g_ledOn = m;
    if (!(m & 1)) funDigitalWrite(PIN_LED_R, FUN_HIGH);      // off at once; on at the next period
    if (!(m & 2)) funDigitalWrite(PIN_LED_G, FUN_HIGH);
    if (!(m & 4)) funDigitalWrite(PIN_LED_B, FUN_HIGH);
}
void TIM3_IRQHandler(void) INTERRUPT_DECORATOR;
void TIM3_IRQHandler(void)
{
    uint16_t f = TIM3->INTFR;
    TIM3->INTFR = (uint16_t)~f;                              // clear the flags we saw
    uint8_t m = g_ledOn;
    if (f & TIM_UIF) {                                       // period start: on
        if (m & 1) funDigitalWrite(PIN_LED_R, FUN_LOW);
        if (m & 2) funDigitalWrite(PIN_LED_G, FUN_LOW);
        if (m & 4) funDigitalWrite(PIN_LED_B, FUN_LOW);
    }
    if (f & TIM_CC1IF) funDigitalWrite(PIN_LED_G, FUN_HIGH);                 // after LED_G_DUTY %
    if (f & TIM_CC2IF) { funDigitalWrite(PIN_LED_R, FUN_HIGH); funDigitalWrite(PIN_LED_B, FUN_HIGH); }  // after LED_RB_DUTY %
}
static void ledPwmInit(void)                                 // TIM3: 1 MHz count, 1 ms period, no pins
{
    RCC->APB1PCENR |= RCC_APB1Periph_TIM3;
    RCC->APB1PRSTR |= RCC_APB1Periph_TIM3;
    RCC->APB1PRSTR &= ~RCC_APB1Periph_TIM3;
    TIM3->PSC = (uint16_t)(FUNCONF_SYSTEM_CORE_CLOCK / 1000000 - 1);
    TIM3->ATRLR = LED_PWM_US - 1;
    TIM3->CH1CVR = LED_PWM_US * LED_G_DUTY / 100;
    TIM3->CH2CVR = LED_PWM_US * LED_RB_DUTY / 100;
    TIM3->SWEVGR = TIM_UG;
    TIM3->INTFR = 0;
    TIM3->DMAINTENR = TIM_UIE | TIM_CC1IE | TIM_CC2IE;
    TIM3->CTLR1 |= TIM_CEN;
    NVIC_EnableIRQ(TIM3_IRQn);
}

// ---------------------------------------------------------------- GDO0 (PA4) interrupt
void EXTI7_0_IRQHandler(void) INTERRUPT_DECORATOR;
void EXTI7_0_IRQHandler(void)
{
    if (EXTI->INTFR & (1u << 4)) {
        EXTI->INTFR = 1u << 4;
        sfhss_onPacketInterrupt(&g_sf);
    }
}

static const char *phaseName(int p)
{
    switch (p) {
    case SFHSS_TUNE_COARSE: case SFHSS_TUNE_UP: case SFHSS_TUNE_DOWN: return "TUNE";
    case SFHSS_BINDING:  return "BIND";
    case SFHSS_CONNECTED: case SFHSS_ABNORMAL_HOPPING: return "OK";
    case SFHSS_START_BINDING: case SFHSS_FINDING_RADIO: return "FIND";
    case SFHSS_BINDED: case SFHSS_CONNECTING1: case SFHSS_CONNECTING2: return "SYNC";
    default: return "INIT";
    }
}

static void startBind(void)                                  // forget the transmitter, bind the next one
{
    cfgSave(-1, g_sf.trim);
    g_sf.fixedTxaddr = -1;
    SFHSS_START_BINDING(&g_sf);
    LOGF("bind: waiting for an S-FHSS transmitter (keep only one switched on)\r\n");
}

int main(void)
{
    SystemInit();
    funGpioInitAll();

    // pins
    led(0, 0, 0);
    funPinMode(PIN_LED_R, GPIO_CFGLR_OUT_10Mhz_PP);
    funPinMode(PIN_LED_G, GPIO_CFGLR_OUT_10Mhz_PP);
    funPinMode(PIN_LED_B, GPIO_CFGLR_OUT_10Mhz_PP);
    funDigitalWrite(PIN_BIND, FUN_HIGH);                     // internal pull-up
    funPinMode(PIN_BIND, GPIO_CFGLR_IN_PUPD);
    funPinMode(PIN_GDO0, GPIO_CFGLR_IN_FLOAT);
    ledPwmInit();

    logInit();
    for (int i = 0; i < SFHSS_NCH; i++) g_out[i] = SFHSS_CENTERPOS_WIDTH;

    LOGF("\r\n%s - receive only, protocol code from rcstick-f by opiopan\r\n", FW_REV);

    // USB first, so the PC sees the joystick even when NRX01 is missing
    USBFSSetup();
    wdgInit();

    // CC2500 (NRX01 on J1)
    uint8_t partnum = 0, version = 0;
    while (!cc2500_init(&g_cc, &partnum, &version)) {
        LOGF("CC2500 not found (PARTNUM %02X VERSION %02X): check NRX01 on J1\r\n", partnum, version);
        uint32_t t0 = micros();
        while (micros() - t0 < 1000000) {
            uint32_t t = micros();
            led((t / 500000) & 1, 0, 0);
            hidSend(g_out, t);
            wdgFeed();
        }
    }
    LOGF("CC2500 PARTNUM %02X VERSION %02X\r\n", partnum, version);

    int bindHeld = !funDigitalRead(PIN_BIND);                // BIND held at power-up: bind again
    int32_t fixed = bindHeld ? -1 : cfgTxaddr();
    int8_t trim = cfgTrim();
    if (bindHeld && cfgTxaddr() >= 0) cfgSave(-1, trim);
    if (fixed >= 0) LOGF("bound transmitter %04X, fsctrl0 %d\r\n", (unsigned)fixed, trim);
    else LOGF("no bound transmitter: the first S-FHSS transmitter heard will be bound\r\n");

    sfhss_init(&g_sf, &g_cc, fixed);
    cc2500_writeRegister(&g_cc, CC2500_0C_FSCTRL0, (uint8_t)trim);
    g_sf.trim = trim;
    sfhss_calibrate(&g_sf);

    AFIO->EXTICR1 &= ~AFIO_EXTICR1_EXTI4;                    // EXTI4 = PA4
    EXTI->RTENR |= 1u << 4;
    EXTI->INTFR = 1u << 4;
    EXTI->INTENR |= 1u << 4;
    NVIC_EnableIRQ(EXTI7_0_IRQn);
    LOGF("calibrated 30 channels, looking for the transmitter...\r\n");

    uint32_t lastPoll = 0, lastLog = 0, bindStart = 0;
    uint32_t seenSeq = 0, lastNew = 0;                       // failsafe by new packets
    int recent = 0;
    int bindIgnore = bindHeld, bindDone = 0;
    while (1) {
        wdgFeed();
        int32_t now = (int32_t)micros();

        // GDO0 gives no new edge while an older packet is still in the FIFO: check RXBYTES every 300 us too
        if (!g_sf.received && g_sf.phase >= SFHSS_FINDING_RADIO && (uint32_t)now - lastPoll >= 300) {
            lastPoll = (uint32_t)now;
            uint8_t rxb = 0;
            cc2500_readStatusRegister(&g_cc, CC2500_3B_RXBYTES, &rxb);
            if ((rxb & 0x80) || (rxb & 0x7F) >= 15) {
                uint32_t m = irqSave();
                if (!g_sf.received) { g_sf.rtime = now; g_sf.rtimePolled = 1; g_sf.received = 1; }
                irqRestore(m);
            }
        }

        switch (sfhss_schedule(&g_sf, now)) {
        case SFHSSEV_TUNED:
            cfgSave(g_sf.fixedTxaddr, g_sf.trim);
            LOGF("frequency tuned: %d..%d -> fsctrl0 %d (saved)\r\n", g_sf.tuneMin, g_sf.tuneMax, g_sf.trim);
            break;
        case SFHSSEV_START_BINDING:
            LOGF("transmitter found, measuring hopping timing\r\n");
            break;
        case SFHSSEV_BINDED:
            if (g_sf.fixedTxaddr < 0) {
                g_sf.fixedTxaddr = g_sf.txaddr;
                cfgSave(g_sf.fixedTxaddr, g_sf.trim);
                LOGF("bound to transmitter %04X (saved)\r\n", (unsigned)g_sf.txaddr);
            }
            break;
        case SFHSSEV_CONNECTED:
            g_everConnected = 1;
            LOGF("connected\r\n");
            break;
        case SFHSSEV_LOST:
            LOGF("signal lost, resynchronising\r\n");
            break;
        default:
            break;
        }
        now = (int32_t)micros();

        // outputs / failsafe
        // "fresh" follows new packets (validSeq), not the time difference to lastValid: that difference
        // would wrap after 2^31 us (about 36 min) without a packet and end the failsafe.
        if (g_sf.validSeq != seenSeq) { seenSeq = g_sf.validSeq; lastNew = (uint32_t)now; recent = 1; }
        else if (recent && (uint32_t)now - lastNew >= FAILSAFE_US) recent = 0;   // stays 0 until a new packet
        int fresh = g_everConnected && recent;
        if (fresh) {
            if (g_failsafe) { g_failsafe = 0; LOGF("failsafe off\r\n"); }
            for (int i = 0; i < SFHSS_NCH; i++) g_out[i] = g_sf.data[i];
        } else if (g_everConnected && !g_failsafe) {
            g_failsafe = 1;
            LOGF("FAILSAFE\r\n");
            for (int i = 0; i < SFHSS_NCH; i++)
                if (FAILSAFE_US_CH[i] >= 0) g_out[i] = (uint16_t)FAILSAFE_US_CH[i];
        }
        hidSend(g_out, (uint32_t)now);

        // BIND button: held for 1 s -> bind again (the press at power-up counts only once)
        if (!funDigitalRead(PIN_BIND)) {
            if (!bindIgnore) {
                if (!bindStart) bindStart = (uint32_t)now | 1;
                else if (!bindDone && (uint32_t)now - bindStart >= BIND_HOLD_US) { bindDone = 1; startBind(); }
            }
        } else {
            bindIgnore = 0;
            bindStart = 0;
            bindDone = 0;
        }
        // "BIND" from the test page (SET_REPORT): same as holding BIND for 1 s
        if (g_webBind) {
            g_webBind = 0;
            LOGF("bind: asked over USB\r\n");
            startBind();
        }

        // LED
        uint32_t ms = (uint32_t)now / 1000;
        int p = g_sf.phase;
        if (g_failsafe)                                       led((ms / 100) & 1, 0, 0);
        else if (p >= SFHSS_CONNECTED)                        led(0, 1, 0);
        else if (p == SFHSS_BINDING)                          led(0, 0, (ms / 500) & 1);
        else if (p >= SFHSS_TUNE_COARSE && p <= SFHSS_TUNE_DOWN) led(0, 0, (ms / 125) & 1);
        else if (g_everConnected)                             led(0, 1, 0);   // resynchronising, < 1 s
        else                                                  led(0, 0, 1);

        // status line
        if ((uint32_t)now - lastLog >= LOG_US) {
            lastLog = (uint32_t)now;
            int r = g_sf.rssi >= 128 ? (int)g_sf.rssi - 256 : g_sf.rssi;
            LOGF("%u %u %u %u %u %u %u %u r%d n%u l%u %s%s%s\r\n",
                 g_out[0], g_out[1], g_out[2], g_out[3], g_out[4], g_out[5], g_out[6], g_out[7],
                 r / 2 - 72, (unsigned)g_sf.stat.rcv, (unsigned)g_sf.stat.lost,
                 phaseName(g_sf.phase), g_failsafe ? " FS" : "", usbConfigured() ? " USB" : "");
        }
    }
}
