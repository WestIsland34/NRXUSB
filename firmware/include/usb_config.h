// NRXUSB: USB の設定と記述子 (ch32fun extralibs/fsusb.c が読む)
// HID ジョイスティック 1 つ: 軸 8 本 (16 bit, 0..4096、Futaba WSC-1 と同じ値と軸) + ボタン 8 個 = 17 バイト、レポート ID なし。
// 機能レポート (Feature, ベンダー定義 32 バイト): GET_REPORT で FW_REV の文字 (例 "NRXUSB S-FHSS RX Ver1.00") を返す。
// SET_REPORT で "BIND" の文字を受け取ると、バインドをやり直す (BIND を 1 秒押したのと同じ)。
// テストページ (nrxusb_test.html) がこれを読んで版を表示する。
// 形は NRX01 ファーム (ble_link.cpp) の BLE ゲームパッドと同じ。
#ifndef _USB_CONFIG_H
#define _USB_CONFIG_H

#include "funconfig.h"
#include "ch32fun.h"

#define FUSB_BUFFERS_NUMBER   2 // EP0 + EP1 (ch32fun 135d35a 以降の書き方。無いと EP1 が使われない)
#define FUSB_EP1_MODE         USBFS_EP_MODE_TX // EP1 = IN (TX)
#define FUSB_SUPPORTS_SLEEP   0
#define FUSB_HID_INTERFACES   1
#define FUSB_CURSED_TURBO_DMA 0
#define FUSB_HID_USER_REPORTS 1 // the version feature report (GET_REPORT)
#define FUSB_IO_PROFILE       0
#define FUSB_USE_HPE          0
#define FUSB_USER_HANDLERS    0
#define FUSB_USE_DMA7_COPY    0
#define FUSB_VDD_5V           0 // U1 の VDD は U2 LDO の 3.3V
#define FUSB_FROM_RAM         0

#include "usb_defines.h"

// 1A86:FE10 = WCH (VID 1A86) の SDK の例の番号。WCH の正式な割り当てではない (2026-12-16 に使う人が決めた)。
#define FUSB_USB_VID 0x1A86
#define FUSB_USB_PID 0xFE10
#define FUSB_USB_REV 0x0100 // 1.00
#define FUSB_STR_MANUFACTURER u"Nishiyan Kobo"
#define FUSB_STR_PRODUCT      u"NRXUSB S-FHSS Receiver"
#define FUSB_STR_SERIAL       u"0001"

#define NRXUSB_REPORT_LEN 17
#define NRXUSB_FEATURE_LEN 32   // version string, zero padded

static const uint8_t device_descriptor[] = {
	18, 1,                  // bLength, DEVICE
	0x00, 0x02,             // USB 2.0
	0x00, 0x00, 0x00,       // class per interface
	64,                     // EP0 size
	(uint8_t)(FUSB_USB_VID), (uint8_t)(FUSB_USB_VID >> 8),
	(uint8_t)(FUSB_USB_PID), (uint8_t)(FUSB_USB_PID >> 8),
	(uint8_t)(FUSB_USB_REV), (uint8_t)(FUSB_USB_REV >> 8),
	1, 2, 3,                // strings: manufacturer, product, serial
	1,                      // 1 configuration
};

static const uint8_t JoyRepDesc[] = {
	0x05, 0x01,             // Usage Page (Generic Desktop)
	0x09, 0x04,             // Usage (Joystick)
	0xA1, 0x01,             // Collection (Application)
	0x09, 0x30, 0x09, 0x31, //   X (CH1 aileron), Y (CH2 elevator)
	0x09, 0x32, 0x09, 0x33, //   Z (CH3 throttle), Rx (CH4 rudder)
	0x09, 0x34, 0x09, 0x35, //   Ry (CH5), Rz (CH6)
	0x09, 0x37, 0x09, 0x36, //   Dial (CH7), Slider (CH8)  (as the WSC-1)
	0x15, 0x00,             //   Logical Minimum (0)
	0x26, 0x00, 0x10,       //   Logical Maximum (4096)
	0x75, 0x10,             //   Report Size (16)
	0x95, 0x08,             //   Report Count (8)
	0x81, 0x02,             //   Input (Data, Variable, Absolute)
	0x05, 0x09,             //   Usage Page (Button)
	0x19, 0x01, 0x29, 0x08, //   Buttons 1..8
	0x15, 0x00, 0x25, 0x01, //   0..1
	0x75, 0x01, 0x95, 0x08, //   8 x 1 bit
	0x81, 0x02,             //   Input (Data, Variable, Absolute)
	0x06, 0x00, 0xFF,       //   Usage Page (Vendor 0xFF00)       firmware version
	0x09, 0x01,             //   Usage (1)
	0x15, 0x00,             //   Logical Minimum (0)
	0x26, 0xFF, 0x00,       //   Logical Maximum (255)
	0x75, 0x08,             //   Report Size (8)
	0x95, NRXUSB_FEATURE_LEN, //   Report Count (32)
	0xB1, 0x02,             //   Feature (Data, Variable, Absolute)
	0xC0                    // End Collection
};

static const uint8_t config_descriptor[] = {
	// Configuration
	0x09, 0x02,
	34, 0x00,               // wTotalLength = 9 + 9 + 9 + 7
	0x01,                   // 1 interface
	0x01,                   // bConfigurationValue
	0x00,                   // iConfiguration
	0x80,                   // bus powered
	0x32,                   // 100 mA (CC2500 受信 約 17 mA + U1 + LED)

	// Interface 0: HID joystick
	0x09, 0x04,
	0x00, 0x00,             // interface 0, alt 0
	0x01,                   // 1 endpoint
	0x03, 0x00, 0x00,       // HID, no boot subclass, no protocol
	0x02,                   // iInterface = product string

	// HID descriptor
	0x09, 0x21,
	0x11, 0x01,             // HID 1.11
	0x00,                   // country
	0x01,                   // 1 report descriptor
	0x22, sizeof(JoyRepDesc), 0x00,

	// Endpoint 1 IN, interrupt
	0x07, 0x05,
	0x81,
	0x03,
	0x20, 0x00,             // 32 bytes (the report is 17)
	0x01,                   // every 1 ms
};

struct usb_string_descriptor_struct {
	uint8_t bLength;
	uint8_t bDescriptorType;
	uint16_t wString[];
};
const static struct usb_string_descriptor_struct string0 __attribute__((section(".rodata"))) = {
	4, 3, {0x0409}
};
const static struct usb_string_descriptor_struct string1 __attribute__((section(".rodata"))) = {
	sizeof(FUSB_STR_MANUFACTURER), 3, FUSB_STR_MANUFACTURER
};
const static struct usb_string_descriptor_struct string2 __attribute__((section(".rodata"))) = {
	sizeof(FUSB_STR_PRODUCT), 3, FUSB_STR_PRODUCT
};
const static struct usb_string_descriptor_struct string3 __attribute__((section(".rodata"))) = {
	sizeof(FUSB_STR_SERIAL), 3, FUSB_STR_SERIAL
};

// wValue (descriptor type << 8 | index) + wIndex << 16 -> data
const static struct descriptor_list_struct {
	uint32_t       lIndexValue;
	const uint8_t *addr;
	uint8_t        length;
} descriptor_list[] = {
	{0x00000100, device_descriptor, sizeof(device_descriptor)},
	{0x00000200, config_descriptor, sizeof(config_descriptor)},
	{0x00002200, JoyRepDesc, sizeof(JoyRepDesc)},              // report descriptor, interface 0
	{0x00002100, config_descriptor + 18, 9},                   // HID descriptor, interface 0
	{0x00000300, (const uint8_t *)&string0, 4},
	{0x04090301, (const uint8_t *)&string1, sizeof(FUSB_STR_MANUFACTURER)},
	{0x04090302, (const uint8_t *)&string2, sizeof(FUSB_STR_PRODUCT)},
	{0x04090303, (const uint8_t *)&string3, sizeof(FUSB_STR_SERIAL)},
};
#define DESCRIPTOR_LIST_ENTRIES ((sizeof(descriptor_list)) / (sizeof(struct descriptor_list_struct)))

#endif
