// usb_descriptors.c — Deskriptor USB Composite (UAC2 24-Bit DAC + WebUSB + MS OS 2.0)
#include "tusb.h"
#include "pico/unique_id.h"
#include <string.h>

// --------------------------------------------------------------------
// IDENTITAS PERANGKAT (VID 0x2E8A Raspberry Pi agar terbaca filter WebUSB)
// --------------------------------------------------------------------
#define USB_VID           0x2E8A
#define USB_PID           0x4B44   // "KD" = KNIGHT DAC
#define USB_BCD           0x0200   // USB 2.0 (Wajib >= 0x0200 untuk BOS / WebUSB)

// Penomoran Interface
enum {
  ITF_NUM_AUDIO_CONTROL = 0,
  ITF_NUM_AUDIO_STREAMING,
  ITF_NUM_VENDOR,
  ITF_NUM_TOTAL
};

// Penomoran Endpoint (RP2040 mendukung hingga 16 EP IN & 16 EP OUT)
#define EPNUM_AUDIO_OUT   0x01
#define EPNUM_AUDIO_FB    0x81
#define EPNUM_VENDOR_OUT  0x02
#define EPNUM_VENDOR_IN   0x82

// ID Entitas UAC2 (Harus sinkron dengan callback kontrol di main.c)
#define UAC2_ENTITY_INPUT_TERMINAL   0x01
#define UAC2_ENTITY_FEATURE_UNIT     0x02
#define UAC2_ENTITY_OUTPUT_TERMINAL  0x03
#define UAC2_ENTITY_CLOCK            0x04

// Kode Vendor Request untuk WebUSB & Windows WinUSB otomatis
enum {
  VENDOR_REQUEST_WEBUSB    = 0x01,
  VENDOR_REQUEST_MICROSOFT = 0x02
};

// --------------------------------------------------------------------
// 1. DEVICE DESCRIPTOR (COMPOSITE IAD)
// --------------------------------------------------------------------
tusb_desc_device_t const desc_device = {
  .bLength            = sizeof(tusb_desc_device_t),
  .bDescriptorType    = TUSB_DESC_DEVICE,
  .bcdUSB             = USB_BCD,
  .bDeviceClass       = TUSB_CLASS_MISC,
  .bDeviceSubClass    = MISC_SUBCLASS_COMMON,
  .bDeviceProtocol    = MISC_PROTOCOL_IAD,
  .bMaxPacketSize0    = CFG_TUD_ENDPOINT0_SIZE,

  .idVendor           = USB_VID,
  .idProduct          = USB_PID,
  .bcdDevice          = 0x0100,

  .iManufacturer      = 0x01,
  .iProduct           = 0x02,
  .iSerialNumber      = 0x03,

  .bNumConfigurations = 0x01
};

uint8_t const * tud_descriptor_device_cb(void) {
  return (uint8_t const *) &desc_device;
}

// --------------------------------------------------------------------
// 2. CONFIGURATION DESCRIPTOR (UAC2 143 BYTE + VENDOR WEBUSB 23 BYTE)
// --------------------------------------------------------------------
#define CONFIG_TOTAL_LEN  (TUD_CONFIG_DESC_LEN + CFG_TUD_AUDIO_FUNC_1_DESC_LEN + TUD_VENDOR_DESC_LEN)

uint8_t const desc_configuration[] = {
  // Configuration Header (9 byte)
  TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, CONFIG_TOTAL_LEN, 0x00, 250),

  // ==================================================================
  // FUNGSI 1: USB AUDIO CLASS 2.0 (TOTAL PERSIS 143 BYTE)
  // ==================================================================
  // 2.1 Interface Association Descriptor (IAD - 8 byte)
  0x08, TUSB_DESC_INTERFACE_ASSOCIATION, ITF_NUM_AUDIO_CONTROL, 2,
  TUSB_CLASS_AUDIO, AUDIO_FUNCTION_SUBCLASS_UNDEFINED, AUDIO_AF_VERSION_02_00, 0x00,

  // 2.2 Standard Audio Control Interface (Interface 0, Alt 0 - 9 byte)
  0x09, TUSB_DESC_INTERFACE, ITF_NUM_AUDIO_CONTROL, 0x00, 0x00,
  TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_CONTROL, AUDIO_INT_PROTOCOL_CODE_V2, 0x00,

  // 2.3 Class-Specific AC Interface Header (9 byte, total AC CS = 9+8+17+18+12 = 64 byte)
  0x09, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_HEADER,
  U16_TO_U8S_LE(0x0200),
  AUDIO_FUNC_HEADSET,
  U16_TO_U8S_LE(64),
  0x00,

  // 2.4 Clock Source Descriptor (ID 0x04, Internal Programmable Clock - 8 byte)
  0x08, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_CLOCK_SOURCE,
  UAC2_ENTITY_CLOCK,
  0x03, // Internal programmable clock
  0x07, // Clock Frequency & Validity host-accessible
  0x00, // Associated Terminal
  0x00, // iClockSource

  // 2.5 Input Terminal Descriptor (ID 0x01, USB Streaming Stereo L+R - 17 byte)
  0x11, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_INPUT_TERMINAL,
  UAC2_ENTITY_INPUT_TERMINAL,
  U16_TO_U8S_LE(AUDIO_TERM_TYPE_USB_STREAMING),
  0x00, // bAssocTerminal
  UAC2_ENTITY_CLOCK,
  0x02, // bNrChannels = 2 (Stereo)
  U32_TO_U8S_LE(AUDIO_CHANNEL_CONFIG_FRONT_LEFT | AUDIO_CHANNEL_CONFIG_FRONT_RIGHT),
  0x00, // iChannelNames
  U16_TO_U8S_LE(0x0000), // bmControls
  0x00, // iTerminal

  // 2.6 Feature Unit Descriptor (ID 0x02, Mute + Volume Master/L/R - 18 byte)
  0x12, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_FEATURE_UNIT,
  UAC2_ENTITY_FEATURE_UNIT,
  UAC2_ENTITY_INPUT_TERMINAL,
  U32_TO_U8S_LE(0x000F), // Master: Mute (R/W) + Volume (R/W)
  U32_TO_U8S_LE(0x0000), // Ch 1 (Left)
  U32_TO_U8S_LE(0x0000), // Ch 2 (Right)
  0x00, // iFeature

  // 2.7 Output Terminal Descriptor (ID 0x03, Headphones/DAC Line Out - 12 byte)
  0x0C, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_OUTPUT_TERMINAL,
  UAC2_ENTITY_OUTPUT_TERMINAL,
  U16_TO_U8S_LE(AUDIO_TERM_TYPE_OUT_HEADPHONES),
  0x00, // bAssocTerminal
  UAC2_ENTITY_FEATURE_UNIT,
  UAC2_ENTITY_CLOCK,
  U16_TO_U8S_LE(0x0000), // bmControls
  0x00, // iTerminal

  // 2.8 Standard AS Interface (Interface 1, Alt 0: Zero Bandwidth Standby - 9 byte)
  0x09, TUSB_DESC_INTERFACE, ITF_NUM_AUDIO_STREAMING, 0x00, 0x00,
  TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_STREAMING, AUDIO_INT_PROTOCOL_CODE_V2, 0x04,

  // 2.9 Standard AS Interface (Interface 1, Alt 1: Active 24-Bit Stereo - 9 byte)
  0x09, TUSB_DESC_INTERFACE, ITF_NUM_AUDIO_STREAMING, 0x01, 0x02,
  TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_STREAMING, AUDIO_INT_PROTOCOL_CODE_V2, 0x04,

  // 2.10 Class-Specific AS Interface Descriptor (16 byte)
  0x10, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AS_INTERFACE_AS_GENERAL,
  UAC2_ENTITY_INPUT_TERMINAL,
  0x00, // bmControls
  AUDIO_FORMAT_TYPE_I,
  U32_TO_U8S_LE(AUDIO_DATA_FORMAT_TYPE_I_PCM),
  0x02, // bNrChannels = 2
  U32_TO_U8S_LE(AUDIO_CHANNEL_CONFIG_FRONT_LEFT | AUDIO_CHANNEL_CONFIG_FRONT_RIGHT),
  0x00, // iChannelNames

  // 2.11 Type I Format Type Descriptor (4-Byte Subslot, 24-Bit Resolution - 6 byte)
  0x06, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AS_INTERFACE_FORMAT_TYPE,
  AUDIO_FORMAT_TYPE_I,
  0x04, // bSubslotSize = 4 byte (32-bit container)
  0x18, // bBitResolution = 24 bit murni

  // 2.12 Standard AS Isochronous Audio Data Endpoint (EP 0x01 OUT, Async - 7 byte)
  0x07, TUSB_DESC_ENDPOINT, EPNUM_AUDIO_OUT,
  (TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ASYNCHRONOUS | TUSB_ISO_EP_ATT_DATA),
  U16_TO_U8S_LE(CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX),
  0x01, // bInterval = 1 ms (Full-Speed USB)

  // 2.13 Class-Specific AS Isochronous Audio Data Endpoint (8 byte)
  0x08, TUSB_DESC_CS_ENDPOINT, AUDIO_CS_EP_SUBTYPE_GENERAL,
  0x00, // bmAttributes
  0x00, // bmControls
  0x00, // bLockDelayUnits
  U16_TO_U8S_LE(0x0000),

  // 2.14 Standard AS Isochronous Feedback Endpoint (EP 0x81 IN - 7 byte)
  0x07, TUSB_DESC_ENDPOINT, EPNUM_AUDIO_FB,
  (TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_NO_SYNC | TUSB_ISO_EP_ATT_EXPLICIT_FB),
  U16_TO_U8S_LE(4),
  0x01, // bInterval = 1 ms

  // ==================================================================
  // FUNGSI 2: WEBUSB VENDOR BULK INTERFACE (INTERFACE 2 - 23 BYTE)
  // ==================================================================
  TUD_VENDOR_DESCRIPTOR(ITF_NUM_VENDOR, 0x05, EPNUM_VENDOR_OUT, EPNUM_VENDOR_IN, CFG_TUD_VENDOR_EPSIZE)
};

uint8_t const * tud_descriptor_configuration_cb(uint8_t index) {
  (void) index;
  return desc_configuration;
}

// --------------------------------------------------------------------
// 3. BOS DESCRIPTOR (WEBUSB 1.0 + MICROSOFT OS 2.0)
// --------------------------------------------------------------------
#define BOS_TOTAL_LEN      (5 + 24 + 28)
#define MS_OS_20_DESC_LEN  0xB2 // 178 byte

uint8_t const desc_bos[] = {
  // BOS Header (5 byte)
  0x05, TUSB_DESC_BOS, U16_TO_U8S_LE(BOS_TOTAL_LEN), 0x02,

  // WebUSB Platform Capability Descriptor (24 byte)
  24, TUSB_DESC_DEVICE_CAPABILITY, DEVICE_CAPABILITY_PLATFORM, 0x00,
  0x38, 0xB6, 0x08, 0x34, 0xA9, 0x09, 0xA0, 0x47,
  0x8B, 0xFD, 0xA0, 0x76, 0x88, 0x15, 0xB6, 0x65,
  U16_TO_U8S_LE(0x0100), VENDOR_REQUEST_WEBUSB, 0x00,

  // Microsoft OS 2.0 Platform Capability Descriptor (28 byte)
  28, TUSB_DESC_DEVICE_CAPABILITY, DEVICE_CAPABILITY_PLATFORM, 0x00,
  0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
  0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
  U32_TO_U8S_LE(0x06030000),
  U16_TO_U8S_LE(MS_OS_20_DESC_LEN),
  VENDOR_REQUEST_MICROSOFT,
  0x00
};

uint8_t const * tud_descriptor_bos_cb(void) {
  return desc_bos;
}

// MS OS 2.0 Descriptor Set agar Interface 2 otomatis memakai driver WinUSB
uint8_t const desc_ms_os_20[] = {
  // Set Header (10 byte)
  0x0A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x03, 0x06, U16_TO_U8S_LE(MS_OS_20_DESC_LEN),

  // Configuration Subset Header (8 byte)
  0x08, 0x00, 0x01, 0x00, 0x00, 0x00, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 10),

  // Function Subset Header untuk Interface 2 (8 byte)
  0x08, 0x00, 0x02, 0x00, ITF_NUM_VENDOR, 0x00, U16_TO_U8S_LE(MS_OS_20_DESC_LEN - 18),

  // Compatible ID Descriptor: "WINUSB" (20 byte)
  0x14, 0x00, 0x03, 0x00,
  'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,

  // Registry Property Descriptor: DeviceInterfaceGUIDs (132 byte)
  0x84, 0x00, 0x04, 0x00,
  0x07, 0x00,
  0x2A, 0x00,
  'D',0,'e',0,'v',0,'i',0,'c',0,'e',0,'I',0,'n',0,'t',0,'e',0,'r',0,'f',0,'a',0,'c',0,'e',0,'G',0,'U',0,'I',0,'D',0,'s',0, 0,0,
  0x50, 0x00,
  '{',0,'C',0,'D',0,'B',0,'3',0,'B',0,'5',0,'A',0,'D',0,'-',0,'2',0,'9',0,'3',0,'B',0,'-',0,'4',0,'6',0,'6',0,'3',0,'-',0,
  'A',0,'A',0,'3',0,'6',0,'-',0,'1',0,'A',0,'A',0,'E',0,'4',0,'6',0,'4',0,'6',0,'3',0,'7',0,'7',0,'6',0,'}',0, 0,0, 0,0
};

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const * request) {
  if (stage != CONTROL_STAGE_SETUP) return true;

  if (request->bmRequestType_bit.type == TUSB_REQ_TYPE_VENDOR &&
      request->bRequest == VENDOR_REQUEST_MICROSOFT &&
      request->wIndex == 7) {
    return tud_control_xfer(rhport, request, (void *)(uintptr_t) desc_ms_os_20, sizeof(desc_ms_os_20));
  }
  return false;
}

// --------------------------------------------------------------------
// 4. STRING DESCRIPTORS (NAMA PERANGKAT & SERIAL UNIK FLASH RP2040)
// --------------------------------------------------------------------
static char serial_str[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];

static char const * string_desc_arr[] = {
  (const char[]) { 0x09, 0x04 },  // 0: English (US)
  "KNIGHT AUDIO",                 // 1: Manufacturer
  "KNIGHT-PCM 5102A PICO",        // 2: Product Name
  serial_str,                     // 3: Serial Number (Auto dari ID Chip)
  "KNIGHT 24-Bit Hi-Res Audio",   // 4: Audio Streaming Interface
  "KNIGHT WebUSB DSP Control"     // 5: WebUSB Interface
};

static uint16_t _desc_str[32];

uint16_t const * tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
  (void) langid;
  uint8_t chr_count;

  if (index == 0) {
    memcpy(&_desc_str[1], string_desc_arr[0], 2);
    chr_count = 1;
  } else {
    if (index == 3 && serial_str[0] == '\0') {
      pico_get_unique_board_id_string(serial_str, sizeof(serial_str));
    }
    if (index >= sizeof(string_desc_arr) / sizeof(string_desc_arr[0])) return NULL;

    const char * str = string_desc_arr[index];
    chr_count = (uint8_t) strlen(str);
    if (chr_count > 31) chr_count = 31;

    for (uint8_t i = 0; i < chr_count; i++) {
      _desc_str[1 + i] = str[i];
    }
  }

  _desc_str[0] = (uint16_t) ((TUSB_DESC_STRING << 8) | (2 * chr_count + 2));
  return _desc_str;
}
