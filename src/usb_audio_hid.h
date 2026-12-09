#pragma once
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include "config.h"

#define AUDIO_RING_FRAMES 2048
#define AUDIO_RING_MASK   (AUDIO_RING_FRAMES - 1)

struct StereoSample24 {
  int32_t l;
  int32_t r;
};

struct AudioRingBuffer {
  StereoSample24 buf[AUDIO_RING_FRAMES];
  std::atomic<uint32_t> writeIdx{0};
  std::atomic<uint32_t> readIdx{0};

  inline void __not_in_flash_func(clear)() {
    readIdx.store(writeIdx.load(std::memory_order_relaxed), std::memory_order_release);
  }

  inline uint32_t __not_in_flash_func(available)() const {
    uint32_t w = writeIdx.load(std::memory_order_acquire);
    uint32_t r = readIdx.load(std::memory_order_relaxed);
    return (w - r);
  }

  inline uint32_t __not_in_flash_func(freeSpace)() const {
    return AUDIO_RING_FRAMES - available() - 1;
  }

  inline bool __not_in_flash_func(push)(int32_t l, int32_t r) {
    uint32_t w = writeIdx.load(std::memory_order_relaxed);
    uint32_t rIdx = readIdx.load(std::memory_order_acquire);
    if ((w - rIdx) >= (AUDIO_RING_FRAMES - 1)) {
      return false;
    }
    buf[w & AUDIO_RING_MASK].l = l;
    buf[w & AUDIO_RING_MASK].r = r;
    writeIdx.store(w + 1, std::memory_order_release);
    return true;
  }

  inline bool __not_in_flash_func(pop)(StereoSample24& out) {
    uint32_t r = readIdx.load(std::memory_order_relaxed);
    uint32_t w = writeIdx.load(std::memory_order_acquire);
    if (r == w) {
      return false;
    }
    out = buf[r & AUDIO_RING_MASK];
    readIdx.store(r + 1, std::memory_order_release);
    return true;
  }
};

extern AudioRingBuffer g_audioRing;

// Total 182 byte: IAD(8) + StdAC(9) + CsAC(64) + AS_Alt0(9) + AS_Alt1_16b(46) + AS_Alt2_24b(46)
#define UAC2_TOTAL_DESC_LEN 182

static inline int32_t __not_in_flash_func(unpackS16LE)(const uint8_t* p) {
  int16_t val = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
  return ((int32_t)val) << 8; // Skalakan ke 24-bit signed untuk DSP
}

static inline int32_t __not_in_flash_func(unpackS24LE)(const uint8_t* p) {
  int32_t val = (int32_t)(((uint32_t)p[0] << 8) |
                          ((uint32_t)p[1] << 16) |
                          ((uint32_t)p[2] << 24));
  return val >> 8;
}

class Adafruit_USBD_UAC1 : public Adafruit_USBD_Interface {
public:
  uint8_t itf_ac = 0;
  uint8_t itf_as = 1;
  uint8_t ep_out = 0x01;

  virtual uint16_t getInterfaceDescriptor(uint8_t itfnum, uint8_t* buf, uint16_t bufsize) override {
    if (buf == nullptr) {
      itf_ac = itfnum;
      itf_as = itfnum + 1;
      TinyUSBDevice.allocInterface(2);
      ep_out = TinyUSBDevice.allocEndpoint(TUSB_DIR_OUT);
      return UAC2_TOTAL_DESC_LEN;
    }

    if (bufsize < UAC2_TOTAL_DESC_LEN) return 0;

    uint8_t str_idx = TinyUSBDevice.addStringDescriptor("KNIGHT UAC2 24B/96K");
    const uint16_t maxPkt = CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX;

    const uint8_t desc[UAC2_TOTAL_DESC_LEN] = {
      // --- 0. Interface Association Descriptor (IAD) (8 bytes) ---
      8, TUSB_DESC_INTERFACE_ASSOCIATION, itf_ac, 2,
      TUSB_CLASS_AUDIO, 0x00, AUDIO_FUNC_PROTOCOL_CODE_V2, 0x00,

      // --- 1. Standard AC Interface Descriptor (9 bytes) ---
      9, TUSB_DESC_INTERFACE, itf_ac, 0, 0,
      TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_CONTROL, AUDIO_INT_PROTOCOL_CODE_V2, str_idx,

      // --- 2. Class-Specific AC Interface Header UAC 2.0 (9 bytes) ---
      // wTotalLength CS AC = 9 + 8 + 17 + 18 + 12 = 64 bytes
      9, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AC_INTERFACE_HEADER,
      U16_TO_U8S_LE(0x0200),
      0x04, // Category: Headset / DAC
      U16_TO_U8S_LE(64),
      0x00,

      // --- 3. Clock Source Descriptor (ID = 0x04) (8 bytes) ---
      8, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AC_INTERFACE_CLOCK_SOURCE,
      0x04, // bClockID
      0x01, // bmAttributes: Internal clock
      0x07, // bmControls: Sampling Freq R/W (0x03) + Clock Validity R (0x04)
      0x00, // bAssocTerminal
      0x00, // iClockSource

      // --- 4. Input Terminal Descriptor (ID = 0x01, USB Streaming, Clock = 0x04) (17 bytes) ---
      17, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AC_INTERFACE_INPUT_TERMINAL,
      0x01, // bTerminalID
      U16_TO_U8S_LE(AUDIO_TERM_TYPE_USB_STREAMING),
      0x00, // bAssocTerminal
      0x04, // bCSourceID
      2,    // bNrChannels (Stereo)
      U32_TO_U8S_LE(0x00000003), // bmChannelConfig (FL + FR)
      0x00, // iChannelNames
      U16_TO_U8S_LE(0x0000), // bmControls
      0x00, // iTerminal

      // --- 5. Feature Unit Descriptor (ID = 0x02, Source = 0x01) (18 bytes) ---
      18, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AC_INTERFACE_FEATURE_UNIT,
      0x02, // bUnitID
      0x01, // bSourceID
      U32_TO_U8S_LE(0x0000000F), // Master: Mute R/W (0x03) + Volume R/W (0x0C)
      U32_TO_U8S_LE(0x00000000), // Ch 1
      U32_TO_U8S_LE(0x00000000), // Ch 2
      0x00, // iFeature

      // --- 6. Output Terminal Descriptor (ID = 0x03, Headphones, Source = 0x02, Clock = 0x04) (12 bytes) ---
      12, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AC_INTERFACE_OUTPUT_TERMINAL,
      0x03, // bTerminalID
      U16_TO_U8S_LE(AUDIO_TERM_TYPE_OUT_HEADPHONES),
      0x00, // bAssocTerminal
      0x02, // bSourceID
      0x04, // bCSourceID
      U16_TO_U8S_LE(0x0000), // bmControls
      0x00, // iTerminal

      // --- 7. Standard AS Interface Alt 0 (Zero Bandwidth) (9 bytes) ---
      9, TUSB_DESC_INTERFACE, itf_as, 0, 0,
      TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_STREAMING, AUDIO_INT_PROTOCOL_CODE_V2, 0,

      // ======================================================================
      // --- 8. Standard AS Interface Alt 1 (16-bit Stereo PCM) (46 bytes) ---
      // ======================================================================
      9, TUSB_DESC_INTERFACE, itf_as, 1, 1,
      TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_STREAMING, AUDIO_INT_PROTOCOL_CODE_V2, 0,

      // CS AS General (16 bytes)
      16, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AS_INTERFACE_AS_GENERAL,
      0x01, // bTerminalLink
      0x00, // bmControls
      0x01, // bFormatType: FORMAT_TYPE_I
      U32_TO_U8S_LE(0x00000001), // bmFormats: PCM
      2,    // bNrChannels
      U32_TO_U8S_LE(0x00000003), // bmChannelConfig
      0x00, // iChannelNames

      // Format Type I: 2 bytes/slot, 16-bit (6 bytes)
      6, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AS_INTERFACE_FORMAT_TYPE,
      0x01, 2, 16,

      // Standard Isochronous OUT Endpoint UAC 2.0 (7 bytes)
      7, TUSB_DESC_ENDPOINT, ep_out,
      (uint8_t)((uint8_t)TUSB_XFER_ISOCHRONOUS | (uint8_t)TUSB_ISO_EP_ATT_ADAPTIVE | (uint8_t)TUSB_ISO_EP_ATT_DATA),
      U16_TO_U8S_LE(maxPkt),
      1,

      // CS Isochronous Audio Data Endpoint UAC 2.0 (8 bytes)
      8, TUSB_DESC_CS_ENDPOINT, AUDIO20_CS_EP_SUBTYPE_GENERAL,
      0x00, 0x00, 0x00, U16_TO_U8S_LE(0x0000),

      // ======================================================================
      // --- 9. Standard AS Interface Alt 2 (24-bit Stereo PCM) (46 bytes) ---
      // ======================================================================
      9, TUSB_DESC_INTERFACE, itf_as, 2, 1,
      TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_STREAMING, AUDIO_INT_PROTOCOL_CODE_V2, 0,

      // CS AS General (16 bytes)
      16, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AS_INTERFACE_AS_GENERAL,
      0x01, // bTerminalLink
      0x00, // bmControls
      0x01, // bFormatType: FORMAT_TYPE_I
      U32_TO_U8S_LE(0x00000001), // bmFormats: PCM
      2,    // bNrChannels
      U32_TO_U8S_LE(0x00000003), // bmChannelConfig
      0x00, // iChannelNames

      // Format Type I: 3 bytes/slot, 24-bit (6 bytes)
      6, TUSB_DESC_CS_INTERFACE, AUDIO20_CS_AS_INTERFACE_FORMAT_TYPE,
      0x01, 3, 24,

      // Standard Isochronous OUT Endpoint UAC 2.0 (7 bytes)
      7, TUSB_DESC_ENDPOINT, ep_out,
      (uint8_t)((uint8_t)TUSB_XFER_ISOCHRONOUS | (uint8_t)TUSB_ISO_EP_ATT_ADAPTIVE | (uint8_t)TUSB_ISO_EP_ATT_DATA),
      U16_TO_U8S_LE(maxPkt),
      1,

      // CS Isochronous Audio Data Endpoint UAC 2.0 (8 bytes)
      8, TUSB_DESC_CS_ENDPOINT, AUDIO20_CS_EP_SUBTYPE_GENERAL,
      0x00, 0x00, 0x00, U16_TO_U8S_LE(0x0000)
    };

    memcpy(buf, desc, UAC2_TOTAL_DESC_LEN);
    return UAC2_TOTAL_DESC_LEN;
  }
};

static uint8_t const desc_hid_consumer[] = {
  TUD_HID_REPORT_DESC_CONSUMER()
};

extern Adafruit_USBD_UAC1 g_usbAudio;
extern Adafruit_USBD_HID  g_usbHid;

static uint8_t s_usbCfgBuf[512];

inline void initUsbComposite() {
  TinyUSBDevice.setConfigurationBuffer(s_usbCfgBuf, sizeof(s_usbCfgBuf));
  TinyUSBDevice.setManufacturerDescriptor(USB_MANUFACTURER);
  TinyUSBDevice.setProductDescriptor(USB_PRODUCT_NAME);
  TinyUSBDevice.setID(USB_VID_DEFAULT, USB_PID_DEFAULT);

  g_usbHid.setPollInterval(4);
  g_usbHid.setReportDescriptor(desc_hid_consumer, sizeof(desc_hid_consumer));

  TinyUSBDevice.addInterface(g_usbAudio);
  TinyUSBDevice.addInterface(g_usbHid);

  if (!TinyUSBDevice.isInitialized()) {
    TinyUSBDevice.begin(0);
  }

  TinyUSBDevice.detach();
  delay(300);
  TinyUSBDevice.attach();
}

inline void sendHidVolumeStep(int8_t dir) {
  if (!TinyUSBDevice.mounted() || !g_usbHid.ready()) return;
  uint16_t usage = 0;
  if (dir > 0)      usage = HID_USAGE_CONSUMER_VOLUME_INCREMENT;
  else if (dir < 0) usage = HID_USAGE_CONSUMER_VOLUME_DECREMENT;
  else              usage = HID_USAGE_CONSUMER_MUTE;

  g_usbHid.sendReport16(0, usage);
  delay(8);
  g_usbHid.sendReport16(0, 0);
}

static uint8_t s_rxScratch[CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX];

extern "C" {

bool __not_in_flash_func(tud_audio_rx_done_post_isr)(uint8_t rhport, uint16_t n_bytes_received, uint8_t func_id, uint8_t ep_out, uint8_t cur_alt_setting) {
  (void)rhport; (void)func_id; (void)ep_out;
  if (cur_alt_setting == 0 || n_bytes_received == 0) return true;

  uint16_t avail = tud_audio_available();
  if (avail > sizeof(s_rxScratch)) avail = sizeof(s_rxScratch);

  uint16_t rd = tud_audio_read(s_rxScratch, avail);

  if (cur_alt_setting == 1) {
    // Alt 1: 16-bit Stereo (4 byte per frame)
    uint16_t frames = rd / 4;
    for (uint16_t i = 0; i < frames; i++) {
      const uint8_t* p = &s_rxScratch[i * 4];
      g_audioRing.push(unpackS16LE(p), unpackS16LE(p + 2));
    }
  } else if (cur_alt_setting == 2) {
    // Alt 2: 24-bit Stereo (6 byte per frame)
    uint16_t frames = rd / 6;
    for (uint16_t i = 0; i < frames; i++) {
      const uint8_t* p = &s_rxScratch[i * 6];
      g_audioRing.push(unpackS24LE(p), unpackS24LE(p + 3));
    }
  }
  return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  (void)rhport;
  uint8_t alt = tu_u16_low(p_request->wValue);
  if (alt == 1) {
    g_audioRing.clear();
    g_shared.bitDepth.store(16, std::memory_order_release);
    g_shared.streamActive.store(true, std::memory_order_release);
  } else if (alt == 2) {
    g_audioRing.clear();
    g_shared.bitDepth.store(24, std::memory_order_release);
    g_shared.streamActive.store(true, std::memory_order_release);
  } else {
    g_shared.streamActive.store(false, std::memory_order_release);
  }
  return true;
}

bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  (void)rhport; (void)p_request;
  g_shared.streamActive.store(false, std::memory_order_release);
  return true;
}

// UAC 2.0 Entity Control Requests (Clock Source ID=0x04 & Feature Unit ID=0x02)
bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request, uint8_t* pBuff) {
  (void)rhport;
  uint8_t ctrlSel  = tu_u16_high(p_request->wValue);
  uint8_t entityID = tu_u16_high(p_request->wIndex);

  // Clock Source (ID = 0x04) -> Set Sample Rate
  if (entityID == 0x04) {
    if (ctrlSel == AUDIO20_CS_CTRL_SAM_FREQ && p_request->wLength >= 4) {
      uint32_t sr = (uint32_t)pBuff[0] |
                    ((uint32_t)pBuff[1] << 8) |
                    ((uint32_t)pBuff[2] << 16) |
                    ((uint32_t)pBuff[3] << 24);
      if (sr == 44100 || sr == 48000 || sr == 96000) {
        g_shared.sampleRateHz.store(sr, std::memory_order_release);
        g_audioRing.clear();
        return true;
      }
    }
    return false;
  }

  // Feature Unit (ID = 0x02) -> Mute & Volume
  if (entityID == 0x02) {
    if (ctrlSel == AUDIO20_FU_CTRL_MUTE && p_request->wLength >= 1) {
      g_shared.hostMuted.store(pBuff[0] != 0, std::memory_order_release);
      return true;
    }
    if (ctrlSel == AUDIO20_FU_CTRL_VOLUME && p_request->wLength >= 2) {
      int16_t volRaw = (int16_t)(pBuff[0] | (pBuff[1] << 8));
      int32_t vol01dB = ((int32_t)volRaw * 10) / 256;
      g_shared.hostVol01dB.store(vol01dB, std::memory_order_release);
      return true;
    }
  }
  return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  uint8_t ctrlSel  = tu_u16_high(p_request->wValue);
  uint8_t entityID = tu_u16_high(p_request->wIndex);

  // Clock Source (ID = 0x04)
  if (entityID == 0x04) {
    if (ctrlSel == AUDIO20_CS_CTRL_SAM_FREQ) {
      if (p_request->bRequest == AUDIO20_CS_REQ_CUR) {
        uint32_t sr = g_shared.sampleRateHz.load(std::memory_order_acquire);
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &sr, sizeof(sr));
      } else if (p_request->bRequest == AUDIO20_CS_REQ_RANGE) {
        // Daftar 3 sample rate diskrit (44.1k, 48k, 96k) sesuai format UAC 2.0 Range
        struct __attribute__((packed)) {
          uint16_t wNumSubRanges;
          struct {
            uint32_t bMin;
            uint32_t bMax;
            uint32_t bRes;
          } sub[3];
        } srRange = {
          3,
          {
            { 44100, 44100, 0 },
            { 48000, 48000, 0 },
            { 96000, 96000, 0 }
          }
        };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &srRange, sizeof(srRange));
      }
    } else if (ctrlSel == AUDIO20_CS_CTRL_CLK_VALID) {
      uint8_t valid = 1;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &valid, sizeof(valid));
    }
    return false;
  }

  // Feature Unit (ID = 0x02)
  if (entityID == 0x02) {
    if (ctrlSel == AUDIO20_FU_CTRL_MUTE) {
      uint8_t m = g_shared.hostMuted.load(std::memory_order_acquire) ? 1 : 0;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &m, 1);
    }
    if (ctrlSel == AUDIO20_FU_CTRL_VOLUME) {
      if (p_request->bRequest == AUDIO20_CS_REQ_CUR) {
        int16_t v = (int16_t)((g_shared.hostVol01dB.load(std::memory_order_acquire) * 256) / 10);
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &v, 2);
      } else if (p_request->bRequest == AUDIO20_CS_REQ_RANGE) {
        struct __attribute__((packed)) {
          uint16_t wNumSubRanges;
          int16_t  wMIN;
          int16_t  wMAX;
          int16_t  wRES;
        } volRange = { 1, -24576, 0, 256 }; // -96 dB .. 0 dB, step 1 dB
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &volRange, sizeof(volRange));
      }
    }
  }
  return false;
}

} // extern "C"
