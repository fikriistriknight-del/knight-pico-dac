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

// Total 115 byte: IAD(8) + AC(49) + AS(58)
#define UAC1_TOTAL_DESC_LEN (8 + 9 + 9 + 12 + 10 + 9 + 9 + 9 + 7 + 17 + 9 + 7)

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
      return UAC1_TOTAL_DESC_LEN;
    }

    if (bufsize < UAC1_TOTAL_DESC_LEN) return 0;

    uint8_t str_idx = TinyUSBDevice.addStringDescriptor("KNIGHT UAC1 24B/96K");
    const uint16_t maxPkt = CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX;

    const uint8_t desc[UAC1_TOTAL_DESC_LEN] = {
      // --- 0. Interface Association Descriptor (IAD) (8 bytes) ---
      8, TUSB_DESC_INTERFACE_ASSOCIATION, itf_ac, 2, TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_CONTROL, 0x00, 0x00,

      // --- 1. Standard AC Interface Descriptor (9 bytes) ---
      9, TUSB_DESC_INTERFACE, itf_ac, 0, 0, TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_CONTROL, AUDIO_INT_PROTOCOL_CODE_UNDEF, str_idx,

      // --- 2. Class-Specific AC Interface Header (9 bytes) ---
      9, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_HEADER,
      0x00, 0x01,
      U16_TO_U8S_LE(40),
      1,
      itf_as,

      // --- 3. Input Terminal Descriptor (ID=1, USB Streaming) (12 bytes) ---
      12, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_INPUT_TERMINAL,
      0x01,
      U16_TO_U8S_LE(AUDIO_TERM_TYPE_USB_STREAMING),
      0x00,
      2,
      U16_TO_U8S_LE(0x0003),
      0x00, 0x00,

      // --- 4. Feature Unit Descriptor (ID=2, Source=1, Mute+Vol) (10 bytes) ---
      10, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_FEATURE_UNIT,
      0x02,
      0x01,
      1,
      0x03,
      0x00,
      0x00,
      0x00,

      // --- 5. Output Terminal Descriptor (ID=3, Headphones, Source=2) (9 bytes) ---
      9, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AC_INTERFACE_OUTPUT_TERMINAL,
      0x03,
      U16_TO_U8S_LE(AUDIO_TERM_TYPE_OUT_HEADPHONES),
      0x00,
      0x02,
      0x00,

      // --- 6. Standard AS Interface Alt 0 (Zero Bandwidth) (9 bytes) ---
      9, TUSB_DESC_INTERFACE, itf_as, 0, 0, TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_STREAMING, AUDIO_INT_PROTOCOL_CODE_UNDEF, 0,

      // --- 7. Standard AS Interface Alt 1 (Active 24-bit Stereo) (9 bytes) ---
      9, TUSB_DESC_INTERFACE, itf_as, 1, 1, TUSB_CLASS_AUDIO, AUDIO_SUBCLASS_STREAMING, AUDIO_INT_PROTOCOL_CODE_UNDEF, 0,

      // --- 8. Class-Specific AS General Interface Descriptor (7 bytes) ---
      7, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AS_INTERFACE_AS_GENERAL,
      0x01,
      1,
      U16_TO_U8S_LE(0x0001),

      // --- 9. Format Type I Descriptor: 24-bit, 3 Rate (44.1k, 48k, 96k) (17 bytes) ---
      17, TUSB_DESC_CS_INTERFACE, AUDIO_CS_AS_INTERFACE_FORMAT_TYPE,
      0x01,
      2,
      3,
      24,
      3,
      0x44, 0xAC, 0x00,
      0x80, 0xBB, 0x00,
      0x00, 0x77, 0x01,

      // --- 10. Standard AS Isochronous Audio Data Endpoint (9 bytes) ---
      9, TUSB_DESC_ENDPOINT, ep_out,
      (uint8_t)(TUSB_XFER_ISOCHRONOUS | TUSB_ISO_EP_ATT_ADAPTIVE),
      U16_TO_U8S_LE(maxPkt),
      1,
      0, 0,

      // --- 11. Class-Specific AS Isochronous Audio Data Endpoint (7 bytes) ---
      7, TUSB_DESC_CS_ENDPOINT, AUDIO_CS_EP_SUBTYPE_GENERAL,
      0x01,
      0x00,
      0x00, 0x00
    };

    memcpy(buf, desc, UAC1_TOTAL_DESC_LEN);
    return UAC1_TOTAL_DESC_LEN;
  }
};

static uint8_t const desc_hid_consumer[] = {
  TUD_HID_REPORT_DESC_CONSUMER()
};

extern Adafruit_USBD_UAC1 g_usbAudio;
extern Adafruit_USBD_HID  g_usbHid;

inline void initUsbComposite() {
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

  // Paksa re-enumerasi bersih agar Android OTG membaca deskriptor Audio + HID terbaru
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
  uint16_t frames = rd / 6;
  for (uint16_t i = 0; i < frames; i++) {
    const uint8_t* p = &s_rxScratch[i * 6];
    int32_t l = unpackS24LE(p);
    int32_t r = unpackS24LE(p + 3);
    g_audioRing.push(l, r);
  }
  return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  (void)rhport;
  uint8_t alt = tu_u16_low(p_request->wValue);
  if (alt == 1) {
    g_audioRing.clear();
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

bool tud_audio_set_req_ep_cb(uint8_t rhport, tusb_control_request_t const* p_request, uint8_t* pBuff) {
  (void)rhport;
  uint8_t ctrlSel = tu_u16_high(p_request->wValue);
  if (ctrlSel == AUDIO_EP_CTRL_SAMPLING_FREQ && p_request->wLength >= 3) {
    uint32_t sr = (uint32_t)pBuff[0] | ((uint32_t)pBuff[1] << 8) | ((uint32_t)pBuff[2] << 16);
    if (sr == 44100 || sr == 48000 || sr == 96000) {
      g_shared.sampleRateHz.store(sr, std::memory_order_release);
      g_audioRing.clear();
      return true;
    }
  }
  return false;
}

bool tud_audio_get_req_ep_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  uint8_t ctrlSel = tu_u16_high(p_request->wValue);
  if (ctrlSel == AUDIO_EP_CTRL_SAMPLING_FREQ) {
    uint32_t sr = g_shared.sampleRateHz.load(std::memory_order_acquire);
    uint8_t resp[3] = {
      (uint8_t)(sr & 0xFF),
      (uint8_t)((sr >> 8) & 0xFF),
      (uint8_t)((sr >> 16) & 0xFF)
    };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, resp, 3);
  }
  return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request, uint8_t* pBuff) {
  (void)rhport;
  uint8_t ctrlSel = tu_u16_high(p_request->wValue);
  uint8_t entityID = tu_u16_high(p_request->wIndex);
  if (entityID != 2) return false;

  if (ctrlSel == AUDIO_FU_CTRL_MUTE && p_request->wLength >= 1) {
    g_shared.hostMuted.store(pBuff[0] != 0, std::memory_order_release);
    return true;
  }
  if (ctrlSel == AUDIO_FU_CTRL_VOLUME && p_request->wLength >= 2) {
    int16_t volRaw = (int16_t)(pBuff[0] | (pBuff[1] << 8));
    int32_t vol01dB = ((int32_t)volRaw * 10) / 256;
    g_shared.hostVol01dB.store(vol01dB, std::memory_order_release);
    return true;
  }
  return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  uint8_t ctrlSel  = tu_u16_high(p_request->wValue);
  uint8_t entityID = tu_u16_high(p_request->wIndex);
  if (entityID != 2) return false;

  if (ctrlSel == AUDIO_FU_CTRL_MUTE) {
    uint8_t m = g_shared.hostMuted.load(std::memory_order_acquire) ? 1 : 0;
    return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &m, 1);
  }
  if (ctrlSel == AUDIO_FU_CTRL_VOLUME) {
    if (p_request->bRequest == AUDIO_CS_REQ_CUR) {
      int16_t v = (int16_t)((g_shared.hostVol01dB.load(std::memory_order_acquire) * 256) / 10);
      return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &v, 2);
    } else if (p_request->bRequest == AUDIO_CS_REQ_MIN) {
      int16_t minV = -24576;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &minV, 2);
    } else if (p_request->bRequest == AUDIO_CS_REQ_MAX) {
      int16_t maxV = 0;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &maxV, 2);
    } else if (p_request->bRequest == AUDIO_CS_REQ_RES) {
      int16_t resV = 256;
      return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &resV, 2);
    }
  }
  return false;
}

} // extern "C"
