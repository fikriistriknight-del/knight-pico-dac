#pragma once
// ============================================================================
// KNIGHT-PCM 5102A AUDIO PICO - USB Audio Class 2.0 (UAC2) + HID Consumer
//
// Perubahan dari versi UAC1:
//  1. Memakai UAC2 (driver audio TinyUSB 0.17-0.19 HANYA menerima UAC2).
//  2. allocInterface()/allocEndpoint() sekarang dipanggil di cabang buf != nullptr
//     (pola yang sama dengan Adafruit_USBD_HID/MIDI). Sebelumnya cabang itu
//     tidak pernah jalan, sehingga nomor interface bentrok & AS interface hilang.
//  3. Callback penerima audio memakai nama yang benar
//     (tud_audio_rx_done_post_read_cb; tud_audio_rx_done_isr untuk TinyUSB baru).
//  4. Sample rate lewat Clock Source (entity 0x04), bukan lewat endpoint.
//  5. Ring buffer: clear() dari sisi USB tidak lagi menulis readIdx (aman 2 core).
// ============================================================================
#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <atomic>
#include <math.h>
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
  std::atomic<bool>     flushReq{false};

  // Dipanggil dari sisi USB (core 0). Hanya meminta flush; yang menggeser
  // readIdx tetap consumer (core 1) di dalam pop().
  inline void __not_in_flash_func(clear)() {
    flushReq.store(true, std::memory_order_release);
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
    if (flushReq.load(std::memory_order_acquire)) {
      flushReq.store(false, std::memory_order_relaxed);
      readIdx.store(writeIdx.load(std::memory_order_acquire), std::memory_order_release);
      return false;
    }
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

// ============================================================================
// DESKRIPTOR UAC2 (stereo, 24-bit dalam subslot 3 byte, 44.1k / 48k / 96k)
// ============================================================================
#define UAC2_ENTITY_INPUT_TERMINAL   0x01
#define UAC2_ENTITY_FEATURE_UNIT     0x02
#define UAC2_ENTITY_OUTPUT_TERMINAL  0x03
#define UAC2_ENTITY_CLOCK            0x04

// 96 kHz * 2 ch * 3 byte = 576 byte per 1 ms, ditambah 1 frame cadangan.
#define UAC2_EP_OUT_MAX_PKT          CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX

// Kompatibilitas nama: TinyUSB 0.20+ mengganti nama macro/konstanta/tipe UAC2
// (TUD_AUDIO_DESC_* -> TUD_AUDIO20_DESC_*, AUDIO_* -> AUDIO20_*, audio_* -> audio20_*).
// Versi 0.17-0.19 memakai nama lama, jadi blok ini tidak aktif di sana.
#if defined(TUD_AUDIO20_DESC_IAD_LEN) && !defined(TUD_AUDIO_DESC_IAD_LEN)
  #define TUD_AUDIO_DESC_IAD_LEN TUD_AUDIO20_DESC_IAD_LEN
  #define TUD_AUDIO_DESC_IAD TUD_AUDIO20_DESC_IAD
  #define TUD_AUDIO_DESC_STD_AC_LEN TUD_AUDIO20_DESC_STD_AC_LEN
  #define TUD_AUDIO_DESC_STD_AC TUD_AUDIO20_DESC_STD_AC
  #define TUD_AUDIO_DESC_CS_AC_LEN TUD_AUDIO20_DESC_CS_AC_LEN
  #define TUD_AUDIO_DESC_CS_AC TUD_AUDIO20_DESC_CS_AC
  #define TUD_AUDIO_DESC_CLK_SRC_LEN TUD_AUDIO20_DESC_CLK_SRC_LEN
  #define TUD_AUDIO_DESC_CLK_SRC TUD_AUDIO20_DESC_CLK_SRC
  #define TUD_AUDIO_DESC_INPUT_TERM_LEN TUD_AUDIO20_DESC_INPUT_TERM_LEN
  #define TUD_AUDIO_DESC_INPUT_TERM TUD_AUDIO20_DESC_INPUT_TERM
  #define TUD_AUDIO_DESC_OUTPUT_TERM_LEN TUD_AUDIO20_DESC_OUTPUT_TERM_LEN
  #define TUD_AUDIO_DESC_OUTPUT_TERM TUD_AUDIO20_DESC_OUTPUT_TERM
  #define TUD_AUDIO_DESC_CS_AS_INT_LEN TUD_AUDIO20_DESC_CS_AS_INT_LEN
  #define TUD_AUDIO_DESC_CS_AS_INT TUD_AUDIO20_DESC_CS_AS_INT
  #define TUD_AUDIO_DESC_TYPE_I_FORMAT_LEN TUD_AUDIO20_DESC_TYPE_I_FORMAT_LEN
  #define TUD_AUDIO_DESC_TYPE_I_FORMAT TUD_AUDIO20_DESC_TYPE_I_FORMAT
  #define TUD_AUDIO_DESC_STD_AS_ISO_EP_LEN TUD_AUDIO20_DESC_STD_AS_ISO_EP_LEN
  #define TUD_AUDIO_DESC_STD_AS_ISO_EP TUD_AUDIO20_DESC_STD_AS_ISO_EP
  #define TUD_AUDIO_DESC_CS_AS_ISO_EP_LEN TUD_AUDIO20_DESC_CS_AS_ISO_EP_LEN
  #define TUD_AUDIO_DESC_CS_AS_ISO_EP TUD_AUDIO20_DESC_CS_AS_ISO_EP
  #define TUD_AUDIO_DESC_STD_AS_INT_LEN TUD_AUDIO20_DESC_STD_AS_LEN
  #define TUD_AUDIO_DESC_STD_AS_INT TUD_AUDIO20_DESC_STD_AS_INT
  #define TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL_LEN TUD_AUDIO20_DESC_FEATURE_UNIT_LEN(2)
  #define TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL(_unitid, _srcid, _c0, _c1, _c2, _stridx) \
          TUD_AUDIO20_DESC_FEATURE_UNIT(_unitid, _srcid, _stridx, _c0, _c1, _c2)
  #define AUDIO_CHANNEL_CONFIG_NON_PREDEFINED AUDIO20_CHANNEL_CONFIG_NON_PREDEFINED
  #define AUDIO_CLOCK_SOURCE_ATT_INT_PRO_CLK AUDIO20_CLOCK_SOURCE_ATT_INT_PRO_CLK
  #define AUDIO_CLOCK_SOURCE_CTRL_CLK_FRQ_POS AUDIO20_CLOCK_SOURCE_CTRL_CLK_FRQ_POS
  #define AUDIO_CS_AS_INTERFACE_CTRL_LATENCY_POS AUDIO20_CS_AS_INTERFACE_CTRL_LATENCY_POS
  #define AUDIO_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK AUDIO20_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK
  #define AUDIO_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC AUDIO20_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC
  #define AUDIO_CS_CTRL_CLK_VALID AUDIO20_CS_CTRL_CLK_VALID
  #define AUDIO_CS_CTRL_SAM_FREQ AUDIO20_CS_CTRL_SAM_FREQ
  #define AUDIO_CS_REQ_CUR AUDIO20_CS_REQ_CUR
  #define AUDIO_CS_REQ_RANGE AUDIO20_CS_REQ_RANGE
  #define AUDIO_CTRL_NONE AUDIO20_CTRL_NONE
  #define AUDIO_CTRL_R AUDIO20_CTRL_R
  #define AUDIO_CTRL_RW AUDIO20_CTRL_RW
  #define AUDIO_DATA_FORMAT_TYPE_I_PCM AUDIO20_DATA_FORMAT_TYPE_I_PCM
  #define AUDIO_FEATURE_UNIT_CTRL_MUTE_POS AUDIO20_FEATURE_UNIT_CTRL_MUTE_POS
  #define AUDIO_FEATURE_UNIT_CTRL_VOLUME_POS AUDIO20_FEATURE_UNIT_CTRL_VOLUME_POS
  #define AUDIO_FORMAT_TYPE_I AUDIO20_FORMAT_TYPE_I
  #define AUDIO_FUNC_DESKTOP_SPEAKER AUDIO20_FUNC_DESKTOP_SPEAKER
  #define AUDIO_FU_CTRL_MUTE AUDIO20_FU_CTRL_MUTE
  #define AUDIO_FU_CTRL_VOLUME AUDIO20_FU_CTRL_VOLUME
  #define AUDIO_IN_TERM_CTRL_CONNECTOR_POS AUDIO20_IN_TERM_CTRL_CONNECTOR_POS
  #define audio_control_cur_1_t audio20_control_cur_1_t
  #define audio_control_cur_2_t audio20_control_cur_2_t
  #define audio_control_cur_4_t audio20_control_cur_4_t
  #define audio_control_range_2_n_t audio20_control_range_2_n_t
  #define audio_control_range_4_n_t audio20_control_range_4_n_t
  #define audio_control_request_t audio20_control_request_t
#endif

#define UAC2_FUNC_DESC_LEN ( TUD_AUDIO_DESC_IAD_LEN \
  + TUD_AUDIO_DESC_STD_AC_LEN \
  + TUD_AUDIO_DESC_CS_AC_LEN \
  + TUD_AUDIO_DESC_CLK_SRC_LEN \
  + TUD_AUDIO_DESC_INPUT_TERM_LEN \
  + TUD_AUDIO_DESC_OUTPUT_TERM_LEN \
  + TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL_LEN \
  + TUD_AUDIO_DESC_STD_AS_INT_LEN \
  + TUD_AUDIO_DESC_STD_AS_INT_LEN \
  + TUD_AUDIO_DESC_CS_AS_INT_LEN \
  + TUD_AUDIO_DESC_TYPE_I_FORMAT_LEN \
  + TUD_AUDIO_DESC_STD_AS_ISO_EP_LEN \
  + TUD_AUDIO_DESC_CS_AS_ISO_EP_LEN )

// Panjang ini juga harus dipasang di platformio.ini (CFG_TUD_AUDIO_FUNC_1_DESC_LEN).
static_assert(UAC2_FUNC_DESC_LEN == CFG_TUD_AUDIO_FUNC_1_DESC_LEN,
  "CFG_TUD_AUDIO_FUNC_1_DESC_LEN di platformio.ini harus sama dengan UAC2_FUNC_DESC_LEN (136)");

static inline int32_t __not_in_flash_func(unpackS24LE)(const uint8_t* p) {
  int32_t val = (int32_t)(((uint32_t)p[0] << 8) |
                          ((uint32_t)p[1] << 16) |
                          ((uint32_t)p[2] << 24));
  return val >> 8;   // sign-extend 24 -> 32 bit
}

class Adafruit_USBD_UAC2 : public Adafruit_USBD_Interface {
public:
  virtual uint16_t getInterfaceDescriptor(uint8_t itfnum_deprecated, uint8_t* buf, uint16_t bufsize) override {
    (void)itfnum_deprecated;

    // buf == nullptr : hanya minta panjang deskriptor
    if (buf == nullptr) return UAC2_FUNC_DESC_LEN;
    if (bufsize < UAC2_FUNC_DESC_LEN) return 0;

    // Alokasi HARUS di cabang ini (buf != nullptr), sama seperti HID/MIDI Adafruit.
    uint8_t itfnum   = TinyUSBDevice.allocInterface(2);              // AC + AS
    uint8_t epout    = TinyUSBDevice.allocEndpoint(TUSB_DIR_OUT);
    uint8_t strIdx   = TinyUSBDevice.addStringDescriptor("KNIGHT UAC2 24B/96K");

    const uint8_t desc[UAC2_FUNC_DESC_LEN] = {
      // IAD: AC + AS
      TUD_AUDIO_DESC_IAD(/*_firstitf*/ itfnum, /*_nitfs*/ 0x02, /*_stridx*/ 0x00),
      // Standard AC interface
      TUD_AUDIO_DESC_STD_AC(/*_itfnum*/ itfnum, /*_nEPs*/ 0x00, /*_stridx*/ strIdx),
      // Class-specific AC header
      TUD_AUDIO_DESC_CS_AC(/*_bcdADC*/ 0x0200, /*_category*/ AUDIO_FUNC_DESKTOP_SPEAKER,
        /*_totallen*/ TUD_AUDIO_DESC_CLK_SRC_LEN + TUD_AUDIO_DESC_INPUT_TERM_LEN +
                      TUD_AUDIO_DESC_OUTPUT_TERM_LEN + TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL_LEN,
        /*_ctrl*/ AUDIO_CS_AS_INTERFACE_CTRL_LATENCY_POS),
      // Clock source (internal, programmable frekuensi)
      TUD_AUDIO_DESC_CLK_SRC(/*_clkid*/ UAC2_ENTITY_CLOCK, /*_attr*/ AUDIO_CLOCK_SOURCE_ATT_INT_PRO_CLK,
        /*_ctrl*/ (AUDIO_CTRL_RW << AUDIO_CLOCK_SOURCE_CTRL_CLK_FRQ_POS),
        /*_assocTerm*/ UAC2_ENTITY_INPUT_TERMINAL, /*_stridx*/ 0x00),
      // Input terminal: USB streaming, 2 channel
      TUD_AUDIO_DESC_INPUT_TERM(/*_termid*/ UAC2_ENTITY_INPUT_TERMINAL, /*_termtype*/ AUDIO_TERM_TYPE_USB_STREAMING,
        /*_assocTerm*/ 0x00, /*_clkid*/ UAC2_ENTITY_CLOCK, /*_nchannelslogical*/ 0x02,
        /*_channelcfg*/ AUDIO_CHANNEL_CONFIG_NON_PREDEFINED, /*_idxchannelnames*/ 0x00,
        /*_ctrl*/ 0 * (AUDIO_CTRL_R << AUDIO_IN_TERM_CTRL_CONNECTOR_POS), /*_stridx*/ 0x00),
      // Output terminal: headphones
      TUD_AUDIO_DESC_OUTPUT_TERM(/*_termid*/ UAC2_ENTITY_OUTPUT_TERMINAL, /*_termtype*/ AUDIO_TERM_TYPE_OUT_HEADPHONES,
        /*_assocTerm*/ UAC2_ENTITY_INPUT_TERMINAL, /*_srcid*/ UAC2_ENTITY_FEATURE_UNIT,
        /*_clkid*/ UAC2_ENTITY_CLOCK, /*_ctrl*/ 0x0000, /*_stridx*/ 0x00),
      // Feature unit: mute + volume (master, ch1, ch2)
      TUD_AUDIO_DESC_FEATURE_UNIT_TWO_CHANNEL(/*_unitid*/ UAC2_ENTITY_FEATURE_UNIT, /*_srcid*/ UAC2_ENTITY_INPUT_TERMINAL,
        /*_ctrlch0master*/ AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_MUTE_POS | AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_VOLUME_POS,
        /*_ctrlch1*/       AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_MUTE_POS | AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_VOLUME_POS,
        /*_ctrlch2*/       AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_MUTE_POS | AUDIO_CTRL_RW << AUDIO_FEATURE_UNIT_CTRL_VOLUME_POS,
        /*_stridx*/ 0x00),
      // AS interface alt 0 (zero bandwidth)
      TUD_AUDIO_DESC_STD_AS_INT(/*_itfnum*/ (uint8_t)(itfnum + 1), /*_altset*/ 0x00, /*_nEPs*/ 0x00, /*_stridx*/ 0x00),
      // AS interface alt 1 (aktif, 1 endpoint OUT)
      TUD_AUDIO_DESC_STD_AS_INT(/*_itfnum*/ (uint8_t)(itfnum + 1), /*_altset*/ 0x01, /*_nEPs*/ 0x01, /*_stridx*/ 0x00),
      // Class-specific AS general
      TUD_AUDIO_DESC_CS_AS_INT(/*_termid*/ UAC2_ENTITY_INPUT_TERMINAL, /*_ctrl*/ AUDIO_CTRL_NONE,
        /*_formattype*/ AUDIO_FORMAT_TYPE_I, /*_formats*/ AUDIO_DATA_FORMAT_TYPE_I_PCM,
        /*_nchannelsphysical*/ 0x02, /*_channelcfg*/ AUDIO_CHANNEL_CONFIG_NON_PREDEFINED, /*_stridx*/ 0x00),
      // Format type I: 3 byte per sample, 24 bit
      TUD_AUDIO_DESC_TYPE_I_FORMAT(/*_subslotsize*/ 3, /*_bitresolution*/ 24),
      // Endpoint isochronous OUT (adaptive)
      TUD_AUDIO_DESC_STD_AS_ISO_EP(/*_ep*/ epout,
        /*_attr*/ (uint8_t)((uint8_t)TUSB_XFER_ISOCHRONOUS | (uint8_t)TUSB_ISO_EP_ATT_ADAPTIVE | (uint8_t)TUSB_ISO_EP_ATT_DATA),
        /*_maxEPsize*/ UAC2_EP_OUT_MAX_PKT, /*_interval*/ 0x01),
      // Class-specific isochronous endpoint
      TUD_AUDIO_DESC_CS_AS_ISO_EP(/*_attr*/ AUDIO_CS_AS_ISO_DATA_EP_ATT_NON_MAX_PACKETS_OK, /*_ctrl*/ AUDIO_CTRL_NONE,
        /*_lockdelayunit*/ AUDIO_CS_AS_ISO_DATA_EP_LOCK_DELAY_UNIT_MILLISEC, /*_lockdelay*/ 0x0001)
    };

    memcpy(buf, desc, UAC2_FUNC_DESC_LEN);
    return UAC2_FUNC_DESC_LEN;
  }
};

// Nama lama dipertahankan supaya KnightDAC.ino tidak perlu diubah.
using Adafruit_USBD_UAC1 = Adafruit_USBD_UAC2;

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

  // Urutan penting: audio dulu (interface 0-1), HID setelahnya (interface 2).
  TinyUSBDevice.addInterface(g_usbAudio);
  g_usbHid.begin();

  if (!TinyUSBDevice.isInitialized()) {
    TinyUSBDevice.begin(0);
  }

  // Paksa re-enumerasi bersih agar Android membaca deskriptor terbaru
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

// ============================================================================
// SISI USB (core 0): sample rate, mute/volume host, penerimaan audio
// ============================================================================
static const uint32_t UAC2_RATES[3] = { 44100, 48000, 96000 };
#define UAC2_N_RATES 3

// Volume UAC2 dalam satuan 1/256 dB. Rentang: -60 dB .. 0 dB, langkah 1 dB.
#define UAC2_VOL_MIN   (-60 * 256)
#define UAC2_VOL_MAX   (0)
#define UAC2_VOL_RES   (256)

static int16_t  s_vol[3]  = { 0, 0, 0 };     // indeks 0 = master, 1 = L, 2 = R
static int8_t   s_mute[3] = { 0, 0, 0 };
static uint32_t s_gainQ16 = 65536;           // 65536 = 0 dB (bit-perfect)

static inline void uac2UpdateGain() {
  int16_t v = s_vol[0];
  if (v >= UAC2_VOL_MAX) {
    s_gainQ16 = 65536;
  } else if (v <= UAC2_VOL_MIN) {
    s_gainQ16 = 0;
  } else {
    float db  = (float)v / 256.0f;
    float lin = powf(10.0f, db / 20.0f);
    s_gainQ16 = (uint32_t)(lin * 65536.0f);
  }
  g_shared.hostVol01dB.store(((int32_t)v * 10) / 256, std::memory_order_release);
}

static uint8_t s_rxScratch[CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX];

// Kuras FIFO TinyUSB -> ring buffer (core 0, dipanggil dari callback USB).
static inline void __not_in_flash_func(uac2DrainRx)() {
  uint16_t avail;
  uint8_t guard = 8;
  while (guard-- && (avail = tud_audio_available()) >= 6) {
    uint16_t want = avail;
    if (want > sizeof(s_rxScratch)) want = sizeof(s_rxScratch);
    want = (uint16_t)((want / 6) * 6);               // 6 byte = 1 frame stereo 24-bit
    uint16_t rd = tud_audio_read(s_rxScratch, want);
    uint16_t frames = rd / 6;
    const uint32_t gain = s_gainQ16;
    for (uint16_t i = 0; i < frames; i++) {
      const uint8_t* p = &s_rxScratch[i * 6];
      int32_t l = unpackS24LE(p);
      int32_t r = unpackS24LE(p + 3);
      if (gain != 65536) {
        l = (int32_t)(((int64_t)l * gain) >> 16);
        r = (int32_t)(((int64_t)r * gain) >> 16);
      }
      g_audioRing.push(l, r);
    }
  }
}

extern "C" {

// TinyUSB 0.17 - 0.19
bool __not_in_flash_func(tud_audio_rx_done_post_read_cb)(uint8_t rhport, uint16_t n_bytes_received,
                                                         uint8_t func_id, uint8_t ep_out, uint8_t cur_alt_setting) {
  (void)rhport; (void)n_bytes_received; (void)func_id; (void)ep_out;
  if (cur_alt_setting == 0) return true;
  uac2DrainRx();
  return true;
}

// TinyUSB 0.20+ (nama callback berbeda; di versi lama fungsi ini tidak dipakai)
bool __not_in_flash_func(tud_audio_rx_done_isr)(uint8_t rhport, uint16_t n_bytes_received,
                                                uint8_t func_id, uint8_t ep_out, uint8_t cur_alt_setting) {
  (void)rhport; (void)n_bytes_received; (void)func_id; (void)ep_out;
  if (cur_alt_setting == 0) return true;
  uac2DrainRx();
  return true;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  (void)rhport;
  uint8_t alt = tu_u16_low(tu_le16toh(p_request->wValue));
  if (alt != 0) {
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

// ---------------- Clock source (sample rate) ----------------
static bool uac2ClockGet(uint8_t rhport, audio_control_request_t const* req) {
  if (req->bControlSelector == AUDIO_CS_CTRL_SAM_FREQ) {
    if (req->bRequest == AUDIO_CS_REQ_CUR) {
      audio_control_cur_4_t cur = { (int32_t)tu_htole32(g_shared.sampleRateHz.load(std::memory_order_acquire)) };
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &cur, sizeof(cur));
    } else if (req->bRequest == AUDIO_CS_REQ_RANGE) {
      audio_control_range_4_n_t(UAC2_N_RATES) range;
      range.wNumSubRanges = tu_htole16(UAC2_N_RATES);
      for (uint8_t i = 0; i < UAC2_N_RATES; i++) {
        range.subrange[i].bMin = (int32_t)tu_htole32(UAC2_RATES[i]);
        range.subrange[i].bMax = (int32_t)tu_htole32(UAC2_RATES[i]);
        range.subrange[i].bRes = 0;
      }
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &range, sizeof(range));
    }
  } else if (req->bControlSelector == AUDIO_CS_CTRL_CLK_VALID && req->bRequest == AUDIO_CS_REQ_CUR) {
    audio_control_cur_1_t valid = { 1 };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &valid, sizeof(valid));
  }
  return false;
}

static bool uac2ClockSet(audio_control_request_t const* req, uint8_t const* buf) {
  if (req->bRequest != AUDIO_CS_REQ_CUR) return false;
  if (req->bControlSelector != AUDIO_CS_CTRL_SAM_FREQ) return false;
  if (req->wLength != sizeof(audio_control_cur_4_t)) return false;

  uint32_t sr = (uint32_t)tu_le32toh((uint32_t)((audio_control_cur_4_t const*)buf)->bCur);
  for (uint8_t i = 0; i < UAC2_N_RATES; i++) {
    if (sr == UAC2_RATES[i]) {
      g_shared.sampleRateHz.store(sr, std::memory_order_release);
      g_audioRing.clear();
      return true;
    }
  }
  return false;
}

// ---------------- Feature unit (mute / volume) ----------------
static bool uac2FuGet(uint8_t rhport, audio_control_request_t const* req) {
  uint8_t ch = req->bChannelNumber;
  if (ch > 2) return false;

  if (req->bControlSelector == AUDIO_FU_CTRL_MUTE && req->bRequest == AUDIO_CS_REQ_CUR) {
    audio_control_cur_1_t m = { s_mute[ch] };
    return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &m, sizeof(m));
  }
  if (req->bControlSelector == AUDIO_FU_CTRL_VOLUME) {
    if (req->bRequest == AUDIO_CS_REQ_RANGE) {
      audio_control_range_2_n_t(1) range = {
        tu_htole16(1),
        { { (int16_t)tu_htole16(UAC2_VOL_MIN), (int16_t)tu_htole16(UAC2_VOL_MAX), (uint16_t)tu_htole16(UAC2_VOL_RES) } }
      };
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &range, sizeof(range));
    } else if (req->bRequest == AUDIO_CS_REQ_CUR) {
      audio_control_cur_2_t v = { (int16_t)tu_htole16(s_vol[ch]) };
      return tud_audio_buffer_and_schedule_control_xfer(rhport, (tusb_control_request_t const*)req, &v, sizeof(v));
    }
  }
  return false;
}

static bool uac2FuSet(audio_control_request_t const* req, uint8_t const* buf) {
  if (req->bRequest != AUDIO_CS_REQ_CUR) return false;
  uint8_t ch = req->bChannelNumber;
  if (ch > 2) return false;

  if (req->bControlSelector == AUDIO_FU_CTRL_MUTE) {
    if (req->wLength != sizeof(audio_control_cur_1_t)) return false;
    s_mute[ch] = ((audio_control_cur_1_t const*)buf)->bCur;
    if (ch == 0) {
      g_shared.hostMuted.store(s_mute[0] != 0, std::memory_order_release);
    }
    return true;
  }
  if (req->bControlSelector == AUDIO_FU_CTRL_VOLUME) {
    if (req->wLength != sizeof(audio_control_cur_2_t)) return false;
    int16_t v = (int16_t)tu_le16toh((uint16_t)((audio_control_cur_2_t const*)buf)->bCur);
    s_vol[ch] = v;
    if (ch == 0) uac2UpdateGain();   // hanya master yang mengatur gain
    return true;
  }
  return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request) {
  audio_control_request_t const* req = (audio_control_request_t const*)p_request;
  if (req->bEntityID == UAC2_ENTITY_CLOCK)        return uac2ClockGet(rhport, req);
  if (req->bEntityID == UAC2_ENTITY_FEATURE_UNIT) return uac2FuGet(rhport, req);
  return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const* p_request, uint8_t* buf) {
  (void)rhport;
  audio_control_request_t const* req = (audio_control_request_t const*)p_request;
  if (req->bEntityID == UAC2_ENTITY_CLOCK)        return uac2ClockSet(req, buf);
  if (req->bEntityID == UAC2_ENTITY_FEATURE_UNIT) return uac2FuSet(req, buf);
  return false;
}

} // extern "C"
