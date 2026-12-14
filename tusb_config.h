// tusb_config.h — Konfigurasi TinyUSB Composite (UAC2 24-Bit DAC + WebUSB)
#ifndef _TUSB_CONFIG_H_
#define _TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

// --------------------------------------------------------------------
// KONFIGURASI UMUM PORT & MCU (RP2040 FULL-SPEED USB 12 Mbps)
// --------------------------------------------------------------------
#ifndef CFG_TUSB_MCU
#define CFG_TUSB_MCU              OPT_MCU_RP2040
#endif

#ifndef CFG_TUSB_OS
#define CFG_TUSB_OS               OPT_OS_NONE
#endif

#define BOARD_TUD_RHPORT          0
#define BOARD_TUD_MAX_SPEED       OPT_MODE_FULL_SPEED
#define CFG_TUSB_RHPORT0_MODE     (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)

#define CFG_TUD_ENABLED           1
#define CFG_TUD_MAX_SPEED         BOARD_TUD_MAX_SPEED

#ifndef CFG_TUSB_MEM_SECTION
#define CFG_TUSB_MEM_SECTION
#endif

#ifndef CFG_TUSB_MEM_ALIGN
#define CFG_TUSB_MEM_ALIGN        __attribute__ ((aligned(4)))
#endif

// Ukuran paket Endpoint 0 (Control)
#define CFG_TUD_ENDPOINT0_SIZE    64

// --------------------------------------------------------------------
// KELAS DEVICE YANG DIAKTIFKAN (AUDIO UAC2 + VENDOR WEBUSB)
// --------------------------------------------------------------------
#define CFG_TUD_AUDIO             1
#define CFG_TUD_VENDOR            1
#define CFG_TUD_CDC               0
#define CFG_TUD_MSC               0
#define CFG_TUD_HID               0
#define CFG_TUD_MIDI              0

// --------------------------------------------------------------------
// KONFIGURASI USB AUDIO CLASS 2.0 (24-BIT IN 32-BIT SUBSLOT, STEREO)
// --------------------------------------------------------------------
// Panjang total deskriptor Audio Function 1 (IAD + AC + Clock + FU + AS + FB EP)
#define CFG_TUD_AUDIO_FUNC_1_DESC_LEN                 143
#define CFG_TUD_AUDIO_FUNC_1_N_AS_INT                 1
#define CFG_TUD_AUDIO_FUNC_1_CTRL_BUF_SZ              64

// Jalur Audio OUT (HP Android -> RP2040 DAC)
#define CFG_TUD_AUDIO_ENABLE_EP_OUT                   1
#define CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_RX    4     // 32-bit container (24-bit MSB)
#define CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_RX            2     // Stereo (L + R)
#define CFG_TUD_AUDIO_FUNC_1_MAX_SAMPLE_RATE          96000 // Mendukung 44.1k, 48k, 96k

// Ukuran paket maksimum Isochronous OUT ((96 + 1) sampel * 4 byte * 2 kanal = 776 byte)
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX            776
#define CFG_TUD_AUDIO_EP_SZ_OUT                       CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX

// Ring buffer perangkat lunak 4x ukuran paket maksimal agar bebas klik/underrun
#define CFG_TUD_AUDIO_FUNC_1_EP_OUT_SW_BUF_SZ         (4 * CFG_TUD_AUDIO_FUNC_1_EP_OUT_SZ_MAX)

// Endpoint Feedback Asinkron (menjaga sinkronisasi clock kristal RP2040 vs HP Android)
#define CFG_TUD_AUDIO_ENABLE_FEEDBACK_EP              1

// Nonaktifkan jalur mikrofon IN & encoder/decoder bawaan (kita pakai DSP 32-bit kustom)
#define CFG_TUD_AUDIO_ENABLE_EP_IN                    0
#define CFG_TUD_AUDIO_ENABLE_ENCODING                 0
#define CFG_TUD_AUDIO_ENABLE_DECODING                 0

// --------------------------------------------------------------------
// KONFIGURASI JALUR KONTROL WEBUSB (VENDOR BULK IN/OUT)
// --------------------------------------------------------------------
#define CFG_TUD_VENDOR_EPSIZE                         64
#define CFG_TUD_VENDOR_RX_BUFSIZE                     512
#define CFG_TUD_VENDOR_TX_BUFSIZE                     1024

#ifdef __cplusplus
}
#endif

#endif // _TUSB_CONFIG_H_
