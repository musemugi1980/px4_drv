// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTL-SDR ドングル (RTL2832U + FC0012/FC0013) の USB 制御層 (rtlsdr_usb.h)
 *
 * ホスト専用の層。RTL2832U へベンダー制御転送でレジスタを書き、I2C
 * リピーター経由でチューナーの PLL と利得を設定し、バルク IN エンド
 * ポイント 0x81 から 8 ビット I/Q を読む。Linux のカーネルモジュールへ
 * は組み込まない (driver/Kbuild へ追加しないこと。rtlsdr_usb.c の先頭
 * に同じ趣旨の #error を置いてある)。理由は、ISDB-T のワンセグ受信機
 * がホスト側の構成であり、カーネル側の対応を持たないためである。
 *
 * 制御の手順は osmocom の librtlsdr を資料とし、設定値の読み取りは
 * 試験に使う列だけを定数としてコードへ写す (librtlsdr のコードの移植
 * はしない。ライセンス表示は GPL-2.0-or-later と確認済みである)。
 * チューナーは FC0012 と FC0013 の両方に対応し、I2C の CHIP_ID
 * レジスタ (0x00) の読み取りで区別する (FC0012 は 0xa1、FC0013 は
 * 0xa3)。2 台のドングルは USB シリアルが同じため、シリアルによる区別
 * はできない。
 *
 * USB の I/O はコールバックで受ける。t230c_usb.c と同じ形で、ホスト層
 * (Windows の WinUSB、macOS の libusb) が転送を実装し、単体試験では
 * 模擬 I/O を差し替える。制御転送のコールバックは、要求した長さだけ
 * 転送できたときに 0 を返し、短い転送は -EIO とすること。
 *
 * 選局の順序 (設計メモの選局手順の 1):
 *   rtlsdr_usb_open() (ベースバンド初期化、チューナー検出と初期化)
 *   -> rtlsdr_usb_set_sample_rate() (2.4 MS/s)
 *   -> rtlsdr_usb_tune() (中心周波数と利得)
 *   -> rtlsdr_usb_reset_buffer() (読み出し直前、USB の FIFO を流し直す)
 *   -> rtlsdr_usb_read_iq() の繰り返し (ホスト層がリングバッファへ)
 * チューナーの PLL と利得の設定は、途中で失敗したら IQ の受信へ進まず
 * 失敗を返す。I2C リピーターは、設定の呼び出しの内側で開閉する。
 */
#ifndef __RTLSDR_USB_H__
#define __RTLSDR_USB_H__

#include <errno.h>
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

typedef uint8_t rtlsdr_u8;
typedef uint16_t rtlsdr_u16;
typedef uint32_t rtlsdr_u32;
typedef uint64_t rtlsdr_u64;
typedef int32_t rtlsdr_s32;

/* 対象の USB ID (Realtek RTL2832U)。シリアルは区別に使えない。 */
#define RTLSDR_USB_VID 0x0bda
#define RTLSDR_USB_PID 0x2832

/* IQ のバルク IN エンドポイント。8 ビット符号なし I/Q 交互。 */
#define RTLSDR_USB_IQ_ENDPOINT 0x81

/* librtlsdr の制御転送の既定の待ち時間 (300 ms)。 */
#define RTLSDR_USB_CTRL_TIMEOUT_MS 300

/* RTL2832U の水晶 (28.8 MHz)。チューナーも同じ水晶を使う。 */
#define RTLSDR_USB_XTAL_HZ 28800000

/* 設計で決めたサンプルレート (2.4 MS/s、4.8 MB/s)。 */
#define RTLSDR_USB_DEFAULT_SAMPLE_RATE_HZ 2400000

enum rtlsdr_tuner {
	RTLSDR_TUNER_UNKNOWN = 0,
	RTLSDR_TUNER_FC0012,
	RTLSDR_TUNER_FC0013,
};

struct rtlsdr_usb_ops {
	/*
	 * ベンダー制御転送。bm_request_type は 0x40 (OUT) か 0xC0 (IN)、
	 * b_request は RTL2832U では常に 0。成功したら 0、失敗したら負の
	 * errno を返す。短い転送は成功扱いにせず -EIO とすること。
	 */
	int (*ctrl_transfer)(void *context, rtlsdr_u8 bm_request_type,
			     rtlsdr_u8 b_request, rtlsdr_u16 w_value,
			     rtlsdr_u16 w_index, rtlsdr_u8 *data,
			     rtlsdr_u16 length, rtlsdr_u32 timeout_ms);
	int (*bulk_transfer)(void *context, rtlsdr_u8 endpoint,
			     rtlsdr_u8 *data, size_t size, size_t *actual,
			     rtlsdr_u32 timeout_ms);
	rtlsdr_u64 (*now_ms)(void *context);
};

struct rtlsdr_usb {
	const struct rtlsdr_usb_ops *ops;
	void *context;
	rtlsdr_u32 ctrl_timeout_ms;
	rtlsdr_u64 deadline_ms;
	enum rtlsdr_tuner tuner;
	rtlsdr_u32 xtal_hz;
	rtlsdr_u32 tuner_xtal_hz;
	rtlsdr_u32 freq_hz;
	rtlsdr_u32 sample_rate_hz;
	int gain_tenth_db;
	/* IQ の転送の計数。欠落は受信機の状態として数える。 */
	rtlsdr_u64 iq_bytes;
	rtlsdr_u32 iq_reads;
	rtlsdr_u32 iq_errors;
	rtlsdr_u32 iq_timeouts;
	rtlsdr_u32 iq_short_reads;
};

#ifdef __cplusplus
extern "C" {
#endif

int rtlsdr_usb_init(struct rtlsdr_usb *usb, const struct rtlsdr_usb_ops *ops,
		    void *context, rtlsdr_u32 timeout_ms);
void rtlsdr_usb_set_deadline(struct rtlsdr_usb *usb, rtlsdr_u64 deadline_ms);
int rtlsdr_usb_write_reg(struct rtlsdr_usb *usb, rtlsdr_u8 block,
			 rtlsdr_u16 addr, rtlsdr_u16 val, rtlsdr_u8 len);
int rtlsdr_usb_read_reg(struct rtlsdr_usb *usb, rtlsdr_u8 block,
			rtlsdr_u16 addr, rtlsdr_u8 len, rtlsdr_u16 *val);
int rtlsdr_usb_demod_write_reg(struct rtlsdr_usb *usb, rtlsdr_u8 page,
			       rtlsdr_u16 addr, rtlsdr_u16 val, rtlsdr_u8 len);
int rtlsdr_usb_demod_read_reg(struct rtlsdr_usb *usb, rtlsdr_u8 page,
			      rtlsdr_u16 addr, rtlsdr_u8 len, rtlsdr_u16 *val);
int rtlsdr_usb_i2c_write_reg(struct rtlsdr_usb *usb, rtlsdr_u8 i2c_addr,
			     rtlsdr_u8 reg, rtlsdr_u8 val);
int rtlsdr_usb_i2c_read_reg(struct rtlsdr_usb *usb, rtlsdr_u8 i2c_addr,
			    rtlsdr_u8 reg, rtlsdr_u8 *val);
int rtlsdr_usb_set_i2c_repeater(struct rtlsdr_usb *usb, bool on);
int rtlsdr_usb_probe_tuner(struct rtlsdr_usb *usb, enum rtlsdr_tuner *tuner);
int rtlsdr_usb_open(struct rtlsdr_usb *usb);
int rtlsdr_usb_set_sample_rate(struct rtlsdr_usb *usb, rtlsdr_u32 samp_rate_hz,
			       rtlsdr_u32 *actual_hz);
int rtlsdr_usb_set_center_freq(struct rtlsdr_usb *usb, rtlsdr_u32 freq_hz);
int rtlsdr_usb_set_gain_mode(struct rtlsdr_usb *usb, bool manual);
int rtlsdr_usb_set_gain(struct rtlsdr_usb *usb, int gain_tenth_db);
int rtlsdr_usb_tune(struct rtlsdr_usb *usb, rtlsdr_u32 freq_hz,
		    int gain_tenth_db);
int rtlsdr_usb_reset_buffer(struct rtlsdr_usb *usb);
/* IQ 読み出しの統計 (読み出し回数、バイト数、エラー数) を 0 へ戻す。
 * 選局ごとに統計を取り直すために使う。 */
void rtlsdr_usb_reset_stats(struct rtlsdr_usb *usb);
int rtlsdr_usb_read_iq(struct rtlsdr_usb *usb, rtlsdr_u8 *data, size_t size,
		       size_t *actual, rtlsdr_u32 timeout_ms);
int rtlsdr_usb_get_tuner_gains(enum rtlsdr_tuner tuner, const int **gains);
int rtlsdr_usb_close(struct rtlsdr_usb *usb);

#ifdef __cplusplus
}
#endif

#endif
