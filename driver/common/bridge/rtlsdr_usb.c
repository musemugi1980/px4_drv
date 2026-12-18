// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTL-SDR ドングル (RTL2832U + FC0012/FC0013) の USB 制御層 (rtlsdr_usb.c)
 *
 * ホスト専用の層。カーネルモジュールへ組み込めない (driver/Kbuild へ
 * 追加しないこと。下の #error が誤った追加を止める)。理由は、この層が
 * ホスト側の DriverHost_PX4 からだけ使われ、カーネル側の対応を持たない
 * ためである。制御転送の実装は、ホスト層 (Windows の WinUSB、macOS の
 * libusb) が ops のコールバックとして渡す。
 *
 * 制御の手順と設定値は osmocom の librtlsdr を資料とし、試験に使う列
 * だけを定数として写す (librtlsdr のコードの移植はしない)。チューナー
 * の PLL 計算と利得表は、FC0012 と FC0013 で同じ形のため、除数表だけを
 * 機種別に持ち、計算は共通の関数で行う。チューナー固有の前後の手順
 * (FC0013 の VHF トラックとフィルタ選択、レジスタ 0x11 の操作) は、
 * 機種別の関数に置く。
 *
 * チューナーは RTL2832U の I2C リピーターの先にあり、I2C アドレスは
 * 両機種とも 0xc6 (8 ビット形式) である。区別は CHIP_ID レジスタ
 * (0x00) の読み取りで行う (FC0012 は 0xa1、FC0013 は 0xa3)。
 */

#ifdef __KERNEL__
#error "rtlsdr_usb はホスト専用の層のため、カーネルモジュールへ組み込めません (driver/Kbuild へ追加しないでください)。"
#endif

#include "rtlsdr_usb.h"

#include <errno.h>
#include <string.h>

/* ベンダー制御転送の bmRequestType。b_request は RTL2832U では常に 0。 */
#define RTLSDR_USB_CTRL_OUT 0x40
#define RTLSDR_USB_CTRL_IN 0xc0

/* レジスタのブロック番号 (librtlsdr の enum blocks と同じ)。 */
#define RTLSDR_USB_BLOCK_DEMOD 0
#define RTLSDR_USB_BLOCK_USB 1
#define RTLSDR_USB_BLOCK_SYS 2
#define RTLSDR_USB_BLOCK_I2C 6

/* USB ブロックのレジスタ。 */
#define RTLSDR_USB_SYSCTL 0x2000
#define RTLSDR_USB_EPA_CTL 0x2148
#define RTLSDR_USB_EPA_MAXPKT 0x2158

/* システムブロックのレジスタ。 */
#define RTLSDR_USB_DEMOD_CTL 0x3000
#define RTLSDR_USB_GPO 0x3001
#define RTLSDR_USB_GPOE 0x3003
#define RTLSDR_USB_GPD 0x3004
#define RTLSDR_USB_DEMOD_CTL_1 0x300b

/* FC0012/FC0013 の I2C アドレス (8 ビット形式) と CHIP_ID。 */
#define RTLSDR_USB_FC00XX_I2C_ADDR 0xc6
#define RTLSDR_USB_FC0012_CHIP_ID 0xa1
#define RTLSDR_USB_FC0013_CHIP_ID 0xa3

/* サンプルレートの範囲 (librtlsdr の rtlsdr_set_sample_rate と同じ)。 */
#define RTLSDR_USB_MIN_SAMPLE_RATE_HZ 225001
#define RTLSDR_USB_MAX_SAMPLE_RATE_HZ 3200000

/* チューナーの帯域幅は 6 MHz 固定 (日本の地デジのチャンネル幅)。 */
#define RTLSDR_USB_TUNER_BANDWIDTH_HZ 6000000

/*
 * 既定の FIR 係数 (librtlsdr の fir_default と同じ 16 個。最初の 8 個が
 * 8 ビット、残りの 8 個が 12 ビット)。復調器のページ 1 レジスタ
 * 0x1c..0x2f へ 20 バイトに詰めて書く。
 */
static const int rtlsdr_usb_fir_default[16] = {
	-54, -36, -41, -40, -32, -14, 14, 53,
	101, 156, 215, 273, 327, 372, 404, 421,
};

/* FC0013 の初期化列 (レジスタ 0x01..0x15)。 */
static const rtlsdr_u8 rtlsdr_usb_fc0013_init_regs[0x15] = {
	0x09, /* 0x01 */
	0x16, /* 0x02 */
	0x00, /* 0x03 */
	0x00, /* 0x04 */
	0x17, /* 0x05 */
	0x02, /* 0x06: LPF 帯域幅 */
	0x2a, /* 0x07: 0x0a に 0x20 (28.8 MHz 水晶) を立てたもの */
	0xff, /* 0x08: AGC クロック 256 分周、AGC 利得 1/256 */
	0x6e, /* 0x09: LoopThrough 無効 */
	0xb8, /* 0x0a: LO テストバッファ無効 */
	0x82, /* 0x0b */
	0xfe, /* 0x0c: 0xfc に 0x02 (dual master) を立てたもの */
	0x01, /* 0x0d: AGC 非強制、LNA 強制 */
	0x00, /* 0x0e */
	0x00, /* 0x0f */
	0x00, /* 0x10 */
	0x00, /* 0x11 */
	0x00, /* 0x12 */
	0x00, /* 0x13 */
	0x50, /* 0x14: UHF 高利得 */
	0x01, /* 0x15 */
};

/* FC0012 の初期化列 (レジスタ 0x01..0x15)。 */
static const rtlsdr_u8 rtlsdr_usb_fc0012_init_regs[0x15] = {
	0x05, /* 0x01 */
	0x10, /* 0x02 */
	0x00, /* 0x03 */
	0x00, /* 0x04 */
	0x0f, /* 0x05 */
	0x00, /* 0x06: 分周 2、VCO 低速 */
	0x20, /* 0x07: 0x00 に 0x20 (28.8 MHz 水晶) を立てたもの */
	0xff, /* 0x08: AGC クロック 256 分周、AGC 利得 1/256 */
	0x6e, /* 0x09: LoopThrough 無効 */
	0xb8, /* 0x0a: LO テストバッファ無効 */
	0x82, /* 0x0b: 出力クロックは水晶周波数と同じ */
	0xfe, /* 0x0c: 0xfc に 0x02 (dual master) を立てたもの */
	0x02, /* 0x0d: AGC 非強制、LNA 強制 (DVB-T) */
	0x00, /* 0x0e */
	0x00, /* 0x0f */
	0x00, /* 0x10 */
	0x00, /* 0x11 */
	0x1f, /* 0x12: 最大利得 */
	0x00, /* 0x13: 低利得 */
	0x00, /* 0x14 */
	0x04, /* 0x15: LNA COMPS 有効 */
};

/* FC0013 の LNA 利得表 (dB x10 とレジスタ 0x14 の値の組)。 */
static const int rtlsdr_usb_fc0013_lna_gains[] = {
	-99, 0x02,
	-73, 0x03,
	-65, 0x05,
	-63, 0x04,
	-63, 0x00,
	-60, 0x07,
	-58, 0x01,
	-54, 0x06,
	58, 0x0f,
	61, 0x0e,
	63, 0x0d,
	65, 0x0c,
	67, 0x0b,
	68, 0x0a,
	70, 0x09,
	71, 0x08,
	179, 0x17,
	181, 0x16,
	182, 0x15,
	184, 0x14,
	186, 0x13,
	188, 0x12,
	191, 0x11,
	197, 0x10,
};

/* 利得の列挙に使う表 (dB x10)。rtlsdr_get_tuner_gains と同じ値。 */
static const int rtlsdr_usb_fc0012_gains[] = { -99, -40, 71, 179, 192 };
static const int rtlsdr_usb_fc0013_gains[] = {
	-99, -73, -65, -63, -60, -58, -54, 58, 61,
	63, 65, 67, 68, 70, 71, 179, 181, 182,
	184, 186, 188, 191, 197,
};

/* PLL の除数表。freq_hz が freq_max_hz 未満の行を使う。 */
struct rtlsdr_usb_fc00xx_divider {
	rtlsdr_u32 freq_max_hz;
	rtlsdr_u8 multi;
	rtlsdr_u8 reg5;
	rtlsdr_u8 reg6;
};

/* FC0013 の除数表。950 MHz 以上は分周 2 を使う。 */
static const struct rtlsdr_usb_fc00xx_divider rtlsdr_usb_fc0013_dividers[] = {
	{ 37084000, 96, 0x82, 0x00 },
	{ 55625000, 64, 0x02, 0x02 },
	{ 74167000, 48, 0x42, 0x00 },
	{ 111250000, 32, 0x82, 0x02 },
	{ 148334000, 24, 0x22, 0x00 },
	{ 222500000, 16, 0x42, 0x02 },
	{ 296667000, 12, 0x12, 0x00 },
	{ 445000000, 8, 0x22, 0x02 },
	{ 593334000, 6, 0x0a, 0x00 },
	{ 950000000, 4, 0x12, 0x02 },
};

/* FC0012 の除数表。593.334 MHz 以上は分周 4 を使う。 */
static const struct rtlsdr_usb_fc00xx_divider rtlsdr_usb_fc0012_dividers[] = {
	{ 37084000, 96, 0x82, 0x00 },
	{ 55625000, 64, 0x02, 0x02 },
	{ 74167000, 48, 0x42, 0x00 },
	{ 111250000, 32, 0x82, 0x02 },
	{ 148334000, 24, 0x22, 0x00 },
	{ 222500000, 16, 0x42, 0x02 },
	{ 296667000, 12, 0x12, 0x00 },
	{ 445000000, 8, 0x22, 0x02 },
	{ 593334000, 6, 0x0a, 0x00 },
};

static rtlsdr_u32 rtlsdr_usb_timeout(struct rtlsdr_usb *usb,
				     rtlsdr_u32 timeout_ms)
{
	rtlsdr_u64 remaining;

	if (!usb || !timeout_ms)
		return 0;
	if (usb->deadline_ms == ~(rtlsdr_u64)0 || !usb->ops->now_ms)
		return timeout_ms;
	{
		rtlsdr_u64 now = usb->ops->now_ms(usb->context);
		if (now >= usb->deadline_ms)
			return 0;
		remaining = usb->deadline_ms - now;
	}
	if (remaining > ~(rtlsdr_u32)0)
		remaining = ~(rtlsdr_u32)0;
	if (remaining < timeout_ms)
		timeout_ms = (rtlsdr_u32)remaining;
	return timeout_ms;
}

int rtlsdr_usb_init(struct rtlsdr_usb *usb, const struct rtlsdr_usb_ops *ops,
		    void *context, rtlsdr_u32 timeout_ms)
{
	if (!usb || !ops || !ops->ctrl_transfer || !ops->bulk_transfer ||
	    !timeout_ms)
		return -EINVAL;

	memset(usb, 0, sizeof(*usb));
	usb->ops = ops;
	usb->context = context;
	usb->ctrl_timeout_ms = timeout_ms;
	usb->deadline_ms = ~(rtlsdr_u64)0;
	usb->tuner = RTLSDR_TUNER_UNKNOWN;
	usb->xtal_hz = RTLSDR_USB_XTAL_HZ;
	usb->tuner_xtal_hz = RTLSDR_USB_XTAL_HZ;
	return 0;
}

void rtlsdr_usb_set_deadline(struct rtlsdr_usb *usb, rtlsdr_u64 deadline_ms)
{
	if (usb)
		usb->deadline_ms = deadline_ms;
}

static int rtlsdr_usb_ctrl(struct rtlsdr_usb *usb, rtlsdr_u8 bm_request_type,
			   rtlsdr_u16 w_value, rtlsdr_u16 w_index,
			   rtlsdr_u8 *data, rtlsdr_u16 length,
			   rtlsdr_u32 timeout_ms)
{
	timeout_ms = rtlsdr_usb_timeout(usb, timeout_ms);
	if (!timeout_ms)
		return -ETIMEDOUT;
	return usb->ops->ctrl_transfer(usb->context, bm_request_type, 0,
				       w_value, w_index, data, length,
				       timeout_ms);
}

static int rtlsdr_usb_write_array(struct rtlsdr_usb *usb, rtlsdr_u8 block,
				  rtlsdr_u16 addr, const rtlsdr_u8 *data,
				  rtlsdr_u8 len)
{
	return rtlsdr_usb_ctrl(usb, RTLSDR_USB_CTRL_OUT, addr,
			       (rtlsdr_u16)((block << 8) | 0x10),
			       (rtlsdr_u8 *)data, len, usb->ctrl_timeout_ms);
}

static int rtlsdr_usb_read_array(struct rtlsdr_usb *usb, rtlsdr_u8 block,
				 rtlsdr_u16 addr, rtlsdr_u8 *data, rtlsdr_u8 len)
{
	return rtlsdr_usb_ctrl(usb, RTLSDR_USB_CTRL_IN, addr,
			       (rtlsdr_u16)(block << 8), data, len,
			       usb->ctrl_timeout_ms);
}

int rtlsdr_usb_write_reg(struct rtlsdr_usb *usb, rtlsdr_u8 block,
			 rtlsdr_u16 addr, rtlsdr_u16 val, rtlsdr_u8 len)
{
	rtlsdr_u8 data[2];

	if (!usb || !usb->ops || (len != 1 && len != 2))
		return -EINVAL;
	if (len == 1) {
		data[0] = (rtlsdr_u8)(val & 0xff);
	} else {
		data[0] = (rtlsdr_u8)(val >> 8);
		data[1] = (rtlsdr_u8)(val & 0xff);
	}
	return rtlsdr_usb_write_array(usb, block, addr, data, len);
}

int rtlsdr_usb_read_reg(struct rtlsdr_usb *usb, rtlsdr_u8 block,
			rtlsdr_u16 addr, rtlsdr_u8 len, rtlsdr_u16 *val)
{
	rtlsdr_u8 data[2] = { 0, 0 };
	int ret;

	if (!usb || !usb->ops || !val || (len != 1 && len != 2))
		return -EINVAL;
	ret = rtlsdr_usb_read_array(usb, block, addr, data, len);
	if (ret)
		return ret;
	/*
	 * librtlsdr の read_reg は len==1 のとき data[1] が未初期化だが、
	 * 書き戻しは 1 バイトのため結果は同じ。こちらは 0 で初期化して返す。
	 */
	*val = (len == 1) ? data[0] : (rtlsdr_u16)((data[1] << 8) | data[0]);
	return 0;
}

int rtlsdr_usb_demod_write_reg(struct rtlsdr_usb *usb, rtlsdr_u8 page,
			       rtlsdr_u16 addr, rtlsdr_u16 val, rtlsdr_u8 len)
{
	rtlsdr_u8 data[2];
	rtlsdr_u16 dummy = 0;
	int ret;

	if (!usb || !usb->ops || (len != 1 && len != 2))
		return -EINVAL;
	if (len == 1) {
		data[0] = (rtlsdr_u8)(val & 0xff);
	} else {
		data[0] = (rtlsdr_u8)(val >> 8);
		data[1] = (rtlsdr_u8)(val & 0xff);
	}
	ret = rtlsdr_usb_ctrl(usb, RTLSDR_USB_CTRL_OUT,
			      (rtlsdr_u16)((addr << 8) | 0x20),
			      (rtlsdr_u16)(0x10 | page), data, len,
			      usb->ctrl_timeout_ms);
	if (ret)
		return ret;
	/*
	 * 書き込みのたびに復調器のページ 0x0a レジスタ 0x01 を読む。
	 * librtlsdr と同じ空読みで、値は使わない。制御経路を落ち着かせる
	 * ためのもので、読めたかどうかは書き込みの成否にしない。
	 */
	(void)rtlsdr_usb_demod_read_reg(usb, 0x0a, 0x01, 1, &dummy);
	return 0;
}

int rtlsdr_usb_demod_read_reg(struct rtlsdr_usb *usb, rtlsdr_u8 page,
			      rtlsdr_u16 addr, rtlsdr_u8 len, rtlsdr_u16 *val)
{
	rtlsdr_u8 data[2] = { 0, 0 };
	int ret;

	if (!usb || !usb->ops || !val || (len != 1 && len != 2))
		return -EINVAL;
	ret = rtlsdr_usb_ctrl(usb, RTLSDR_USB_CTRL_IN,
			      (rtlsdr_u16)((addr << 8) | 0x20),
			      (rtlsdr_u16)page, data, len,
			      usb->ctrl_timeout_ms);
	if (ret)
		return ret;
	*val = (len == 1) ? data[0] : (rtlsdr_u16)((data[1] << 8) | data[0]);
	return 0;
}

int rtlsdr_usb_i2c_write_reg(struct rtlsdr_usb *usb, rtlsdr_u8 i2c_addr,
			     rtlsdr_u8 reg, rtlsdr_u8 val)
{
	rtlsdr_u8 data[2];

	if (!usb || !usb->ops)
		return -EINVAL;
	data[0] = reg;
	data[1] = val;
	return rtlsdr_usb_write_array(usb, RTLSDR_USB_BLOCK_I2C, i2c_addr,
				      data, sizeof(data));
}

int rtlsdr_usb_i2c_read_reg(struct rtlsdr_usb *usb, rtlsdr_u8 i2c_addr,
			    rtlsdr_u8 reg, rtlsdr_u8 *val)
{
	rtlsdr_u8 data = 0;
	int ret;

	if (!usb || !usb->ops || !val)
		return -EINVAL;
	ret = rtlsdr_usb_write_array(usb, RTLSDR_USB_BLOCK_I2C, i2c_addr,
				     &reg, 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_read_array(usb, RTLSDR_USB_BLOCK_I2C, i2c_addr,
				    &data, 1);
	if (ret)
		return ret;
	*val = data;
	return 0;
}

int rtlsdr_usb_set_i2c_repeater(struct rtlsdr_usb *usb, bool on)
{
	if (!usb || !usb->ops)
		return -EINVAL;
	return rtlsdr_usb_demod_write_reg(usb, 1, 0x01, on ? 0x18 : 0x10, 1);
}

static int rtlsdr_usb_gpio_set_output(struct rtlsdr_usb *usb, rtlsdr_u8 gpio)
{
	rtlsdr_u16 val = 0;
	int ret;

	ret = rtlsdr_usb_read_reg(usb, RTLSDR_USB_BLOCK_SYS, RTLSDR_USB_GPD,
				  1, &val);
	if (ret)
		return ret;
	ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_SYS, RTLSDR_USB_GPD,
				   (rtlsdr_u16)(val & ~(1u << gpio)), 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_read_reg(usb, RTLSDR_USB_BLOCK_SYS, RTLSDR_USB_GPOE,
				  1, &val);
	if (ret)
		return ret;
	return rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_SYS,
				    RTLSDR_USB_GPOE,
				    (rtlsdr_u16)(val | (1u << gpio)), 1);
}

static int rtlsdr_usb_gpio_set_bit(struct rtlsdr_usb *usb, rtlsdr_u8 gpio,
				   bool val)
{
	rtlsdr_u16 reg = 0;
	int ret;

	ret = rtlsdr_usb_read_reg(usb, RTLSDR_USB_BLOCK_SYS, RTLSDR_USB_GPO,
				  1, &reg);
	if (ret)
		return ret;
	if (val)
		reg = (rtlsdr_u16)(reg | (1u << gpio));
	else
		reg = (rtlsdr_u16)(reg & ~(1u << gpio));
	return rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_SYS,
				    RTLSDR_USB_GPO, reg, 1);
}

static int rtlsdr_usb_set_fir(struct rtlsdr_usb *usb)
{
	rtlsdr_u8 fir[20];
	int i, ret;

	for (i = 0; i < 8; ++i)
		fir[i] = (rtlsdr_u8)(rtlsdr_usb_fir_default[i] & 0xff);
	for (i = 0; i < 8; i += 2) {
		const int val0 = rtlsdr_usb_fir_default[8 + i];
		const int val1 = rtlsdr_usb_fir_default[8 + i + 1];
		fir[8 + i * 3 / 2] = (rtlsdr_u8)(val0 >> 4);
		fir[8 + i * 3 / 2 + 1] =
			(rtlsdr_u8)((val0 << 4) | ((val1 >> 8) & 0x0f));
		fir[8 + i * 3 / 2 + 2] = (rtlsdr_u8)(val1 & 0xff);
	}
	for (i = 0; i < (int)sizeof(fir); i++) {
		ret = rtlsdr_usb_demod_write_reg(usb, 1, (rtlsdr_u16)(0x1c + i),
						fir[i], 1);
		if (ret)
			return ret;
	}
	return 0;
}

static int rtlsdr_usb_init_baseband(struct rtlsdr_usb *usb)
{
	unsigned int i;
	int ret;

	/* USB の初期化 */
	ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_USB,
				   RTLSDR_USB_SYSCTL, 0x09, 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_USB,
				   RTLSDR_USB_EPA_MAXPKT, 0x0002, 2);
	if (ret)
		return ret;
	ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_USB,
				   RTLSDR_USB_EPA_CTL, 0x1002, 2);
	if (ret)
		return ret;

	/* 復調器の電源投入 */
	ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_SYS,
				   RTLSDR_USB_DEMOD_CTL_1, 0x22, 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_SYS,
				   RTLSDR_USB_DEMOD_CTL, 0xe8, 1);
	if (ret)
		return ret;

	/* 復調器のリセット (bit 3、ソフトリセット) */
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x01, 0x14, 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x01, 0x10, 1);
	if (ret)
		return ret;

	/* スペクトラム反転と隣接チャンネル除去を無効にする */
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x15, 0x00, 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x16, 0x0000, 2);
	if (ret)
		return ret;

	/* DDC シフトと IF 周波数のレジスタを消す */
	for (i = 0; i < 6; i++) {
		ret = rtlsdr_usb_demod_write_reg(usb, 1, (rtlsdr_u16)(0x16 + i),
						0x00, 1);
		if (ret)
			return ret;
	}

	ret = rtlsdr_usb_set_fir(usb);
	if (ret)
		return ret;

	/* SDR モードを有効にし、DAGC (bit 5) を無効にする */
	ret = rtlsdr_usb_demod_write_reg(usb, 0, 0x19, 0x05, 1);
	if (ret)
		return ret;

	/* FSM の状態保持レジスタの初期化 */
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x93, 0xf0, 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x94, 0x0f, 1);
	if (ret)
		return ret;

	/* AGC を無効にする */
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x11, 0x00, 1);
	if (ret)
		return ret;

	/* RF と IF の AGC ループを無効にする */
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x04, 0x00, 1);
	if (ret)
		return ret;

	/* PID フィルタを無効にする */
	ret = rtlsdr_usb_demod_write_reg(usb, 0, 0x61, 0x60, 1);
	if (ret)
		return ret;

	/* ADC_I/ADC_Q の既定の経路を使う */
	ret = rtlsdr_usb_demod_write_reg(usb, 0, 0x06, 0x80, 1);
	if (ret)
		return ret;

	/* Zero-IF モード、DC キャンセル、IQ 推定/補償を有効にする */
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0xb1, 0x1b, 1);
	if (ret)
		return ret;

	/* TP_CK0 への 4.096 MHz クロック出力を無効にする */
	return rtlsdr_usb_demod_write_reg(usb, 0, 0x0d, 0x83, 1);
}

int rtlsdr_usb_probe_tuner(struct rtlsdr_usb *usb, enum rtlsdr_tuner *tuner)
{
	rtlsdr_u8 id = 0;
	int ret, close_ret;

	if (!usb || !usb->ops || !tuner)
		return -EINVAL;
	ret = rtlsdr_usb_set_i2c_repeater(usb, true);
	if (ret)
		return ret;
	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x00,
				      &id);
	if (ret)
		goto out;
	if (id == RTLSDR_USB_FC0013_CHIP_ID) {
		*tuner = RTLSDR_TUNER_FC0013;
		ret = 0;
		goto out;
	}
	if (id == RTLSDR_USB_FC0012_CHIP_ID) {
		*tuner = RTLSDR_TUNER_FC0012;
		/*
		 * librtlsdr と同じく、FC0012 の検出後に GPIO 6 を出力に
		 * 設定する。用途は librtlsdr の記述からは分からないが、
		 * 検出の手順として同じ列にする。
		 */
		ret = rtlsdr_usb_gpio_set_output(usb, 6);
		goto out;
	}
	/*
	 * FC0012 はリセットしないと応答しない場合があるため、GPIO 4 で
	 * チューナーをリセットしてから再試行する。
	 */
	ret = rtlsdr_usb_gpio_set_output(usb, 4);
	if (!ret)
		ret = rtlsdr_usb_gpio_set_bit(usb, 4, true);
	if (!ret)
		ret = rtlsdr_usb_gpio_set_bit(usb, 4, false);
	if (ret)
		goto out;
	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x00,
				      &id);
	if (ret)
		goto out;
	if (id == RTLSDR_USB_FC0013_CHIP_ID) {
		*tuner = RTLSDR_TUNER_FC0013;
		ret = 0;
		goto out;
	}
	if (id == RTLSDR_USB_FC0012_CHIP_ID) {
		*tuner = RTLSDR_TUNER_FC0012;
		ret = rtlsdr_usb_gpio_set_output(usb, 6);
		goto out;
	}
	*tuner = RTLSDR_TUNER_UNKNOWN;
	ret = -ENODEV;
out:
	close_ret = rtlsdr_usb_set_i2c_repeater(usb, false);
	return ret ? ret : close_ret;
}

static int rtlsdr_usb_tuner_init(struct rtlsdr_usb *usb)
{
	const rtlsdr_u8 *regs;
	unsigned int i;
	int ret = 0;

	if (usb->tuner == RTLSDR_TUNER_FC0013)
		regs = rtlsdr_usb_fc0013_init_regs;
	else if (usb->tuner == RTLSDR_TUNER_FC0012)
		regs = rtlsdr_usb_fc0012_init_regs;
	else
		return -ENODEV;
	for (i = 1; i <= 0x15; i++) {
		ret = rtlsdr_usb_i2c_write_reg(usb,
					      RTLSDR_USB_FC00XX_I2C_ADDR,
					      (rtlsdr_u8)i, regs[i - 1]);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * FC0012/FC0013 共通の PLL 計算。freq_hz から分周数と VCO 周波数を求め、
 * レジスタ 1..6 へ書く値を reg[1..6] に入れる。帯域幅は 6 MHz 固定。
 * 有効な組み合わせがない場合は -EINVAL を返す。
 */
static int rtlsdr_usb_fc00xx_pll(struct rtlsdr_usb *usb, rtlsdr_u32 freq_hz,
				 rtlsdr_u8 reg[7], int *vco_select,
				 rtlsdr_u8 *multi_out)
{
	const struct rtlsdr_usb_fc00xx_divider *table;
	size_t table_size, i;
	rtlsdr_u8 multi = 0;
	rtlsdr_u64 f_vco;
	rtlsdr_u32 xtal_freq_div_2;
	int xdiv, pm, am, reg1, reg2;
	rtlsdr_u32 xin;

	if (usb->tuner == RTLSDR_TUNER_FC0013) {
		table = rtlsdr_usb_fc0013_dividers;
		table_size = sizeof(rtlsdr_usb_fc0013_dividers) /
			sizeof(rtlsdr_usb_fc0013_dividers[0]);
	} else if (usb->tuner == RTLSDR_TUNER_FC0012) {
		table = rtlsdr_usb_fc0012_dividers;
		table_size = sizeof(rtlsdr_usb_fc0012_dividers) /
			sizeof(rtlsdr_usb_fc0012_dividers[0]);
	} else {
		return -ENODEV;
	}
	for (i = 0; i < table_size; i++) {
		if (freq_hz < table[i].freq_max_hz) {
			multi = table[i].multi;
			reg[5] = table[i].reg5;
			reg[6] = table[i].reg6;
			break;
		}
	}
	if (multi == 0) {
		/* 表の末尾より高い周波数 */
		if (usb->tuner == RTLSDR_TUNER_FC0013) {
			multi = 2;
			reg[5] = 0x0a;
			reg[6] = 0x02;
		} else {
			multi = 4;
			reg[5] = 0x0a;
			reg[6] = 0x02;
		}
	}

	f_vco = (rtlsdr_u64)freq_hz * multi;
	*vco_select = 0;
	if (f_vco >= 3060000000u) {
		reg[6] |= 0x08;
		*vco_select = 1;
	}

	xtal_freq_div_2 = usb->tuner_xtal_hz / 2;
	xdiv = (int)(f_vco / xtal_freq_div_2);
	if ((f_vco - (rtlsdr_u64)xdiv * xtal_freq_div_2) >=
	    (xtal_freq_div_2 / 2))
		xdiv++;

	pm = xdiv / 8;
	am = xdiv - (8 * pm);
	if (am < 2) {
		am += 8;
		pm--;
	}
	if (pm > 31) {
		reg1 = am + (8 * (pm - 31));
		reg2 = 31;
	} else {
		reg1 = am;
		reg2 = pm;
	}
	/* 範囲の検査は、uint8 への切り詰めの前に行う。 */
	if ((reg1 > 15) || (reg2 < 0x0b))
		return -EINVAL;
	reg[1] = (rtlsdr_u8)reg1;
	reg[2] = (rtlsdr_u8)reg2;
	if (multi_out)
		*multi_out = multi;

	/* クロック出力を固定する */
	reg[6] |= 0x20;

	/* VCO 周波数から XIN (デルタシグマ PLL の小数部) を求める */
	xin = (rtlsdr_u32)((f_vco - (f_vco / xtal_freq_div_2) *
			    xtal_freq_div_2) / 1000);
	xin = (xin << 15) / (xtal_freq_div_2 / 1000);
	if (xin >= 16384)
		xin += 32768;
	reg[3] = (rtlsdr_u8)(xin >> 8);
	reg[4] = (rtlsdr_u8)(xin & 0xff);

	reg[6] &= 0x3f; /* ビット 6 と 7 が帯域幅 */
	reg[6] |= 0x80; /* 6 MHz */

	/* Realtek の復調器向けの変更 */
	reg[5] |= 0x07;
	return 0;
}

/* VCO の校正と、VCO 選択の再調整。reg[6] は PLL の計算結果。 */
static int rtlsdr_usb_fc00xx_vco_cal(struct rtlsdr_usb *usb, rtlsdr_u8 reg6,
				     int vco_select)
{
	rtlsdr_u8 tmp = 0;
	int ret;

	ret = rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e,
				       0x80);
	if (ret)
		return ret;
	ret = rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e,
				       0x00);
	if (ret)
		return ret;
	ret = rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e,
				       0x00);
	if (ret)
		return ret;
	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e,
				      &tmp);
	if (ret)
		return ret;
	tmp &= 0x3f;
	if (vco_select) {
		if (tmp > 0x3c) {
			ret = rtlsdr_usb_i2c_write_reg(
				usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x06,
				(rtlsdr_u8)(reg6 & ~0x08));
			if (ret)
				return ret;
			ret = rtlsdr_usb_i2c_write_reg(
				usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e, 0x80);
			if (ret)
				return ret;
			ret = rtlsdr_usb_i2c_write_reg(
				usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e, 0x00);
		}
	} else {
		if (tmp < 0x02) {
			ret = rtlsdr_usb_i2c_write_reg(
				usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x06,
				(rtlsdr_u8)(reg6 | 0x08));
			if (ret)
				return ret;
			ret = rtlsdr_usb_i2c_write_reg(
				usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e, 0x80);
			if (ret)
				return ret;
			ret = rtlsdr_usb_i2c_write_reg(
				usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0e, 0x00);
		}
	}
	return ret;
}

static int rtlsdr_usb_fc0013_set_vhf_track(struct rtlsdr_usb *usb,
					   rtlsdr_u32 freq_hz)
{
	rtlsdr_u8 tmp = 0;
	int ret;

	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x1d,
				      &tmp);
	if (ret)
		return ret;
	tmp &= 0xe3;
	if (freq_hz <= 177500000)
		tmp |= 0x1c;
	else if (freq_hz <= 184500000)
		tmp |= 0x18;
	else if (freq_hz <= 191500000)
		tmp |= 0x14;
	else if (freq_hz <= 198500000)
		tmp |= 0x10;
	else if (freq_hz <= 205500000)
		tmp |= 0x0c;
	else if (freq_hz <= 219500000)
		tmp |= 0x08;
	else if (freq_hz < 300000000)
		tmp |= 0x04;
	else
		tmp |= 0x1c;
	return rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR,
					0x1d, tmp);
}

static int rtlsdr_usb_fc0013_set_params(struct rtlsdr_usb *usb,
					rtlsdr_u32 freq_hz)
{
	rtlsdr_u8 reg[7] = { 0 };
	rtlsdr_u8 tmp = 0;
	rtlsdr_u8 multi = 0;
	int vco_select = 0;
	int i, ret;

	ret = rtlsdr_usb_fc0013_set_vhf_track(usb, freq_hz);
	if (ret)
		return ret;

	if (freq_hz < 300000000) {
		/* VHF フィルタを有効にし、UHF と GPS を無効にする */
		ret = rtlsdr_usb_i2c_read_reg(usb,
					      RTLSDR_USB_FC00XX_I2C_ADDR, 0x07,
					      &tmp);
		if (ret)
			return ret;
		ret = rtlsdr_usb_i2c_write_reg(usb,
					       RTLSDR_USB_FC00XX_I2C_ADDR, 0x07,
					       (rtlsdr_u8)(tmp | 0x10));
		if (ret)
			return ret;
		ret = rtlsdr_usb_i2c_read_reg(usb,
					      RTLSDR_USB_FC00XX_I2C_ADDR, 0x14,
					      &tmp);
		if (ret)
			return ret;
		ret = rtlsdr_usb_i2c_write_reg(usb,
					       RTLSDR_USB_FC00XX_I2C_ADDR, 0x14,
					       (rtlsdr_u8)(tmp & 0x1f));
		if (ret)
			return ret;
	} else {
		/* VHF フィルタを無効にし、UHF を有効にし、GPS を無効にする */
		ret = rtlsdr_usb_i2c_read_reg(usb,
					      RTLSDR_USB_FC00XX_I2C_ADDR, 0x07,
					      &tmp);
		if (ret)
			return ret;
		ret = rtlsdr_usb_i2c_write_reg(usb,
					       RTLSDR_USB_FC00XX_I2C_ADDR, 0x07,
					       (rtlsdr_u8)(tmp & 0xef));
		if (ret)
			return ret;
		ret = rtlsdr_usb_i2c_read_reg(usb,
					      RTLSDR_USB_FC00XX_I2C_ADDR, 0x14,
					      &tmp);
		if (ret)
			return ret;
		ret = rtlsdr_usb_i2c_write_reg(usb,
					       RTLSDR_USB_FC00XX_I2C_ADDR, 0x14,
					       (rtlsdr_u8)((tmp & 0x1f) | 0x40));
		if (ret)
			return ret;
	}

	ret = rtlsdr_usb_fc00xx_pll(usb, freq_hz, reg, &vco_select, &multi);
	if (ret)
		return ret;
	for (i = 1; i <= 6; i++) {
		ret = rtlsdr_usb_i2c_write_reg(usb,
					       RTLSDR_USB_FC00XX_I2C_ADDR,
					       (rtlsdr_u8)i, reg[i]);
		if (ret)
			return ret;
	}

	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x11,
				      &tmp);
	if (ret)
		return ret;
	/* 分周 64 のときだけレジスタ 0x11 のビット 2 を立てる。 */
	if (multi == 64)
		tmp |= 0x04;
	else
		tmp &= 0xfb;
	ret = rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR,
				       0x11, tmp);
	if (ret)
		return ret;

	return rtlsdr_usb_fc00xx_vco_cal(usb, reg[6], vco_select);
}

static int rtlsdr_usb_fc0012_set_params(struct rtlsdr_usb *usb,
					rtlsdr_u32 freq_hz)
{
	rtlsdr_u8 reg[7] = { 0 };
	int vco_select = 0;
	int i, ret;

	ret = rtlsdr_usb_fc00xx_pll(usb, freq_hz, reg, &vco_select, NULL);
	if (ret)
		return ret;
	for (i = 1; i <= 6; i++) {
		ret = rtlsdr_usb_i2c_write_reg(usb,
					       RTLSDR_USB_FC00XX_I2C_ADDR,
					       (rtlsdr_u8)i, reg[i]);
		if (ret)
			return ret;
	}
	return rtlsdr_usb_fc00xx_vco_cal(usb, reg[6], vco_select);
}

static int rtlsdr_usb_fc0013_set_lna_gain(struct rtlsdr_usb *usb, int gain)
{
	rtlsdr_u8 tmp = 0;
	size_t i, count;
	int ret;

	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x14,
				      &tmp);
	if (ret)
		return ret;
	tmp &= 0xe0;
	count = sizeof(rtlsdr_usb_fc0013_lna_gains) /
		sizeof(rtlsdr_usb_fc0013_lna_gains[0]) / 2;
	for (i = 0; i < count; i++) {
		if ((rtlsdr_usb_fc0013_lna_gains[i * 2] >= gain) ||
		    (i + 1 == count)) {
			tmp |= (rtlsdr_u8)rtlsdr_usb_fc0013_lna_gains[i * 2 + 1];
			break;
		}
	}
	return rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR,
					0x14, tmp);
}

static int rtlsdr_usb_fc0013_set_gain_mode(struct rtlsdr_usb *usb, bool manual)
{
	rtlsdr_u8 tmp = 0;
	int ret;

	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x0d,
				      &tmp);
	if (ret)
		return ret;
	if (manual)
		tmp |= (1u << 3);
	else
		tmp &= ~(1u << 3);
	ret = rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR,
				       0x0d, tmp);
	if (ret)
		return ret;
	/* IF 利得は当面は固定値とする (librtlsdr と同じ)。 */
	return rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR,
					0x13, 0x0a);
}

static int rtlsdr_usb_fc0012_set_gain(struct rtlsdr_usb *usb, int gain)
{
	rtlsdr_u8 tmp = 0;
	int ret;

	ret = rtlsdr_usb_i2c_read_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR, 0x13,
				      &tmp);
	if (ret)
		return ret;
	tmp &= 0xe0;
	if (gain < -40)
		tmp |= 0x02; /* -9.9 dB */
	else if (gain < 71)
		tmp |= 0x00; /* -4.0 dB */
	else if (gain < 179)
		tmp |= 0x08; /* 7.1 dB */
	else if (gain < 192)
		tmp |= 0x17; /* 17.9 dB */
	else
		tmp |= 0x10; /* 19.2 dB */
	return rtlsdr_usb_i2c_write_reg(usb, RTLSDR_USB_FC00XX_I2C_ADDR,
					0x13, tmp);
}

int rtlsdr_usb_open(struct rtlsdr_usb *usb)
{
	int ret, close_ret;

	if (!usb || !usb->ops)
		return -EINVAL;
	ret = rtlsdr_usb_init_baseband(usb);
	if (ret)
		return ret;
	ret = rtlsdr_usb_probe_tuner(usb, &usb->tuner);
	if (ret)
		return ret;
	usb->tuner_xtal_hz = usb->xtal_hz;
	usb->freq_hz = 0;
	usb->sample_rate_hz = 0;
	usb->gain_tenth_db = 0;
	usb->iq_bytes = 0;
	usb->iq_reads = 0;
	usb->iq_errors = 0;
	usb->iq_timeouts = 0;
	usb->iq_short_reads = 0;
	ret = rtlsdr_usb_set_i2c_repeater(usb, true);
	if (ret)
		return ret;
	ret = rtlsdr_usb_tuner_init(usb);
	close_ret = rtlsdr_usb_set_i2c_repeater(usb, false);
	return ret ? ret : close_ret;
}

static int rtlsdr_usb_set_sample_freq_correction(struct rtlsdr_usb *usb,
						int ppm)
{
	rtlsdr_u8 tmp;
	int ret;
	int offs = ppm * (-1) * (1 << 24) / 1000000;

	tmp = (rtlsdr_u8)(offs & 0xff);
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x3f, tmp, 1);
	if (ret)
		return ret;
	tmp = (rtlsdr_u8)((offs >> 8) & 0x3f);
	return rtlsdr_usb_demod_write_reg(usb, 1, 0x3e, tmp, 1);
}

int rtlsdr_usb_set_sample_rate(struct rtlsdr_usb *usb, rtlsdr_u32 samp_rate_hz,
			       rtlsdr_u32 *actual_hz)
{
	rtlsdr_u64 rsamp_ratio, real_rsamp_ratio, real_rate;
	int ret;

	if (!usb || !usb->ops)
		return -EINVAL;
	if ((samp_rate_hz <= 225000) || (samp_rate_hz > 3200000) ||
	    ((samp_rate_hz > 300000) && (samp_rate_hz <= 900000)))
		return -EINVAL;

	rsamp_ratio = ((rtlsdr_u64)usb->xtal_hz * (1u << 22)) / samp_rate_hz;
	rsamp_ratio &= 0x0ffffffc;
	real_rsamp_ratio = rsamp_ratio | ((rsamp_ratio & 0x08000000) << 1);
	real_rate = ((rtlsdr_u64)usb->xtal_hz * (1u << 22)) / real_rsamp_ratio;

	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x9f,
					 (rtlsdr_u16)(rsamp_ratio >> 16), 2);
	if (ret)
		return ret;
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0xa1,
					 (rtlsdr_u16)(rsamp_ratio & 0xffff), 2);
	if (ret)
		return ret;
	ret = rtlsdr_usb_set_sample_freq_correction(usb, 0);
	if (ret)
		return ret;

	/* 復調器のリセット (bit 3、ソフトリセット) */
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x01, 0x14, 1);
	if (ret)
		return ret;
	ret = rtlsdr_usb_demod_write_reg(usb, 1, 0x01, 0x10, 1);
	if (ret)
		return ret;

	usb->sample_rate_hz = (rtlsdr_u32)real_rate;
	if (actual_hz)
		*actual_hz = (rtlsdr_u32)real_rate;
	return 0;
}

int rtlsdr_usb_set_center_freq(struct rtlsdr_usb *usb, rtlsdr_u32 freq_hz)
{
	int ret, close_ret;

	if (!usb || !usb->ops)
		return -EINVAL;
	if (usb->tuner == RTLSDR_TUNER_UNKNOWN)
		return -ENODEV;
	ret = rtlsdr_usb_set_i2c_repeater(usb, true);
	if (ret)
		return ret;
	if (usb->tuner == RTLSDR_TUNER_FC0013)
		ret = rtlsdr_usb_fc0013_set_params(usb, freq_hz);
	else
		ret = rtlsdr_usb_fc0012_set_params(usb, freq_hz);
	close_ret = rtlsdr_usb_set_i2c_repeater(usb, false);
	if (ret)
		return ret;
	if (close_ret)
		return close_ret;
	usb->freq_hz = freq_hz;
	return 0;
}

int rtlsdr_usb_set_gain_mode(struct rtlsdr_usb *usb, bool manual)
{
	int ret, close_ret;

	if (!usb || !usb->ops)
		return -EINVAL;
	if (usb->tuner == RTLSDR_TUNER_UNKNOWN)
		return -ENODEV;
	if (usb->tuner == RTLSDR_TUNER_FC0012)
		return 0; /* FC0012 には利得モードの切り替えがない */
	ret = rtlsdr_usb_set_i2c_repeater(usb, true);
	if (ret)
		return ret;
	ret = rtlsdr_usb_fc0013_set_gain_mode(usb, manual);
	close_ret = rtlsdr_usb_set_i2c_repeater(usb, false);
	return ret ? ret : close_ret;
}

int rtlsdr_usb_set_gain(struct rtlsdr_usb *usb, int gain_tenth_db)
{
	int ret, close_ret;

	if (!usb || !usb->ops)
		return -EINVAL;
	if (usb->tuner == RTLSDR_TUNER_UNKNOWN)
		return -ENODEV;
	ret = rtlsdr_usb_set_i2c_repeater(usb, true);
	if (ret)
		return ret;
	if (usb->tuner == RTLSDR_TUNER_FC0013)
		ret = rtlsdr_usb_fc0013_set_lna_gain(usb, gain_tenth_db);
	else
		ret = rtlsdr_usb_fc0012_set_gain(usb, gain_tenth_db);
	close_ret = rtlsdr_usb_set_i2c_repeater(usb, false);
	if (ret)
		return ret;
	if (close_ret)
		return close_ret;
	usb->gain_tenth_db = gain_tenth_db;
	return 0;
}

int rtlsdr_usb_tune(struct rtlsdr_usb *usb, rtlsdr_u32 freq_hz,
		    int gain_tenth_db)
{
	int ret;

	ret = rtlsdr_usb_set_center_freq(usb, freq_hz);
	if (ret)
		return ret;
	ret = rtlsdr_usb_set_gain_mode(usb, true);
	if (ret)
		return ret;
	return rtlsdr_usb_set_gain(usb, gain_tenth_db);
}

/* USB エンドポイント A の FIFO を流し直す (librtlsdr の rtlsdr_reset_buffer と同じ)。
 * 読み出しの直前に呼ばないと復調器がサンプルを送り出さず、バルク読み出しが
 * タイムアウトし続ける。EPA_CTL へ 0x1002 を書いてリセットをかけ、0x0000 で解除する。 */
int rtlsdr_usb_reset_buffer(struct rtlsdr_usb *usb)
{
	int ret;

	if (!usb || !usb->ops)
		return -EINVAL;
	ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_USB,
				   RTLSDR_USB_EPA_CTL, 0x1002, 2);
	if (ret)
		return ret;
	return rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_USB,
				    RTLSDR_USB_EPA_CTL, 0x0000, 2);
}

void rtlsdr_usb_reset_stats(struct rtlsdr_usb *usb)
{
	if (!usb)
		return;
	usb->iq_bytes = 0;
	usb->iq_reads = 0;
	usb->iq_errors = 0;
	usb->iq_timeouts = 0;
	usb->iq_short_reads = 0;
}

int rtlsdr_usb_read_iq(struct rtlsdr_usb *usb, rtlsdr_u8 *data, size_t size,
		       size_t *actual, rtlsdr_u32 timeout_ms)
{
	int ret;

	if (!usb || !usb->ops || !usb->ops->bulk_transfer || !data || !size ||
	    !actual)
		return -EINVAL;
	timeout_ms = rtlsdr_usb_timeout(usb, timeout_ms);
	if (!timeout_ms)
		return -ETIMEDOUT;
	*actual = 0;
	ret = usb->ops->bulk_transfer(usb->context,
				      RTLSDR_USB_IQ_ENDPOINT, data, size,
				      actual, timeout_ms);
	usb->iq_reads++;
	if (*actual)
		usb->iq_bytes += *actual;
	if (ret == -ETIMEDOUT)
		usb->iq_timeouts++;
	else if (ret)
		usb->iq_errors++;
	else if (*actual < size)
		usb->iq_short_reads++;
	return ret;
}

int rtlsdr_usb_get_tuner_gains(enum rtlsdr_tuner tuner, const int **gains)
{
	if (!gains)
		return -EINVAL;
	switch (tuner) {
	case RTLSDR_TUNER_FC0012:
		*gains = rtlsdr_usb_fc0012_gains;
		return (int)(sizeof(rtlsdr_usb_fc0012_gains) /
			     sizeof(rtlsdr_usb_fc0012_gains[0]));
	case RTLSDR_TUNER_FC0013:
		*gains = rtlsdr_usb_fc0013_gains;
		return (int)(sizeof(rtlsdr_usb_fc0013_gains) /
			     sizeof(rtlsdr_usb_fc0013_gains[0]));
	default:
		return -ENODEV;
	}
}

int rtlsdr_usb_close(struct rtlsdr_usb *usb)
{
	int ret, close_ret, off_ret;

	if (!usb || !usb->ops)
		return -EINVAL;
	/* FC0012/FC0013 には終了処理がないため、リピーターを閉じて復調器の電源を切るだけにする。 */
	ret = rtlsdr_usb_set_i2c_repeater(usb, true);
	close_ret = rtlsdr_usb_set_i2c_repeater(usb, false);
	off_ret = rtlsdr_usb_write_reg(usb, RTLSDR_USB_BLOCK_SYS,
				       RTLSDR_USB_DEMOD_CTL, 0x20, 1);
	usb->tuner = RTLSDR_TUNER_UNKNOWN;
	usb->freq_hz = 0;
	usb->sample_rate_hz = 0;
	usb->gain_tenth_db = 0;
	if (ret)
		return ret;
	if (close_ret)
		return close_ret;
	return off_ret;
}
