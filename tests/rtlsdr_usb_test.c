// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTL-SDR USB 制御層の単体試験 (rtlsdr_usb_test.c)
 *
 * 模擬 I/O で制御転送の列を再生し、librtlsdr の手順から写した設定値と
 * 順序を検査する。実機は使わない。模擬は、制御転送のたびに転送内容を
 * 記録し、IN 転送には種類ごとの待ち行列から応答バイトを返す。
 *  - 復調器の空読み (0x0120/0x000a) は 0x00 を返す。
 *  - I2C の読み取り (0x00c6/0x0600) は i2c_reads の待ち行列から返す。
 *  - SYSB レジスタの読み取り (0x3001/0x3003/0x3004、0x0200) は
 *    sysb_reads の待ち行列から返す。
 *
 * 期待値は、ch27 (557.142857 MHz) の PLL 計算と、2.4 MS/s の
 * サンプルレート計算を手で求めた値である。
 */

#include "rtlsdr_usb.h"

#include <errno.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

#define MOCK_LOG_MAX 512
#define MOCK_QUEUE_MAX 64

struct mock_transfer {
	rtlsdr_u8 dir; /* 0: OUT、1: IN */
	rtlsdr_u16 w_value;
	rtlsdr_u16 w_index;
	rtlsdr_u8 data[8];
	rtlsdr_u16 len;
};

struct rtlsdr_mock {
	struct mock_transfer log[MOCK_LOG_MAX];
	unsigned int log_count;
	unsigned int calls;
	rtlsdr_u8 i2c_reads[MOCK_QUEUE_MAX];
	unsigned int i2c_read_count;
	unsigned int i2c_read_pos;
	rtlsdr_u8 sysb_reads[MOCK_QUEUE_MAX];
	unsigned int sysb_read_count;
	unsigned int sysb_read_pos;
	/* fail_call は 1 から数えた制御転送の呼び出し回数。0 は失敗させない。 */
	unsigned int fail_call;
	rtlsdr_u8 bulk_data[1024];
	size_t bulk_size;
	int bulk_result;
	unsigned int bulk_calls;
	rtlsdr_u64 now_ms;
};

static void mock_log(struct rtlsdr_mock *mock, rtlsdr_u8 dir,
		     rtlsdr_u16 w_value, rtlsdr_u16 w_index,
		     const rtlsdr_u8 *data, rtlsdr_u16 len)
{
	unsigned int i;

	if (mock->log_count >= MOCK_LOG_MAX)
		return;
	i = mock->log_count++;
	mock->log[i].dir = dir;
	mock->log[i].w_value = w_value;
	mock->log[i].w_index = w_index;
	mock->log[i].len = len;
	if (len > sizeof(mock->log[i].data))
		len = (rtlsdr_u16)sizeof(mock->log[i].data);
	if (data)
		memcpy(mock->log[i].data, data, len);
	else
		memset(mock->log[i].data, 0, len);
}

static int mock_ctrl_transfer(void *context, rtlsdr_u8 bm_request_type,
			      rtlsdr_u8 b_request, rtlsdr_u16 w_value,
			      rtlsdr_u16 w_index, rtlsdr_u8 *data,
			      rtlsdr_u16 length, rtlsdr_u32 timeout_ms)
{
	struct rtlsdr_mock *mock = context;
	rtlsdr_u8 dir;

	(void)b_request;
	if (!data || !length || !timeout_ms)
		return -EINVAL;
	mock->calls++;
	if (mock->fail_call && mock->calls == mock->fail_call)
		return -EIO;
	dir = (bm_request_type & 0x80) ? 1 : 0;
	if (dir) {
		rtlsdr_u8 value = 0;
		if (w_value == 0x00c6 && w_index == 0x0600) {
			if (mock->i2c_read_pos < mock->i2c_read_count)
				value = mock->i2c_reads[mock->i2c_read_pos++];
		} else if (w_index == 0x0200 &&
			   (w_value == 0x3001 || w_value == 0x3003 ||
			    w_value == 0x3004)) {
			if (mock->sysb_read_pos < mock->sysb_read_count)
				value = mock->sysb_reads[mock->sysb_read_pos++];
		}
		memset(data, value, length);
	}
	mock_log(mock, dir, w_value, w_index, data, length);
	return 0;
}

static int mock_bulk_transfer(void *context, rtlsdr_u8 endpoint,
			      rtlsdr_u8 *data, size_t size, size_t *actual,
			      rtlsdr_u32 timeout_ms)
{
	struct rtlsdr_mock *mock = context;

	(void)timeout_ms;
	if (!actual || endpoint != 0x81)
		return -EINVAL;
	mock->bulk_calls++;
	if (mock->bulk_result) {
		*actual = 0;
		return mock->bulk_result;
	}
	if (mock->bulk_size > size)
		return -EMSGSIZE;
	memcpy(data, mock->bulk_data, mock->bulk_size);
	*actual = mock->bulk_size;
	return 0;
}

static rtlsdr_u64 mock_now_ms(void *context)
{
	return ((struct rtlsdr_mock *)context)->now_ms;
}

static const struct rtlsdr_usb_ops mock_ops = {
	.ctrl_transfer = mock_ctrl_transfer,
	.bulk_transfer = mock_bulk_transfer,
	.now_ms = mock_now_ms,
};

/* OUT 転送だけを順に取り出し、期待表と比べる。 */
struct expected_out {
	rtlsdr_u16 w_value;
	rtlsdr_u16 w_index;
	rtlsdr_u8 len;
	rtlsdr_u8 data[2];
};

static int check_out_log(const struct rtlsdr_mock *mock,
			 const struct expected_out *expected,
			 unsigned int expected_count)
{
	unsigned int i, out = 0;

	for (i = 0; i < mock->log_count; i++) {
		if (mock->log[i].dir != 0)
			continue;
		if (out >= expected_count)
			return -1;
		if (mock->log[i].w_value != expected[out].w_value ||
		    mock->log[i].w_index != expected[out].w_index ||
		    mock->log[i].len != expected[out].len ||
		    memcmp(mock->log[i].data, expected[out].data,
			   expected[out].len) != 0)
			return -2;
		out++;
	}
	return (out == expected_count) ? 0 : -3;
}

/* IN 転送の (w_value、w_index、len) の列だけを確かめる。 */
static int check_in_log(const struct rtlsdr_mock *mock,
			const struct expected_out *expected,
			unsigned int expected_count)
{
	unsigned int i, in = 0;

	for (i = 0; i < mock->log_count; i++) {
		if (mock->log[i].dir != 1)
			continue;
		if (in >= expected_count)
			return -1;
		if (mock->log[i].w_value != expected[in].w_value ||
		    mock->log[i].w_index != expected[in].w_index ||
		    mock->log[i].len != expected[in].len)
			return -2;
		in++;
	}
	return (in == expected_count) ? 0 : -3;
}

static unsigned int count_out(const struct rtlsdr_mock *mock)
{
	unsigned int i, out = 0;

	for (i = 0; i < mock->log_count; i++)
		if (mock->log[i].dir == 0)
			out++;
	return out;
}

static unsigned int count_in(const struct rtlsdr_mock *mock)
{
	unsigned int i, in = 0;

	for (i = 0; i < mock->log_count; i++)
		if (mock->log[i].dir == 1)
			in++;
	return in;
}

/*
 * open() の OUT 期待表 (FC0013 の場合、70 転送)。
 * ベースバンド初期化、I2C リピーターの開閉、チューナー検出、FC0013 の
 * 初期化列の順。検出はリピーターを自分で開閉するため、検出の書き込みの
 * 後に閉じる書き込みが入り、初期化のために開き直す書き込みが続く。
 */
static const struct expected_out open_fc0013_out[] = {
	{ 0x2000, 0x0110, 1, { 0x09 } },
	{ 0x2158, 0x0110, 2, { 0x00, 0x02 } },
	{ 0x2148, 0x0110, 2, { 0x10, 0x02 } },
	{ 0x300b, 0x0210, 1, { 0x22 } },
	{ 0x3000, 0x0210, 1, { 0xe8 } },
	{ 0x0120, 0x0011, 1, { 0x14 } },
	{ 0x0120, 0x0011, 1, { 0x10 } },
	{ 0x1520, 0x0011, 1, { 0x00 } },
	{ 0x1620, 0x0011, 2, { 0x00, 0x00 } },
	{ 0x1620, 0x0011, 1, { 0x00 } },
	{ 0x1720, 0x0011, 1, { 0x00 } },
	{ 0x1820, 0x0011, 1, { 0x00 } },
	{ 0x1920, 0x0011, 1, { 0x00 } },
	{ 0x1a20, 0x0011, 1, { 0x00 } },
	{ 0x1b20, 0x0011, 1, { 0x00 } },
	{ 0x1c20, 0x0011, 1, { 0xca } },
	{ 0x1d20, 0x0011, 1, { 0xdc } },
	{ 0x1e20, 0x0011, 1, { 0xd7 } },
	{ 0x1f20, 0x0011, 1, { 0xd8 } },
	{ 0x2020, 0x0011, 1, { 0xe0 } },
	{ 0x2120, 0x0011, 1, { 0xf2 } },
	{ 0x2220, 0x0011, 1, { 0x0e } },
	{ 0x2320, 0x0011, 1, { 0x35 } },
	{ 0x2420, 0x0011, 1, { 0x06 } },
	{ 0x2520, 0x0011, 1, { 0x50 } },
	{ 0x2620, 0x0011, 1, { 0x9c } },
	{ 0x2720, 0x0011, 1, { 0x0d } },
	{ 0x2820, 0x0011, 1, { 0x71 } },
	{ 0x2920, 0x0011, 1, { 0x11 } },
	{ 0x2a20, 0x0011, 1, { 0x14 } },
	{ 0x2b20, 0x0011, 1, { 0x71 } },
	{ 0x2c20, 0x0011, 1, { 0x74 } },
	{ 0x2d20, 0x0011, 1, { 0x19 } },
	{ 0x2e20, 0x0011, 1, { 0x41 } },
	{ 0x2f20, 0x0011, 1, { 0xa5 } },
	{ 0x1920, 0x0010, 1, { 0x05 } },
	{ 0x9320, 0x0011, 1, { 0xf0 } },
	{ 0x9420, 0x0011, 1, { 0x0f } },
	{ 0x1120, 0x0011, 1, { 0x00 } },
	{ 0x0420, 0x0011, 1, { 0x00 } },
	{ 0x6120, 0x0010, 1, { 0x60 } },
	{ 0x0620, 0x0010, 1, { 0x80 } },
	{ 0xb120, 0x0011, 1, { 0x1b } },
	{ 0x0d20, 0x0010, 1, { 0x83 } },
	{ 0x0120, 0x0011, 1, { 0x18 } },
	{ 0x00c6, 0x0610, 1, { 0x00 } },
	{ 0x0120, 0x0011, 1, { 0x10 } },
	{ 0x0120, 0x0011, 1, { 0x18 } },
	{ 0x00c6, 0x0610, 2, { 0x01, 0x09 } },
	{ 0x00c6, 0x0610, 2, { 0x02, 0x16 } },
	{ 0x00c6, 0x0610, 2, { 0x03, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x04, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x05, 0x17 } },
	{ 0x00c6, 0x0610, 2, { 0x06, 0x02 } },
	{ 0x00c6, 0x0610, 2, { 0x07, 0x2a } },
	{ 0x00c6, 0x0610, 2, { 0x08, 0xff } },
	{ 0x00c6, 0x0610, 2, { 0x09, 0x6e } },
	{ 0x00c6, 0x0610, 2, { 0x0a, 0xb8 } },
	{ 0x00c6, 0x0610, 2, { 0x0b, 0x82 } },
	{ 0x00c6, 0x0610, 2, { 0x0c, 0xfe } },
	{ 0x00c6, 0x0610, 2, { 0x0d, 0x01 } },
	{ 0x00c6, 0x0610, 2, { 0x0e, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x0f, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x10, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x11, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x12, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x13, 0x00 } },
	{ 0x00c6, 0x0610, 2, { 0x14, 0x50 } },
	{ 0x00c6, 0x0610, 2, { 0x15, 0x01 } },
	{ 0x0120, 0x0011, 1, { 0x10 } },
};

/* open() の IN 期待表 (FC0013 の場合、44 転送)。
 * 39 のベースバンド空読み、リピーター開の空読み、検出の読み取り、
 * リピーター閉の空読み、初期化のためのリピーター開の空読み、
 * リピーター閉の空読みの順。 */
static const struct expected_out open_fc0013_in[] = {
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x00c6, 0x0600, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
	{ 0x0120, 0x000a, 1, { 0 } },
};

/* FC0012 の初期化列 (レジスタ 0x01..0x15)。 */
static const rtlsdr_u8 fc0012_init_regs[0x15] = {
	0x05, 0x10, 0x00, 0x00, 0x0f, 0x00, 0x20, 0xff,
	0x6e, 0xb8, 0x82, 0xfe, 0x02, 0x00, 0x00, 0x00,
	0x00, 0x1f, 0x00, 0x00, 0x04,
};

static void mock_queue_i2c(struct rtlsdr_mock *mock, const rtlsdr_u8 *values,
			   unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		mock->i2c_reads[mock->i2c_read_count++] = values[i];
}

static void mock_queue_sysb(struct rtlsdr_mock *mock, const rtlsdr_u8 *values,
			    unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		mock->sysb_reads[mock->sysb_read_count++] = values[i];
}

/*
 * OUT の記録から、I2C の書き込み (0x00c6/0x0610、長さ 2) だけを取り出し、
 * (レジスタ、値) の列と比べる。offset は OUT 転送の何番目から見るか。
 */
static int check_i2c_writes(const struct rtlsdr_mock *mock,
			    unsigned int out_offset,
			    const rtlsdr_u8 (*writes)[2],
			    unsigned int write_count)
{
	unsigned int i, out = 0, found = 0;

	for (i = 0; i < mock->log_count; i++) {
		if (mock->log[i].dir != 0)
			continue;
		if (out++ < out_offset)
			continue;
		if (mock->log[i].w_value != 0x00c6 ||
		    mock->log[i].w_index != 0x0610 ||
		    mock->log[i].len != 2 ||
		    mock->log[i].data[0] != writes[found][0] ||
		    mock->log[i].data[1] != writes[found][1])
			return -2;
		if (++found == write_count)
			return 0;
	}
	return -3;
}

static int test_init_validation(void)
{
	struct rtlsdr_usb usb;

	CHECK(rtlsdr_usb_init(NULL, &mock_ops, NULL, 300) == -EINVAL);
	CHECK(rtlsdr_usb_init(&usb, NULL, NULL, 300) == -EINVAL);
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, NULL, 0) == -EINVAL);
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, NULL, 300) == 0);
	CHECK(usb.tuner == RTLSDR_TUNER_UNKNOWN);
	CHECK(usb.xtal_hz == 28800000);
	CHECK(usb.tuner_xtal_hz == 28800000);
	CHECK(usb.freq_hz == 0 && usb.sample_rate_hz == 0);
	return 0;
}

static int test_open_fc0013(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	rtlsdr_u8 probe[] = { 0xa3 };

	mock_queue_i2c(&mock, probe, sizeof(probe));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);
	CHECK(usb.tuner == RTLSDR_TUNER_FC0013);
	CHECK(check_out_log(&mock, open_fc0013_out,
			    sizeof(open_fc0013_out) /
				    sizeof(open_fc0013_out[0])) == 0);
	CHECK(check_in_log(&mock, open_fc0013_in,
			   sizeof(open_fc0013_in) /
				   sizeof(open_fc0013_in[0])) == 0);
	CHECK(mock.log_count == 114);
	return 0;
}

static int test_sample_rate(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	rtlsdr_u8 probe[] = { 0xa3 };
	rtlsdr_u32 actual = 0;
	unsigned int base;
	static const struct expected_out rate_24m[] = {
		{ 0x9f20, 0x0011, 2, { 0x03, 0x00 } },
		{ 0xa120, 0x0011, 2, { 0x00, 0x00 } },
		{ 0x3f20, 0x0011, 1, { 0x00 } },
		{ 0x3e20, 0x0011, 1, { 0x00 } },
		{ 0x0120, 0x0011, 1, { 0x14 } },
		{ 0x0120, 0x0011, 1, { 0x10 } },
	};
	static const struct expected_out rate_1m[] = {
		{ 0x9f20, 0x0011, 2, { 0x07, 0x33 } },
		{ 0xa120, 0x0011, 2, { 0x33, 0x30 } },
		{ 0x3f20, 0x0011, 1, { 0x00 } },
		{ 0x3e20, 0x0011, 1, { 0x00 } },
		{ 0x0120, 0x0011, 1, { 0x14 } },
		{ 0x0120, 0x0011, 1, { 0x10 } },
	};

	mock_queue_i2c(&mock, probe, sizeof(probe));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);

	/* 2.4 MS/s は比が 0x03000000 ちょうどになり、実測値も 2.4 MHz になる */
	base = count_out(&mock);
	CHECK(rtlsdr_usb_set_sample_rate(&usb, 2400000, &actual) == 0);
	CHECK(actual == 2400000 && usb.sample_rate_hz == 2400000);
	{
		struct rtlsdr_mock slice = { 0 };
		unsigned int i, out = 0;
		for (i = 0; i < mock.log_count; i++) {
			if (mock.log[i].dir == 0 && out++ >= base)
				slice.log[slice.log_count++] = mock.log[i];
		}
		CHECK(check_out_log(&slice, rate_24m,
				    sizeof(rate_24m) / sizeof(rate_24m[0])) == 0);
	}

	/* 1 MHz は比が 0x07333330 になり、下位の語も 0 ではない */
	base = count_out(&mock);
	CHECK(rtlsdr_usb_set_sample_rate(&usb, 1000000, &actual) == 0);
	CHECK(actual == 1000000 && usb.sample_rate_hz == 1000000);
	{
		struct rtlsdr_mock slice = { 0 };
		unsigned int i, out = 0;
		for (i = 0; i < mock.log_count; i++) {
			if (mock.log[i].dir == 0 && out++ >= base)
				slice.log[slice.log_count++] = mock.log[i];
		}
		CHECK(check_out_log(&slice, rate_1m,
				    sizeof(rate_1m) / sizeof(rate_1m[0])) == 0);
	}

	CHECK(rtlsdr_usb_set_sample_rate(&usb, 225000, NULL) == -EINVAL);
	CHECK(rtlsdr_usb_set_sample_rate(&usb, 300001, NULL) == -EINVAL);
	CHECK(rtlsdr_usb_set_sample_rate(&usb, 900000, NULL) == -EINVAL);
	CHECK(rtlsdr_usb_set_sample_rate(&usb, 3200001, NULL) == -EINVAL);
	return 0;
}

static int test_tune_fc0013(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	/*
	 * I2C 読み取りの列: 検出 (0xa3)、VHF トラック 0x1d、フィルタ 0x07、
	 * 0x14、PLL 後の 0x11、VCO 校正の 0x0e、利得モードの 0x0d、LNA の 0x14。
	 * 0x07 は初期化時の値 0x2a、0x14 は 0x50、0x0e は 0x20 (再調整なし)、
	 * 0x0d は 0x01、LNA の 0x14 は 0x50 を返す。
	 */
	rtlsdr_u8 reads[] = { 0xa3, 0x00, 0x2a, 0x50, 0x00, 0x20, 0x01, 0x50 };
	unsigned int base;
	static const rtlsdr_u8 pll_writes[][2] = {
		{ 0x01, 0x08 }, { 0x02, 0x1c }, { 0x03, 0x12 },
		{ 0x04, 0x48 }, { 0x05, 0x0f }, { 0x06, 0xa8 },
	};

	mock_queue_i2c(&mock, reads, sizeof(reads));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);
	CHECK(rtlsdr_usb_set_sample_rate(&usb, 2400000, NULL) == 0);

	base = count_out(&mock);
	CHECK(rtlsdr_usb_tune(&usb, 557142857, 197) == 0);
	CHECK(usb.freq_hz == 557142857 && usb.gain_tenth_db == 197);

	/* リピーター開、VHF トラック、フィルタ、PLL、0x11、VCO 校正の順 */
	{
		unsigned int i, out = 0, found = 0;
		static const struct expected_out tune_head[] = {
			{ 0x0120, 0x0011, 1, { 0x18 } },
			{ 0x00c6, 0x0610, 1, { 0x1d } },
			{ 0x00c6, 0x0610, 2, { 0x1d, 0x1c } },
			{ 0x00c6, 0x0610, 1, { 0x07 } },
			{ 0x00c6, 0x0610, 2, { 0x07, 0x2a } },
			{ 0x00c6, 0x0610, 1, { 0x14 } },
			{ 0x00c6, 0x0610, 2, { 0x14, 0x50 } },
		};
		for (i = 0; i < mock.log_count; i++) {
			if (mock.log[i].dir != 0)
				continue;
			if (out++ < base)
				continue;
			if (found >= sizeof(tune_head) / sizeof(tune_head[0]))
				break;
			CHECK(mock.log[i].w_value == tune_head[found].w_value &&
			      mock.log[i].w_index == tune_head[found].w_index &&
			      mock.log[i].len == tune_head[found].len &&
			      memcmp(mock.log[i].data, tune_head[found].data,
				     tune_head[found].len) == 0);
			found++;
		}
		CHECK(found == sizeof(tune_head) / sizeof(tune_head[0]));
	}

	/* PLL のレジスタ 1..6 は ch27 の計算値 (08 1c 12 48 0f a8) */
	CHECK(check_i2c_writes(&mock, base + 7, pll_writes,
			       sizeof(pll_writes) / sizeof(pll_writes[0])) == 0);

	/* VCO 校正の後、リピーター閉、利得モード、LNA 利得、リピーター閉の順 */
	{
		unsigned int i, out = 0, found = 0;
		static const struct expected_out tune_tail[] = {
			{ 0x00c6, 0x0610, 1, { 0x11 } },
			{ 0x00c6, 0x0610, 2, { 0x11, 0x00 } },
			{ 0x00c6, 0x0610, 2, { 0x0e, 0x80 } },
			{ 0x00c6, 0x0610, 2, { 0x0e, 0x00 } },
			{ 0x00c6, 0x0610, 2, { 0x0e, 0x00 } },
			{ 0x00c6, 0x0610, 1, { 0x0e } },
			{ 0x0120, 0x0011, 1, { 0x10 } },
			{ 0x0120, 0x0011, 1, { 0x18 } },
			{ 0x00c6, 0x0610, 1, { 0x0d } },
			{ 0x00c6, 0x0610, 2, { 0x0d, 0x09 } },
			{ 0x00c6, 0x0610, 2, { 0x13, 0x0a } },
			{ 0x0120, 0x0011, 1, { 0x10 } },
			{ 0x0120, 0x0011, 1, { 0x18 } },
			{ 0x00c6, 0x0610, 1, { 0x14 } },
			{ 0x00c6, 0x0610, 2, { 0x14, 0x50 } },
			{ 0x0120, 0x0011, 1, { 0x10 } },
		};
		for (i = 0; i < mock.log_count; i++) {
			if (mock.log[i].dir != 0)
				continue;
			if (out++ < base + 7 + 6)
				continue;
			if (found >= sizeof(tune_tail) / sizeof(tune_tail[0]))
				break;
			CHECK(mock.log[i].w_value == tune_tail[found].w_value &&
			      mock.log[i].w_index == tune_tail[found].w_index &&
			      mock.log[i].len == tune_tail[found].len &&
			      memcmp(mock.log[i].data, tune_tail[found].data,
				     tune_tail[found].len) == 0);
			found++;
		}
		CHECK(found == sizeof(tune_tail) / sizeof(tune_tail[0]));
	}
	return 0;
}

static int test_open_fc0012(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	rtlsdr_u8 probe[] = { 0xa1 };
	rtlsdr_u8 sysb[] = { 0x00, 0x00 };
	unsigned int i, out = 0, found = 0;
	rtlsdr_u8 writes[0x15][2];

	mock_queue_i2c(&mock, probe, sizeof(probe));
	mock_queue_sysb(&mock, sysb, sizeof(sysb));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);
	CHECK(usb.tuner == RTLSDR_TUNER_FC0012);

	/* FC0012 の初期化列は、検出直後の GPIO 6 の出力設定の後に入る。
	 * ベースバンド 44 + リピーター開 + 検出読み + GPIO 2 転送 +
	 * リピーター閉 + リピーター開の後。 */
	for (i = 0; i < 0x15; i++) {
		writes[i][0] = (rtlsdr_u8)(i + 1);
		writes[i][1] = fc0012_init_regs[i];
	}
	for (i = 0; i < mock.log_count; i++) {
		if (mock.log[i].dir != 0)
			continue;
		if (out++ < 50)
			continue;
		if (found >= 0x15)
			break;
		CHECK(mock.log[i].w_value == 0x00c6 &&
		      mock.log[i].w_index == 0x0610 &&
		      mock.log[i].len == 2 &&
		      mock.log[i].data[0] == writes[found][0] &&
		      mock.log[i].data[1] == writes[found][1]);
		found++;
	}
	CHECK(found == 0x15);
	CHECK(count_out(&mock) == 72);
	CHECK(count_in(&mock) == 46);
	return 0;
}

static int test_tune_fc0012(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	/*
	 * I2C 読み取りの列: 検出 (0xa1)、VCO 校正の 0x0e、利得の 0x13。
	 * FC0012 の選局には VHF の手順と 0x11 の操作がない。
	 */
	rtlsdr_u8 reads[] = { 0xa1, 0x20, 0x00 };
	rtlsdr_u8 sysb[] = { 0x00, 0x00 };
	unsigned int base;
	static const rtlsdr_u8 pll_writes[][2] = {
		{ 0x01, 0x08 }, { 0x02, 0x1c }, { 0x03, 0x12 },
		{ 0x04, 0x48 }, { 0x05, 0x0f }, { 0x06, 0xa8 },
	};

	mock_queue_i2c(&mock, reads, sizeof(reads));
	mock_queue_sysb(&mock, sysb, sizeof(sysb));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);
	base = count_out(&mock);
	CHECK(rtlsdr_usb_tune(&usb, 557142857, 179) == 0);
	CHECK(usb.freq_hz == 557142857 && usb.gain_tenth_db == 179);

	/* リピーター開、PLL、VCO 校正、リピーター閉、利得、リピーター閉の順 */
	{
		unsigned int i, out = 0, found = 0;
		static const struct expected_out tune_tail[] = {
			{ 0x0120, 0x0011, 1, { 0x18 } },
			{ 0x00c6, 0x0610, 2, { 0x01, 0x08 } },
			{ 0x00c6, 0x0610, 2, { 0x02, 0x1c } },
			{ 0x00c6, 0x0610, 2, { 0x03, 0x12 } },
			{ 0x00c6, 0x0610, 2, { 0x04, 0x48 } },
			{ 0x00c6, 0x0610, 2, { 0x05, 0x0f } },
			{ 0x00c6, 0x0610, 2, { 0x06, 0xa8 } },
			{ 0x00c6, 0x0610, 2, { 0x0e, 0x80 } },
			{ 0x00c6, 0x0610, 2, { 0x0e, 0x00 } },
			{ 0x00c6, 0x0610, 2, { 0x0e, 0x00 } },
			{ 0x00c6, 0x0610, 1, { 0x0e } },
			{ 0x0120, 0x0011, 1, { 0x10 } },
			{ 0x0120, 0x0011, 1, { 0x18 } },
			{ 0x00c6, 0x0610, 1, { 0x13 } },
			{ 0x00c6, 0x0610, 2, { 0x13, 0x17 } },
			{ 0x0120, 0x0011, 1, { 0x10 } },
		};
		for (i = 0; i < mock.log_count; i++) {
			if (mock.log[i].dir != 0)
				continue;
			if (out++ < base)
				continue;
			if (found >= sizeof(tune_tail) / sizeof(tune_tail[0]))
				break;
			CHECK(mock.log[i].w_value == tune_tail[found].w_value &&
			      mock.log[i].w_index == tune_tail[found].w_index &&
			      mock.log[i].len == tune_tail[found].len &&
			      memcmp(mock.log[i].data, tune_tail[found].data,
				     tune_tail[found].len) == 0);
			found++;
		}
		CHECK(found == sizeof(tune_tail) / sizeof(tune_tail[0]));
	}
	CHECK(check_i2c_writes(&mock, base + 1, pll_writes,
			       sizeof(pll_writes) / sizeof(pll_writes[0])) == 0);

	/* 利得の段差: 71 は 0x08、-50 は 0x02 になる */
	base = count_out(&mock);
	CHECK(rtlsdr_usb_set_gain(&usb, 71) == 0);
	{
		unsigned int i, out = 0, found = 0;
		static const struct expected_out gain71[] = {
			{ 0x0120, 0x0011, 1, { 0x18 } },
			{ 0x00c6, 0x0610, 1, { 0x13 } },
			{ 0x00c6, 0x0610, 2, { 0x13, 0x08 } },
			{ 0x0120, 0x0011, 1, { 0x10 } },
		};
		/* 読み取りの応答は 0x00 のまま (待ち行列が尽きたため) */
		for (i = 0; i < mock.log_count; i++) {
			if (mock.log[i].dir != 0)
				continue;
			if (out++ < base)
				continue;
			if (found >= sizeof(gain71) / sizeof(gain71[0]))
				break;
			CHECK(mock.log[i].w_value == gain71[found].w_value &&
			      mock.log[i].w_index == gain71[found].w_index &&
			      mock.log[i].len == gain71[found].len &&
			      memcmp(mock.log[i].data, gain71[found].data,
				     gain71[found].len) == 0);
			found++;
		}
		CHECK(found == sizeof(gain71) / sizeof(gain71[0]));
	}
	return 0;
}

static int test_probe_retry(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	/*
	 * 検出の 1 回目は 0x00 (不明)、GPIO 4 のリセット後に 0xa1 を返す。
	 * SYSB の読み取りは GPD、GPOE、GPO、GPO、GPD、GPOE の順で、
	 * 0xff、0x00、0xff、0xff、0xff、0x00 を返す。
	 */
	rtlsdr_u8 reads[] = { 0x00, 0xa1 };
	rtlsdr_u8 sysb[] = { 0xff, 0x00, 0xff, 0xff, 0xff, 0x00 };
	unsigned int i, out = 0, found = 0;
	static const struct expected_out gpio_writes[] = {
		{ 0x3004, 0x0210, 1, { 0xef } },
		{ 0x3003, 0x0210, 1, { 0x10 } },
		{ 0x3001, 0x0210, 1, { 0xff } },
		{ 0x3001, 0x0210, 1, { 0xef } },
		{ 0x3004, 0x0210, 1, { 0xbf } },
		{ 0x3003, 0x0210, 1, { 0x40 } },
	};

	mock_queue_i2c(&mock, reads, sizeof(reads));
	mock_queue_sysb(&mock, sysb, sizeof(sysb));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);
	CHECK(usb.tuner == RTLSDR_TUNER_FC0012);

	/*
	 * GPIO の書き込みは、2 回目の検出の書き込みを挟んで並ぶ。ベース
	 * バンドの後の SYSB 書き込み (w_index 0x0210) だけを拾うと、6 転送
	 * が順に並ぶ。
	 */
	for (i = 0; i < mock.log_count; i++) {
		if (mock.log[i].dir != 0)
			continue;
		if (out++ < 44)
			continue;
		if (mock.log[i].w_index != 0x0210)
			continue;
		if (found >= sizeof(gpio_writes) / sizeof(gpio_writes[0]))
			break;
		CHECK(mock.log[i].w_value == gpio_writes[found].w_value &&
		      mock.log[i].len == gpio_writes[found].len &&
		      memcmp(mock.log[i].data, gpio_writes[found].data,
			     gpio_writes[found].len) == 0);
		found++;
	}
	CHECK(found == sizeof(gpio_writes) / sizeof(gpio_writes[0]));
	CHECK(count_out(&mock) == 77);
	CHECK(count_in(&mock) == 51);
	return 0;
}

static int test_probe_unknown(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	rtlsdr_u8 reads[] = { 0x00, 0x00 };
	rtlsdr_u8 sysb[] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };

	mock_queue_i2c(&mock, reads, sizeof(reads));
	mock_queue_sysb(&mock, sysb, sizeof(sysb));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == -ENODEV);
	CHECK(usb.tuner == RTLSDR_TUNER_UNKNOWN);
	return 0;
}

static int test_tune_failure_closes_repeater(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	rtlsdr_u8 reads[] = { 0xa3, 0x00, 0x2a, 0x50, 0x00, 0x20, 0x01, 0x50 };
	unsigned int base_calls, i;

	mock_queue_i2c(&mock, reads, sizeof(reads));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);
	CHECK(rtlsdr_usb_set_sample_rate(&usb, 2400000, NULL) == 0);

	/*
	 * 選局の 14 回目の制御転送 (PLL レジスタ 3 の書き込み) で失敗させる。
	 * 数え方: リピーター開 (1)、空読み (2)、0x1d 読み書き (3、4、5)、
	 * 0x07 読み書き (6、7、8)、0x14 読み書き (9、10、11)、PLL 1 (12)、
	 * PLL 2 (13)、PLL 3 (14)。
	 */
	base_calls = mock.calls;
	mock.fail_call = base_calls + 14;
	CHECK(rtlsdr_usb_tune(&usb, 557142857, 197) == -EIO);
	CHECK(usb.freq_hz == 0);
	mock.fail_call = 0;

	/* 失敗の後もリピーターは閉じている (最後の OUT が 0x10 の書き込み) */
	{
		unsigned int out = 0;
		struct mock_transfer last_out = { 0 };
		for (i = 0; i < mock.log_count; i++) {
			if (mock.log[i].dir != 0)
				continue;
			out++;
			last_out = mock.log[i];
		}
		CHECK(out > 0);
		CHECK(last_out.w_value == 0x0120 &&
		      last_out.w_index == 0x0011 &&
		      last_out.len == 1 && last_out.data[0] == 0x10);
	}
	return 0;
}

static int test_deadline(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	unsigned int calls;

	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	mock.now_ms = 10;
	rtlsdr_usb_set_deadline(&usb, 10);
	calls = mock.calls;
	CHECK(rtlsdr_usb_open(&usb) == -ETIMEDOUT);
	CHECK(mock.calls == calls);
	rtlsdr_usb_set_deadline(&usb, ~(rtlsdr_u64)0);
	return 0;
}

static int test_read_iq(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	rtlsdr_u8 buf[1024];
	size_t actual = 0;
	unsigned int i;

	for (i = 0; i < sizeof(mock.bulk_data); i++)
		mock.bulk_data[i] = (rtlsdr_u8)i;
	mock.bulk_size = 512;
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_read_iq(&usb, buf, 512, &actual, 100) == 0);
	CHECK(actual == 512 && usb.iq_bytes == 512 && usb.iq_reads == 1);
	CHECK(memcmp(buf, mock.bulk_data, 512) == 0);

	mock.bulk_result = -ETIMEDOUT;
	CHECK(rtlsdr_usb_read_iq(&usb, buf, sizeof(buf), &actual, 100) ==
	      -ETIMEDOUT);
	CHECK(actual == 0 && usb.iq_timeouts == 1 && usb.iq_reads == 2);

	mock.bulk_result = 0;
	mock.bulk_size = 100;
	CHECK(rtlsdr_usb_read_iq(&usb, buf, sizeof(buf), &actual, 100) == 0);
	CHECK(actual == 100 && usb.iq_short_reads == 1 &&
	      usb.iq_bytes == 612);

	mock.bulk_result = -EIO;
	CHECK(rtlsdr_usb_read_iq(&usb, buf, sizeof(buf), &actual, 100) == -EIO);
	CHECK(usb.iq_errors == 1 && usb.iq_reads == 4);
	CHECK(rtlsdr_usb_read_iq(&usb, NULL, sizeof(buf), &actual, 100) ==
	      -EINVAL);
	CHECK(rtlsdr_usb_read_iq(NULL, buf, sizeof(buf), &actual, 100) ==
	      -EINVAL);

	/* 統計のリセットは数えだけを 0 へ戻し、読み出しは続く。 */
	rtlsdr_usb_reset_stats(&usb);
	CHECK(usb.iq_bytes == 0 && usb.iq_reads == 0 && usb.iq_errors == 0 &&
	      usb.iq_timeouts == 0 && usb.iq_short_reads == 0);
	rtlsdr_usb_reset_stats(NULL);
	mock.bulk_result = 0;
	mock.bulk_size = 512;
	CHECK(rtlsdr_usb_read_iq(&usb, buf, 512, &actual, 100) == 0);
	CHECK(actual == 512 && usb.iq_bytes == 512 && usb.iq_reads == 1);
	return 0;
}

static int test_gains(void)
{
	const int *gains = NULL;

	CHECK(rtlsdr_usb_get_tuner_gains(RTLSDR_TUNER_FC0013, &gains) == 23);
	CHECK(gains[0] == -99 && gains[22] == 197);
	CHECK(rtlsdr_usb_get_tuner_gains(RTLSDR_TUNER_FC0012, &gains) == 5);
	CHECK(gains[0] == -99 && gains[1] == -40 && gains[2] == 71 &&
	      gains[3] == 179 && gains[4] == 192);
	CHECK(rtlsdr_usb_get_tuner_gains(RTLSDR_TUNER_UNKNOWN, &gains) ==
	      -ENODEV);
	CHECK(rtlsdr_usb_get_tuner_gains(RTLSDR_TUNER_FC0013, NULL) == -EINVAL);
	return 0;
}

static int test_close(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	rtlsdr_u8 probe[] = { 0xa3 };
	unsigned int out = 0, i;
	struct mock_transfer last_out = { 0 };

	mock_queue_i2c(&mock, probe, sizeof(probe));
	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_open(&usb) == 0);
	CHECK(rtlsdr_usb_close(&usb) == 0);
	CHECK(usb.tuner == RTLSDR_TUNER_UNKNOWN && usb.freq_hz == 0);
	for (i = 0; i < mock.log_count; i++) {
		if (mock.log[i].dir != 0)
			continue;
		out++;
		last_out = mock.log[i];
	}
	CHECK(out > 0);
	CHECK(last_out.w_value == 0x3000 &&
	      last_out.w_index == 0x0210 && last_out.len == 1 &&
	      last_out.data[0] == 0x20);
	return 0;
}

static int test_reset_buffer(void)
{
	struct rtlsdr_mock mock = { 0 };
	struct rtlsdr_usb usb;
	static const struct expected_out expected[] = {
		{ 0x2148, 0x0110, 2, { 0x10, 0x02 } },
		{ 0x2148, 0x0110, 2, { 0x00, 0x00 } },
	};

	CHECK(rtlsdr_usb_init(&usb, &mock_ops, &mock, 300) == 0);
	CHECK(rtlsdr_usb_reset_buffer(&usb) == 0);
	CHECK(check_out_log(&mock, expected,
			     sizeof(expected) / sizeof(expected[0])) == 0);
	CHECK(rtlsdr_usb_reset_buffer(NULL) == -EINVAL);
	return 0;
}

int main(void)
{
	CHECK(test_init_validation() == 0);
	CHECK(test_open_fc0013() == 0);
	CHECK(test_sample_rate() == 0);
	CHECK(test_tune_fc0013() == 0);
	CHECK(test_open_fc0012() == 0);
	CHECK(test_tune_fc0012() == 0);
	CHECK(test_probe_retry() == 0);
	CHECK(test_probe_unknown() == 0);
	CHECK(test_tune_failure_closes_repeater() == 0);
	CHECK(test_deadline() == 0);
	CHECK(test_read_iq() == 0);
	CHECK(test_reset_buffer() == 0);
	CHECK(test_gains() == 0);
	CHECK(test_close() == 0);
	return 0;
}
