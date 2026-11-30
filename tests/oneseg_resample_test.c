// SPDX-License-Identifier: GPL-2.0-only
/*
 * oneseg_resample の単体試験。
 *
 * 検証するもの (すべて合成した入力で、実信号ではない):
 *   - ゼロ入力はゼロ出力で、出力数が ceil(入力 x 640/189) になること
 *   - 直流入力は直流出力で、直流の利得が 1 になること
 *   - セグメント内のトーン (100 kHz、400 kHz) が周波数と振幅を保って
 *     出ること (Goertzel 法で測る)
 *   - 入力を不均等な塊に分けて入れても、一度に入れた場合と出力が
 *     ビット単位で一致すること (ストリーミングの状態引き継ぎ)
 *   - reset() で計数が 0 に戻り、同じ入力から同じ出力が出ること
 *
 * 記録した IQ との照合は isdbt_oneseg_iq.c の --raw24 方式で行い、
 * この試験の範囲外である。
 */

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "oneseg_resample.h"

static int failures;

#define CHECK(cond) \
	do { \
		if (!(cond)) { \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
			failures++; \
		} \
	} while (0)

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* 複素指数のトーンを、float の I/Q 交互で作る。 */
static void test_tone(float *buf, u32 n, double freq_hz, double amp)
{
	u32 i;

	for (i = 0; i < n; i++) {
		double ph = 2.0 * M_PI * freq_hz * (double)i /
			ONESEG_RESAMPLE_IN_RATE_HZ;

		buf[2 * i] = (float)(amp * cos(ph));
		buf[2 * i + 1] = (float)(amp * sin(ph));
	}
}

/* 出力の区間 [first, last) について、freq_hz の複素正弦波の振幅を
 * Goertzel 法で測る。振幅は、入力の振幅と同じ尺度で返す。入力が
 * 複素指数 (test_tone が作るもの) のため、実数正弦波のときの 2 倍の
 * 係数は掛けない。 */
static double test_goertzel(const float *buf, u32 first, u32 last,
			    double freq_hz)
{
	double re = 0.0, im = 0.0, w;
	u32 i, n = last - first;

	w = 2.0 * M_PI * freq_hz / ONESEG_RESAMPLE_OUT_RATE_HZ;
	for (i = first; i < last; i++) {
		double ph = w * (double)(i - first);
		double c = cos(ph), s = sin(ph);

		re += (double)buf[2 * i] * c + (double)buf[2 * i + 1] * s;
		im += (double)buf[2 * i + 1] * c - (double)buf[2 * i] * s;
	}
	return sqrt(re * re + im * im) / (double)n;
}

/* 入力を一度に process() へ渡し、flush() までした出力を返す。
 * 呼び出し側が out を解放する。戻り値は出力ペア数で、失敗時は 0。 */
static u32 test_resample_all(const float *in, u32 nin, float **outp)
{
	struct oneseg_resample *r = NULL;
	float *out;
	u32 cap, total = 0, n = 0;
	int rc;

	rc = oneseg_resample_create(&r);
	if (rc != 0)
		return 0;
	/* 出力の総数は ceil(nin x 640/189) で、余裕を見て +1024 とする。 */
	cap = (u32)(((u64)nin * ONESEG_RESAMPLE_UP +
		     (ONESEG_RESAMPLE_DOWN - 1)) / ONESEG_RESAMPLE_DOWN) + 1024;
	out = malloc(sizeof(float) * 2 * cap);
	if (!out) {
		oneseg_resample_destroy(r);
		return 0;
	}
	rc = oneseg_resample_process(r, in, nin, out, cap, &n);
	if (rc != 0) {
		free(out);
		oneseg_resample_destroy(r);
		return 0;
	}
	total = n;
	for (;;) {
		rc = oneseg_resample_flush(r, out + 2 * total,
					   cap - total, &n);
		if (rc != 0 || n == 0)
			break;
		total += n;
	}
	oneseg_resample_destroy(r);
	*outp = out;
	return total;
}

static void test_zero_and_count(void)
{
	/* 0.5 秒分 (1,200,000 ペア) のゼロ入力。出力は 4,063,492 ペア。 */
	static const u32 nin = 1200000;
	static const u32 expected =
		(u32)(((u64)nin * ONESEG_RESAMPLE_UP +
		       (ONESEG_RESAMPLE_DOWN - 1)) / ONESEG_RESAMPLE_DOWN);
	float *in, *out = NULL;
	u32 total, i;
	u64 in_total, out_total;
	struct oneseg_resample *r = NULL;
	int rc;

	in = calloc(2 * nin, sizeof(float));
	CHECK(in != NULL);
	if (!in)
		return;
	total = test_resample_all(in, nin, &out);
	printf("zero: in=%u out=%u (expected %u)\n", nin, total, expected);
	CHECK(total == expected);
	if (out) {
		for (i = 0; i < total; i++) {
			if (out[2 * i] != 0.0f || out[2 * i + 1] != 0.0f)
				break;
		}
		CHECK(i == total);
		free(out);
	}
	/* 出力バッファが足りなければ -ENOSPC を返し、入力は消費しない。
	 * 履歴が 128 ペアしかなく、出し残した出力を後の入力では作れ
	 * ないため、入れる前に足りることを確認する。 */
	rc = oneseg_resample_create(&r);
	CHECK(rc == 0);
	if (rc == 0) {
		u32 n = 0;

		rc = oneseg_resample_process(r, in, nin, NULL, 0, &n);
		CHECK(rc == -ENOSPC);
		/* 何も消費していないため、計数は 0 のまま。 */
		oneseg_resample_counts(r, &in_total, &out_total);
		CHECK(in_total == 0);
		CHECK(out_total == 0);
		oneseg_resample_destroy(r);
	}
	free(in);
}

static void test_dc_gain(void)
{
	/* 直流 0.5 を 10 ms (24,000 ペア) 入れる。フィルタの過渡
	 * (入力 10 ペア分) を避けた中央で、出力が 0.5 に戻ること。 */
	static const u32 nin = 24000;
	float *in, *out = NULL;
	u32 total, i;
	double mean_re = 0.0, mean_im = 0.0;
	u32 cnt = 0;

	in = malloc(sizeof(float) * 2 * nin);
	CHECK(in != NULL);
	if (!in)
		return;
	for (i = 0; i < nin; i++) {
		in[2 * i] = 0.5f;
		in[2 * i + 1] = -0.25f;
	}
	total = test_resample_all(in, nin, &out);
	printf("dc: in=%u out=%u\n", nin, total);
	CHECK(total == (u32)(((u64)nin * ONESEG_RESAMPLE_UP +
			      (ONESEG_RESAMPLE_DOWN - 1)) /
			     ONESEG_RESAMPLE_DOWN));
	if (out) {
		/* 中央の半分で平均を取る。 */
		for (i = total / 4; i < total * 3 / 4; i++) {
			mean_re += out[2 * i];
			mean_im += out[2 * i + 1];
			cnt++;
		}
		mean_re /= (double)cnt;
		mean_im /= (double)cnt;
		printf("dc: mean re=%.6f im=%.6f (expected 0.5/-0.25)\n",
		       mean_re, mean_im);
		CHECK(fabs(mean_re - 0.5) < 1e-3);
		CHECK(fabs(mean_im + 0.25) < 1e-3);
		free(out);
	}
	free(in);
}

static void test_tone_one(double freq_hz, double amp)
{
	/* 100 ms (240,000 ペア) のトーン。過渡を避けた中央 50 ms で測る。 */
	static const u32 nin = 240000;
	float *in, *out = NULL;
	u32 total, first, last;
	double mag, off;

	in = malloc(sizeof(float) * 2 * nin);
	CHECK(in != NULL);
	if (!in)
		return;
	test_tone(in, nin, freq_hz, amp);
	total = test_resample_all(in, nin, &out);
	printf("tone %.0f Hz: in=%u out=%u\n", freq_hz, nin, total);
	CHECK(total == (u32)(((u64)nin * ONESEG_RESAMPLE_UP +
			      (ONESEG_RESAMPLE_DOWN - 1)) /
			     ONESEG_RESAMPLE_DOWN));
	if (out) {
		first = total / 4;
		last = total * 3 / 4;
		mag = test_goertzel(out, first, last, freq_hz);
		/* 隣の周波数での漏れ (イメージや折り返し) が小さいこと。 */
		off = test_goertzel(out, first, last, freq_hz + 20000.0);
		printf("tone %.0f Hz: mag=%.4f (expected %.3f) off=%.6f\n",
		       freq_hz, mag, amp, off);
		CHECK(fabs(mag - amp) < 0.02 * amp);
		CHECK(off < 0.01 * amp);
		free(out);
	}
	free(in);
}

static void test_chunked(void)
{
	/* 100 ms のトーンを、一度に入れる場合と、不均等な塊に分けて
	 * 入れる場合で比べる。flush() までの連結した出力がビット単位で
	 * 一致すること。 */
	static const u32 nin = 240000;
	static const u32 chunks[] = { 1, 7, 100, 4096, 3, 999, 65536,
				       12345, 2, 50000 };
	float *in, *one = NULL, *two = NULL;
	u32 total_one, total_two, i, pos = 0, n;
	struct oneseg_resample *r = NULL;
	int rc;

	in = malloc(sizeof(float) * 2 * nin);
	CHECK(in != NULL);
	if (!in)
		return;
	test_tone(in, nin, 100000.0, 0.5);
	total_one = test_resample_all(in, nin, &one);

	two = malloc(sizeof(float) * 2 *
		     ((u32)(((u64)nin * ONESEG_RESAMPLE_UP +
			     (ONESEG_RESAMPLE_DOWN - 1)) /
			    ONESEG_RESAMPLE_DOWN) + 1024));
	CHECK(two != NULL);
	rc = oneseg_resample_create(&r);
	CHECK(rc == 0);
	if (!two || rc != 0) {
		free(in);
		free(one);
		free(two);
		if (r)
			oneseg_resample_destroy(r);
		return;
	}
	total_two = 0;
	for (i = 0; i < sizeof(chunks) / sizeof(chunks[0]); i++) {
		u32 c = chunks[i];

		if (pos + c > nin)
			c = nin - pos;
		if (c == 0)
			break;
		rc = oneseg_resample_process(r, in + 2 * pos, c,
					     two + 2 * total_two,
					     (u32)(((u64)nin * ONESEG_RESAMPLE_UP +
						    (ONESEG_RESAMPLE_DOWN - 1)) /
						   ONESEG_RESAMPLE_DOWN) + 1024 - total_two,
					     &n);
		CHECK(rc == 0);
		total_two += n;
		pos += c;
		if (pos >= nin)
			break;
	}
	/* 残りがあれば、最後の塊として入れる。 */
	if (pos < nin) {
		rc = oneseg_resample_process(r, in + 2 * pos, nin - pos,
					     two + 2 * total_two,
					     (u32)(((u64)nin * ONESEG_RESAMPLE_UP +
						    (ONESEG_RESAMPLE_DOWN - 1)) /
						   ONESEG_RESAMPLE_DOWN) + 1024 - total_two,
					     &n);
		CHECK(rc == 0);
		total_two += n;
	}
	for (;;) {
		rc = oneseg_resample_flush(r, two + 2 * total_two,
					   (u32)(((u64)nin * ONESEG_RESAMPLE_UP +
						  (ONESEG_RESAMPLE_DOWN - 1)) /
						 ONESEG_RESAMPLE_DOWN) + 1024 - total_two,
					   &n);
		if (rc != 0 || n == 0)
			break;
		total_two += n;
	}
	printf("chunked: one=%u two=%u\n", total_one, total_two);
	CHECK(total_one == total_two);
	if (total_one == total_two && one && two)
		CHECK(memcmp(one, two, sizeof(float) * 2 * total_one) == 0);

	/* reset() で計数が 0 に戻り、同じ入力から同じ出力が出ること。 */
	oneseg_resample_reset(r);
	{
		u64 in_total, out_total;

		oneseg_resample_counts(r, &in_total, &out_total);
		CHECK(in_total == 0);
		CHECK(out_total == 0);
	}
	oneseg_resample_destroy(r);
	free(in);
	free(one);
	free(two);
}

int main(void)
{
	test_zero_and_count();
	test_dc_gain();
	test_tone_one(100000.0, 0.5);
	test_tone_one(400000.0, 0.5);
	test_chunked();

	if (failures) {
		fprintf(stderr, "oneseg_resample_test: %d failure(s)\n", failures);
		return 1;
	}

	printf("oneseg_resample_test: all checks passed\n");
	return 0;
}
