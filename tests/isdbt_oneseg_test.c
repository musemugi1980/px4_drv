// SPDX-License-Identifier: GPL-2.0-only
/*
 * isdbt_oneseg の単体試験。
 *
 * 検証するもの (すべて合成した入力で、実信号ではない):
 *   - FFT が naive DFT と一致すること (8192 点、float の誤差範囲で)
 *   - CP 相関が合成 OFDM シンボルの先頭を見つけること
 *   - TMCC の DBPSK 収集と 204 ビットのパース (層 A の値を含む)
 *   - SP によるチャンネル推定と等化 (既知のチャンネルを回復できること)
 *   - SP の位相傾きからのタイミング誤差の推定 (既知の窓のずれが戻ること)
 *   - 復調器の端から端の動作 (合成シンボル列から TMCC_SYNC になること)
 *   - SP 位相の探索 (送信側のシンボル位相がずれていてもロックすること)
 *   - 周波数ランダマイジングの表が 0..383 の置換で、AC1/TMCC/SP が
 *     重ならないこと
 *   - Viterbi の往復 (畳み込み符号化 + パンクチャした符号化ビットを
 *     復号して元の情報ビットへ戻ること) と、誤り訂正
 *   - RS(204,188) の往復 (符号化して 8 バイトまでの誤りを訂正すること)
 *   - データ経路の端から端の往復 (試験用の送信側符号器で作った合成
 *     シンボル列から、TS パケットがバイト単位で一致して出ること)
 *   - 途中からの開始 (フレームの途中から入れても、完全なフレームから
 *     TS が出ること)
 *   - TMCC のフライホイール (ロック後に TMCC が読めなくなっても、短い
 *     途切れは取り直さずに乗り越え、長い途切れでは取り直して再ロック
 *     すること)
 *   - 周波数オフセットの補正 (CP 相関の位相からの推定と、オフセット付きの
 *     合成シンボル列からの端から端の往復)
 *
 * 記録した IQ はないため、実信号でのロックはこの試験の範囲外である。
 * SP の位置・参照値、TMCC の位相基準は、isdbt_oneseg.h の仮定と同じ
 * 生成規則で合成しており、規格との一致そのものは検証していない。
 * 記録した IQ との照合が段階 1 の残りの作業である。
 */

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "isdbt_oneseg.h"

static int failures;

#define CHECK(cond) \
	do { \
		if (!(cond)) { \
			fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
			failures++; \
		} \
	} while (0)

/* 決定的な擬似乱数 (テストの再現のため、rand() は使わない)。 */
static u32 test_rng_state = 0x12345678u;

static double test_rand(void)
{
	test_rng_state = test_rng_state * 1664525u + 1013904223u;
	return (double)((test_rng_state >> 8) & 0xffffffu) / 16777216.0;
}

static float test_randf(void)
{
	return (float)(test_rand() * 2.0 - 1.0);
}

/* ------------------------------------------------------------------ */
/* FFT                                                                */
/* ------------------------------------------------------------------ */

static void naive_dft(const double *re_in, const double *im_in, u32 n, double *re_out,
		      double *im_out)
{
	u32 k, nn;

	for (k = 0; k < n; k++) {
		double wr = 1.0, wi = 0.0;
		double wpr = cos(-2.0 * 3.14159265358979323846 / (double)n * (double)k);
		double wpi = sin(-2.0 * 3.14159265358979323846 / (double)n * (double)k);
		double sr = 0.0, si = 0.0;

		for (nn = 0; nn < n; nn++) {
			sr += re_in[nn] * wr - im_in[nn] * wi;
			si += re_in[nn] * wi + im_in[nn] * wr;
			{
				double t = wr;
				wr = wr * wpr - wi * wpi;
				wi = t * wpi + wi * wpr;
			}
		}
		re_out[k] = sr;
		im_out[k] = si;
	}
}

static double max_fft_error;

static void test_fft_vs_dft(void)
{
	static struct isdbt_oneseg_cplx x[8192];
	static double re_in[8192], im_in[8192], re_ref[8192], im_ref[8192];
	u32 i;
	double max_ref = 0.0, max_err = 0.0;

	for (i = 0; i < 8192; i++) {
		re_in[i] = test_randf();
		im_in[i] = test_randf();
		x[i].re = (float)re_in[i];
		x[i].im = (float)im_in[i];
	}
	naive_dft(re_in, im_in, 8192, re_ref, im_ref);
	CHECK(isdbt_oneseg_fft(x, 8192, false) == 0);
	for (i = 0; i < 8192; i++) {
		double dr = (double)x[i].re - re_ref[i];
		double di = (double)x[i].im - im_ref[i];
		double err = sqrt(dr * dr + di * di);
		double mag = sqrt(re_ref[i] * re_ref[i] + im_ref[i] * im_ref[i]);

		if (err > max_err)
			max_err = err;
		if (mag > max_ref)
			max_ref = mag;
	}
	max_fft_error = (max_ref > 0.0) ? max_err / max_ref : max_err;
	printf("fft vs naive dft: max relative error = %g\n", max_fft_error);
	CHECK(max_fft_error < 1e-3);
}

static void test_fft_small(void)
{
	/* インパルスの FFT はすべて 1。 */
	struct isdbt_oneseg_cplx x[8] = {};
	u32 i;

	x[0].re = 1.0f;
	CHECK(isdbt_oneseg_fft(x, 8, false) == 0);
	for (i = 0; i < 8; i++) {
		CHECK(fabsf(x[i].re - 1.0f) < 1e-6f);
		CHECK(fabsf(x[i].im) < 1e-6f);
	}

	/* 順方向と逆方向の往復で元に戻る。 */
	for (i = 0; i < 8; i++) {
		x[i].re = test_randf();
		x[i].im = test_randf();
	}
	{
		struct isdbt_oneseg_cplx orig[8];

		memcpy(orig, x, sizeof(orig));
		CHECK(isdbt_oneseg_fft(x, 8, false) == 0);
		CHECK(isdbt_oneseg_fft(x, 8, true) == 0);
		for (i = 0; i < 8; i++) {
			CHECK(fabsf(x[i].re - orig[i].re) < 1e-5f);
			CHECK(fabsf(x[i].im - orig[i].im) < 1e-5f);
		}
	}

	CHECK(isdbt_oneseg_fft(NULL, 8, false) == -EINVAL);
	CHECK(isdbt_oneseg_fft(x, 100, false) == -EINVAL);
	CHECK(isdbt_oneseg_fft(x, 1, false) == -EINVAL);
}

/* ------------------------------------------------------------------ */
/* PRBS                                                               */
/* ------------------------------------------------------------------ */

static void test_prbs(void)
{
	u16 state = 0x7ff;
	u32 i;
	/* 全ビット 1 からの最初の 5 出力は、帰還 b0 ^ b2 の手計算で 1,1,1,1,1。
	 * 遷移後の状態も同じ手計算で確かめる。 */
	static const u16 expected_states[5] = { 0x3ff, 0x1ff, 0x0ff, 0x07f, 0x03f };

	for (i = 0; i < 5; i++) {
		u8 out = isdbt_oneseg_prbs_step(&state);

		CHECK(out == 1);
		CHECK(state == expected_states[i]);
	}

	/* g(x) = x^11 + x^9 + 1 が原始多項式なら、周期は 2047 で初期状態へ戻る。 */
	state = 0x7ff;
	for (i = 0; i < 2047; i++)
		(void)isdbt_oneseg_prbs_step(&state);
	CHECK(state == 0x7ff);
	/* STD-B31 Table 3-16 の注記: 全ビット 1 から全帯域を連続生成すると、
	 * 各セグメントの先頭でそのセグメントの初期値になる。セグメント 0 は
	 * 6 セグメント分 (2592 キャリア) 後で、モード 3 の初期値は
	 * 00100001011 = 0x10b。帰還のタップが違うとここで合わない。 */
	state = 0x7ff;
	for (i = 0; i < 2592; i++)
		(void)isdbt_oneseg_prbs_step(&state);
	CHECK(state == 0x10b);
	CHECK(isdbt_oneseg_prbs_step(NULL) == 0);
}

/* ------------------------------------------------------------------ */
/* 時間デインタリーブの遅延の表                                         */
/* ------------------------------------------------------------------ */

static void test_time_deint_delay(void)
{
	u32 k;

	/* I=4 の代表値。送信側の遅延 I*((5*k) mod 96) と足すと 380 になる。 */
	CHECK(isdbt_oneseg_time_deint_delay(0, 4) == 380);
	CHECK(isdbt_oneseg_time_deint_delay(1, 4) == 360);
	CHECK(isdbt_oneseg_time_deint_delay(19, 4) == 0);
	CHECK(isdbt_oneseg_time_deint_delay(20, 4) == 364);
	CHECK(isdbt_oneseg_time_deint_delay(38, 4) == 4);
	CHECK(isdbt_oneseg_time_deint_delay(39, 4) == 368);
	CHECK(isdbt_oneseg_time_deint_delay(115, 4) == 0);
	CHECK(isdbt_oneseg_time_deint_delay(383, 4) == 4 * (95 - ((5 * 383) % 96)));
	/* 送信側と受信側の遅延の合計は、全キャリアで 95*I になる。 */
	for (k = 0; k < 384; k++) {
		u32 tx = 4 * ((5 * k) % 96);
		u32 rx = isdbt_oneseg_time_deint_delay(k, 4);

		CHECK(tx + rx == 380);
	}
	/* I=1 でも同じ形になる。 */
	CHECK(isdbt_oneseg_time_deint_delay(0, 1) == 95);
	CHECK(isdbt_oneseg_time_deint_delay(19, 1) == 0);
	CHECK(isdbt_oneseg_time_deint_delay(20, 1) == 91);
	/* I が 0 以下、または範囲外のキャリアは遅延 0。 */
	CHECK(isdbt_oneseg_time_deint_delay(0, 0) == 0);
	CHECK(isdbt_oneseg_time_deint_delay(0, -1) == 0);
	CHECK(isdbt_oneseg_time_deint_delay(384, 4) == 0);
}

/* ------------------------------------------------------------------ */
/* 合成シンボルの生成 (試験用)                                         */
/* ------------------------------------------------------------------ */

/* セグメント 0 の SP 36 個の参照値。isdbt_oneseg.c の生成規則と同じ手順で、
 * 試験側で独立に走査する。 */
static void test_sp_refs(u32 symbol_index, float *refs)
{
	u16 state = 0x7ff;
	u32 carrier, n = 0;

	for (carrier = 0; carrier <= 2592 + 431; carrier++) {
		u8 bit = isdbt_oneseg_prbs_step(&state);

		if (carrier >= 2592) {
			u32 seg = carrier - 2592;

			if (isdbt_oneseg_is_sp(seg, symbol_index))
				refs[n++] = (bit == 0) ? 1.0f : -1.0f;
		}
	}
	CHECK(n == 36);
}

/* 等化試験用の既知のチャンネル。ビンごとに滑らかに変化する。 */
static void test_channel(u32 bin, float *re, float *im)
{
	double ang = 2.0 * 3.14159265358979323846 * 3.0 * (double)bin / 8192.0;

	*re = (float)(1.0 + 0.1 * cos(ang));
	*im = (float)(0.1 * sin(ang));
}

static u32 test_bin(u32 channel_carrier)
{
	return (channel_carrier + 8192 - 2808) % 8192;
}

/* 1 シンボル分の周波数領域シンボル (8192 ビン) を作る。セグメント 0 のみ。
 * tmcc_phase[4] は現在の TMCC キャリアの位相。apply_channel が真なら、
 * test_channel() のチャンネルを掛ける。tx_seg にはチャンネルを掛ける前
 * のセグメント 0 の値 (等化の比較用) を返す。
 * data_qpsk が NULL でなければ、データキャリアにはその QPSK 値 (384 個、
 * セグメント順のスロット順) を使い、AC1 には (1,0) を置く。NULL なら、
 * データキャリアと AC1 には乱数 QPSK を置く (従来の合成試験用)。 */
static void make_freq_symbol(struct isdbt_oneseg_cplx *freq, u32 symbol_index,
			     const struct isdbt_oneseg_cplx *tmcc_phase, bool apply_channel,
			     struct isdbt_oneseg_cplx *tx_seg,
			     const struct isdbt_oneseg_cplx *data_qpsk)
{
	float refs[36];
	u32 k, sp_i = 0, data_i = 0;

	test_sp_refs(symbol_index, refs);
	for (k = 0; k < 8192; k++) {
		freq[k].re = 0.0f;
		freq[k].im = 0.0f;
	}
	for (k = 0; k < 432; k++) {
		u32 bin = test_bin(2592 + k);
		struct isdbt_oneseg_cplx v;
		bool is_ac1 = false;
		u32 a;

		for (a = 0; a < 8; a++) {
			if (k == isdbt_oneseg_ac1_carriers[a])
				is_ac1 = true;
		}
		if (isdbt_oneseg_is_sp(k, symbol_index)) {
			v.re = refs[sp_i++];
			v.im = 0.0f;
		} else if (k == isdbt_oneseg_tmcc_carriers[0] ||
			   k == isdbt_oneseg_tmcc_carriers[1] ||
			   k == isdbt_oneseg_tmcc_carriers[2] ||
			   k == isdbt_oneseg_tmcc_carriers[3]) {
			int ti = (k == isdbt_oneseg_tmcc_carriers[0]) ? 0 :
				 (k == isdbt_oneseg_tmcc_carriers[1]) ? 1 :
				 (k == isdbt_oneseg_tmcc_carriers[2]) ? 2 : 3;

			v = tmcc_phase[ti];
		} else if (is_ac1) {
			if (data_qpsk) {
				v.re = 1.0f;
				v.im = 0.0f;
			} else {
				v.re = (test_rand() < 0.5) ? 1.0f : -1.0f;
				v.im = (test_rand() < 0.5) ? 1.0f : -1.0f;
			}
		} else {
			/* データキャリア。 */
			if (data_qpsk) {
				v = data_qpsk[data_i];
			} else {
				v.re = (test_rand() < 0.5) ? 1.0f : -1.0f;
				v.im = (test_rand() < 0.5) ? 1.0f : -1.0f;
			}
			data_i++;
		}
		if (tx_seg)
			tx_seg[k] = v;
		if (apply_channel) {
			float hre, him;

			test_channel(bin, &hre, &him);
			{
				float re = v.re * hre - v.im * him;
				float im = v.re * him + v.im * hre;

				v.re = re;
				v.im = im;
			}
		}
		freq[bin] = v;
	}
	/* データキャリアは 384 個 (432 - SP 36 - TMCC 4 - AC1 8)。 */
	CHECK(data_i == 384);
}

/* 周波数シンボルから、CP 付きの時間シンボル (9216 標本) を作る。 */
static void make_time_symbol(struct isdbt_oneseg_cplx *time_out,
			     const struct isdbt_oneseg_cplx *freq)
{
	static struct isdbt_oneseg_cplx buf[8192];

	memcpy(buf, freq, sizeof(buf));
	CHECK(isdbt_oneseg_fft(buf, 8192, true) == 0);
	memcpy(time_out, buf + 8192 - 1024, sizeof(*time_out) * 1024);
	memcpy(time_out + 1024, buf, sizeof(*time_out) * 8192);
}

/* ------------------------------------------------------------------ */
/* CP タイミング                                                       */
/* ------------------------------------------------------------------ */

static void test_cp_timing(void)
{
	static struct isdbt_oneseg_cplx buf[3000 + 9216 + 2000];
	static struct isdbt_oneseg_cplx freq[8192];
	static struct isdbt_oneseg_cplx time_sym[9216];
	struct isdbt_oneseg_cplx tmcc_phase[4] = { { 1.0f, 0.0f }, { 1.0f, 0.0f },
						   { 1.0f, 0.0f }, { 1.0f, 0.0f } };
	u32 i, offset = 0;

	/* ランダムな前置き (合成シンボルと同程度の大きさにする)。 */
	for (i = 0; i < 3000; i++) {
		buf[i].re = test_randf() * 0.25f;
		buf[i].im = test_randf() * 0.25f;
	}
	/* 1 シンボル分。IFFT 出力は小さいため、100 倍して大きさを合わせる。 */
	make_freq_symbol(freq, 0, tmcc_phase, false, NULL, NULL);
	make_time_symbol(time_sym, freq);
	for (i = 0; i < 9216; i++) {
		buf[3000 + i].re = time_sym[i].re * 100.0f;
		buf[3000 + i].im = time_sym[i].im * 100.0f;
	}
	for (i = 0; i < 2000; i++) {
		buf[3000 + 9216 + i].re = test_randf() * 0.25f;
		buf[3000 + 9216 + i].im = test_randf() * 0.25f;
	}
	CHECK(isdbt_oneseg_cp_timing(buf, 3000 + 9216 + 2000, &offset) == 0);
	printf("cp timing: offset=%u (expected 3000)\n", offset);
	/* しきい値での検出は真の境界より数百標本ほど手前になるが、CP の
	 * 範囲内の巡回シフトであり、等化で吸収される。手前 512 標本まで許す。 */
	CHECK(offset >= 3000 - 512 && offset <= 3002);

	CHECK(isdbt_oneseg_cp_timing(buf, 9215, &offset) == -EINVAL);
	CHECK(isdbt_oneseg_cp_timing(NULL, 9216, &offset) == -EINVAL);
	CHECK(isdbt_oneseg_cp_timing(buf, 9216, NULL) == -EINVAL);
}

/* CP 相関の位相からの周波数オフセットの推定。既知のオフセットを掛けた
 * 合成シンボルで、測った値が掛けた値と合うこと。+700 Hz は搬送波間隔の
 * 半分 (±496 Hz) を超えるため、-292 Hz へ折り返して測れること。 */
static void test_cp_freq(void)
{
	static struct isdbt_oneseg_cplx freq[8192];
	static struct isdbt_oneseg_cplx time_sym[9216];
	struct isdbt_oneseg_cplx tmcc_phase[4] = { { 1.0f, 0.0f }, { 1.0f, 0.0f },
						   { 1.0f, 0.0f }, { 1.0f, 0.0f } };
	static const float applied[3] = { 300.0f, -400.0f, 700.0f };
	static const float expected[3] = { 300.0f, -400.0f, -292.06f };
	u32 t, i;

	make_freq_symbol(freq, 0, tmcc_phase, false, NULL, NULL);
	make_time_symbol(time_sym, freq);
	/* IFFT 出力は小さいため、100 倍して大きさを合わせる (test_cp_timing
	 * と同じ)。CP 相関の位相は大きさに依らないため、測定の検証には
	 * 影響しない。実信号並みの大きさにしておくことで、CP 相関の
	 * 絶対的な大きさの下限 (ONESEG_CFO_CP_MIN_POWER) にも掛かる。 */
	for (i = 0; i < 9216; i++) {
		time_sym[i].re *= 100.0f;
		time_sym[i].im *= 100.0f;
	}
	for (t = 0; t < 3; t++) {
		static struct isdbt_oneseg_cplx buf[9216];
		float meas = 0.0f, coh = 0.0f;
		double phase = 0.0;
		double step = 2.0 * 3.14159265358979323846 * (double)applied[t] /
			      (double)ISDBT_ONESEG_OFDM_RATE_HZ;

		for (i = 0; i < 9216; i++) {
			double c = cos(phase), s = sin(phase);
			float re = time_sym[i].re, im = time_sym[i].im;

			buf[i].re = (float)(re * c - im * s);
			buf[i].im = (float)(re * s + im * c);
			phase += step;
		}
		CHECK(isdbt_oneseg_cp_freq(buf, 9216, 0, &meas, &coh) == 0);
		printf("cp freq: applied=%.1f measured=%.1f coherence=%.2f\n",
		       applied[t], meas, coh);
		CHECK(fabsf(meas - expected[t]) < 20.0f);
		CHECK(coh > 0.9f);
	}

	CHECK(isdbt_oneseg_cp_freq(time_sym, 9215, 0, NULL, NULL) == -EINVAL);
	{
		float meas = 0.0f, coh = 0.0f;

		CHECK(isdbt_oneseg_cp_freq(NULL, 9216, 0, &meas, &coh) == -EINVAL);
		CHECK(isdbt_oneseg_cp_freq(time_sym, 9216, 0, NULL, &coh) == -EINVAL);
		CHECK(isdbt_oneseg_cp_freq(time_sym, 9216, 0, &meas, NULL) == -EINVAL);
		CHECK(isdbt_oneseg_cp_freq(time_sym, 9216, 1, &meas, &coh) == -EINVAL);
	}
}

/* ------------------------------------------------------------------ */
/* TMCC パース                                                         */
/* ------------------------------------------------------------------ */

static void set_tmcc_field(u8 *bits, u32 first, u32 count, u32 value)
{
	u32 i;

	for (i = 0; i < count; i++)
		bits[first + i] = (u8)((value >> (count - 1 - i)) & 1u);
}

/* 層 A = QPSK/2/3/時間インタリーブ I=4/1 セグメント、部分受信ありの TMCC。 */
static void make_tmcc_bits(u8 *bits, u16 sync)
{
	u32 i;

	for (i = 0; i < 204; i++)
		bits[i] = 0;
	set_tmcc_field(bits, 1, 16, sync);
	set_tmcc_field(bits, 17, 3, 0); /* セグメント種別 */
	set_tmcc_field(bits, 20, 2, 0); /* システム識別 */
	set_tmcc_field(bits, 22, 4, 0xf); /* 切り替え指示 (通常) */
	bits[26] = 0; /* EWS なし */
	bits[27] = 1; /* 部分受信あり (現在) */
	set_tmcc_field(bits, 28, 3, 1); /* 層 A: QPSK */
	set_tmcc_field(bits, 31, 3, 1); /* 層 A: 2/3 */
	set_tmcc_field(bits, 34, 3, 3); /* 層 A: I=4 (モード 3) */
	set_tmcc_field(bits, 37, 4, 1); /* 層 A: 1 セグメント */
	set_tmcc_field(bits, 41, 3, 7); /* 層 B: 未使用 */
	set_tmcc_field(bits, 44, 3, 7);
	set_tmcc_field(bits, 47, 3, 7);
	set_tmcc_field(bits, 50, 4, 0);
	set_tmcc_field(bits, 54, 3, 7); /* 層 C: 未使用 */
	set_tmcc_field(bits, 57, 3, 7);
	set_tmcc_field(bits, 60, 3, 7);
	set_tmcc_field(bits, 63, 4, 0);
	bits[67] = 1; /* 部分受信あり (次) */
	set_tmcc_field(bits, 68, 3, 1);
	set_tmcc_field(bits, 71, 3, 1);
	set_tmcc_field(bits, 74, 3, 3); /* 層 A (次): I=4 */
	set_tmcc_field(bits, 77, 4, 1);
	set_tmcc_field(bits, 81, 3, 7);
	set_tmcc_field(bits, 84, 3, 7);
	set_tmcc_field(bits, 87, 3, 7);
	set_tmcc_field(bits, 90, 4, 0);
	set_tmcc_field(bits, 94, 3, 7);
	set_tmcc_field(bits, 97, 3, 7);
	set_tmcc_field(bits, 100, 3, 7);
	set_tmcc_field(bits, 103, 4, 0);
	/* B107-B109 位相補正、B110-B121 予約、B122-B203 パリティは 0 のまま。 */
}

static void test_tmcc_parse(void)
{
	u8 bits[204];
	struct isdbt_oneseg_tmcc tmcc;

	make_tmcc_bits(bits, 0x35ee);
	CHECK(isdbt_oneseg_tmcc_parse(bits, &tmcc) == 0);
	CHECK(tmcc.sync_word == 0x35ee);
	CHECK(tmcc.system_id == 0);
	CHECK(tmcc.switching_indicator == 0xf);
	CHECK(tmcc.ews_flag == false);
	CHECK(tmcc.partial_current == true);
	CHECK(tmcc.partial_next == true);
	CHECK(tmcc.layer_a.modulation == ISDBT_ONESEG_MOD_QPSK);
	CHECK(tmcc.layer_a.code_rate_num == 2 && tmcc.layer_a.code_rate_den == 3);
	CHECK(tmcc.layer_a.interleave == 4);
	CHECK(tmcc.layer_a.segments == 1);
	CHECK(tmcc.layer_b.modulation == ISDBT_ONESEG_MOD_UNUSED);
	CHECK(tmcc.layer_b.code_rate_num == 0);
	CHECK(tmcc.layer_b.interleave == -1);
	CHECK(tmcc.parity_checked == false);

	/* もう一方の同期語でも読める。 */
	make_tmcc_bits(bits, 0xca11);
	CHECK(isdbt_oneseg_tmcc_parse(bits, &tmcc) == 0);
	CHECK(tmcc.sync_word == 0xca11);

	/* 同期語が合わなければ -EAGAIN。 */
	make_tmcc_bits(bits, 0x0000);
	CHECK(isdbt_oneseg_tmcc_parse(bits, &tmcc) == -EAGAIN);

	CHECK(isdbt_oneseg_tmcc_parse(NULL, &tmcc) == -EINVAL);
	CHECK(isdbt_oneseg_tmcc_parse(bits, NULL) == -EINVAL);
}

/* ------------------------------------------------------------------ */
/* 等化                                                               */
/* ------------------------------------------------------------------ */

static double max_eq_error;

static void test_equalize(void)
{
	static struct isdbt_oneseg_cplx freq[8192];
	static struct isdbt_oneseg_cplx tx_seg[432];
	static struct isdbt_oneseg_cplx seg_out[432];
	struct isdbt_oneseg_cplx tmcc_phase[4] = { { 1.0f, 0.0f }, { 1.0f, 0.0f },
						   { 1.0f, 0.0f }, { 1.0f, 0.0f } };
	u32 k;
	double max_err = 0.0;

	/* 既知のチャンネルを掛けたシンボルを等化し、送信値へ戻ることを確かめる。 */
	make_freq_symbol(freq, 0, tmcc_phase, true, tx_seg, NULL);
	CHECK(isdbt_oneseg_equalize(freq, 0, seg_out) == 0);
	for (k = 0; k < 432; k++) {
		double dr = (double)seg_out[k].re - (double)tx_seg[k].re;
		double di = (double)seg_out[k].im - (double)tx_seg[k].im;
		double err = sqrt(dr * dr + di * di);

		if (err > max_err)
			max_err = err;
	}
	max_eq_error = max_err;
	printf("equalize (with channel): max error = %g\n", max_eq_error);
	CHECK(max_eq_error < 0.02);

	/* チャンネルが 1 のときは、等化が恒等写像になる。 */
	make_freq_symbol(freq, 1, tmcc_phase, false, tx_seg, NULL);
	CHECK(isdbt_oneseg_equalize(freq, 1, seg_out) == 0);
	max_err = 0.0;
	for (k = 0; k < 432; k++) {
		double dr = (double)seg_out[k].re - (double)tx_seg[k].re;
		double di = (double)seg_out[k].im - (double)tx_seg[k].im;
		double err = sqrt(dr * dr + di * di);

		if (err > max_err)
			max_err = err;
	}
	printf("equalize (flat channel): max error = %g\n", max_err);
	CHECK(max_err < 1e-4);

	CHECK(isdbt_oneseg_equalize(NULL, 0, seg_out) == -EINVAL);
	CHECK(isdbt_oneseg_equalize(freq, 0, NULL) == -EINVAL);
}

/* ------------------------------------------------------------------ */
/* タイミング誤差の推定                                                */
/* ------------------------------------------------------------------ */

static void test_timing_error(void)
{
	static struct isdbt_oneseg_cplx freq[8192];
	static struct isdbt_oneseg_cplx time_sym[9216];
	static struct isdbt_oneseg_cplx window[8192];
	struct isdbt_oneseg_cplx tmcc_phase[4] = { { 1.0f, 0.0f }, { 1.0f, 0.0f },
						   { 1.0f, 0.0f }, { 1.0f, 0.0f } };
	static const float taus[5] = { 0.0f, -50.0f, 50.0f, -300.0f, 300.0f };
	float err = 0.0f;
	u32 t;

	/* 平坦なチャンネルで、窓のずれ τ だけを与えたシンボルを作る。
	 * 窓の入力は w[m] = u[(m - τ) mod 8192] (u は有用シンボル) で、
	 * FFT の位相傾きから τ が戻ることを確かめる。τ < 0 は窓が遅い。 */
	make_freq_symbol(freq, 0, tmcc_phase, false, NULL, NULL);
	make_time_symbol(time_sym, freq);
	for (t = 0; t < 5; t++) {
		float tau = taus[t];
		u32 m;

		for (m = 0; m < 8192; m++) {
			int src = (int)m - (int)tau;

			src %= 8192;
			if (src < 0)
				src += 8192;
			window[m] = time_sym[1024 + src];
		}
		CHECK(isdbt_oneseg_fft(window, 8192, false) == 0);
		CHECK(isdbt_oneseg_timing_error(window, 0, &err) == 0);
		printf("timing error: tau=%.1f estimated=%.2f\n", tau, err);
		CHECK(fabsf(err - tau) < 2.0f);
	}

	/* SP 位相が違うシンボルでは、SP 位置がデータキャリアになり、
	 * 位相差が揃わないため -EAGAIN になる。データキャリアを全て (1,0)
	 * にして、推定が乱数に依存しないようにする。 */
	{
		static struct isdbt_oneseg_cplx data_one[384];
		u32 i;

		for (i = 0; i < 384; i++) {
			data_one[i].re = 1.0f;
			data_one[i].im = 0.0f;
		}
		make_freq_symbol(freq, 0, tmcc_phase, false, NULL, data_one);
		CHECK(isdbt_oneseg_timing_error(freq, 1, &err) == -EAGAIN);
	}

	/* 入力が 0 なら推定できず -EAGAIN。 */
	{
		static struct isdbt_oneseg_cplx zero[8192] = {};

		CHECK(isdbt_oneseg_timing_error(zero, 0, &err) == -EAGAIN);
	}

	/* 引数の検査。 */
	CHECK(isdbt_oneseg_timing_error(NULL, 0, &err) == -EINVAL);
	CHECK(isdbt_oneseg_timing_error(window, 0, NULL) == -EINVAL);
}

/* ------------------------------------------------------------------ */
/* 復調器の端から端 (合成シンボル列)                                   */
/* ------------------------------------------------------------------ */

/* 送信側のシンボル生成器。TMCC の DBPSK 位相をシンボル間で引き継ぐ。
 * data_qpsk が NULL でなければ、データキャリアにはその QPSK 値 (384 個)
 * を使い、NULL なら乱数 QPSK を置く。 */
struct test_tx {
	u8 tmcc_bits[204];
	struct isdbt_oneseg_cplx tmcc_phase[4];
	u32 symbol_index; /* 送信側のシンボル番号 (SP 位相の基準) */
	const struct isdbt_oneseg_cplx *data_qpsk;
	/* 周波数オフセット (Hz)。受信信号は送信信号を exp(+j*2π*f*t) で
	 * 回したもので、0 はオフセット無し。位相はシンボルを跨いで連続させる。 */
	float cfo_hz;
	double cfo_phase;
	/* 直流オフセット (I/Q それぞれ、信号と同じ正規化単位)。
	 * チューナの直接変換で乗る分で、0 はオフセット無し。 */
	float dc_re, dc_im;
};

static void test_tx_init(struct test_tx *tx, u32 start_symbol_index)
{
	u32 i;

	make_tmcc_bits(tx->tmcc_bits, 0x35ee);
	for (i = 0; i < 4; i++) {
		tx->tmcc_phase[i].re = 1.0f;
		tx->tmcc_phase[i].im = 0.0f;
	}
	tx->symbol_index = start_symbol_index;
	tx->data_qpsk = NULL;
	tx->cfo_hz = 0.0f;
	tx->cfo_phase = 0.0;
	tx->dc_re = 0.0f;
	tx->dc_im = 0.0f;
}

/* 1 シンボル分の 8 ビット I/Q (9216 ペア = 18432 バイト) を作る。 */
static void test_tx_symbol(struct test_tx *tx, u8 *iq_out)
{
	static struct isdbt_oneseg_cplx freq[8192];
	static struct isdbt_oneseg_cplx time_sym[9216];
	u32 pos = tx->symbol_index % 204;
	u32 i;
	float peak = 0.0f, scale;

	/* DBPSK: 位相をビット分だけ回す (0 ならそのまま、1 なら反転)。 */
	for (i = 0; i < 4; i++) {
		if (tx->tmcc_bits[pos]) {
			tx->tmcc_phase[i].re = -tx->tmcc_phase[i].re;
			tx->tmcc_phase[i].im = -tx->tmcc_phase[i].im;
		}
	}
	make_freq_symbol(freq, tx->symbol_index, tx->tmcc_phase, false, NULL, tx->data_qpsk);
	make_time_symbol(time_sym, freq);
	/* 周波数オフセットを掛ける (受信信号は +cfo Hz だけずれている)。
	 * 位相はシンボルを跨いで連続させ、1 シンボル毎に 2π へ折り返す。 */
	if (tx->cfo_hz != 0.0f) {
		double step = 2.0 * 3.14159265358979323846 * (double)tx->cfo_hz /
			      (double)ISDBT_ONESEG_OFDM_RATE_HZ;

		for (i = 0; i < 9216; i++) {
			double c = cos(tx->cfo_phase), s = sin(tx->cfo_phase);
			float re = time_sym[i].re, im = time_sym[i].im;

			time_sym[i].re = (float)(re * c - im * s);
			time_sym[i].im = (float)(re * s + im * c);
			tx->cfo_phase += step;
		}
		tx->cfo_phase = fmod(tx->cfo_phase, 2.0 * 3.14159265358979323846);
	}
	for (i = 0; i < 9216; i++) {
		float a = fabsf(time_sym[i].re);
		float b = fabsf(time_sym[i].im);

		if (a > peak)
			peak = a;
		if (b > peak)
			peak = b;
	}
	scale = (peak > 0.0f) ? 0.9f / peak : 0.0f;
	for (i = 0; i < 9216; i++) {
		/* 直流オフセットは、振幅を決めた後で u8 の目盛りへ足す。
		 * 信号のピークは 0.9 にしてあるため、±0.1 の直流でも
		 * 255/0 への張り付きはピークのごく一部だけになる。 */
		int ri = (int)(127.5f + 127.5f * time_sym[i].re * scale +
			       127.5f * tx->dc_re + 0.5f);
		int qi = (int)(127.5f + 127.5f * time_sym[i].im * scale +
			       127.5f * tx->dc_im + 0.5f);

		iq_out[2 * i] = (u8)(ri < 0 ? 0 : (ri > 255 ? 255 : ri));
		iq_out[2 * i + 1] = (u8)(qi < 0 ? 0 : (qi > 255 ? 255 : qi));
	}
	tx->symbol_index++;
}

/* 復調器へ n_symbols 個のシンボルを、4096 ペアずつの塊で入れる。 */
static void feed_symbols(struct isdbt_oneseg *d, struct test_tx *tx, u32 n_symbols)
{
	static u8 iq[9216 * 2];
	u32 s;

	for (s = 0; s < n_symbols; s++) {
		u32 fed = 0;

		test_tx_symbol(tx, iq);
		while (fed < 9216) {
			u32 chunk = (9216 - fed < 4096) ? 9216 - fed : 4096;

			CHECK(isdbt_oneseg_feed(d, iq + fed * 2, chunk) == 0);
			fed += chunk;
		}
	}
}

/* ------------------------------------------------------------------ */
/* 試験用の送信側符号器 (STD-B31 の送信手順)                           */
/* ------------------------------------------------------------------ */

/* 1 ビットのパリティ (1 の個数が奇数なら 1)。 */
static u8 test_parity(u8 v)
{
	v ^= v >> 4;
	v ^= v >> 2;
	v ^= v >> 1;
	return v & 1;
}

/* データ経路の試験用送信側。TS パケットを符号化して 204 シンボル分の
 * QPSK 値をフレーム単位で作り、test_tx へ渡す。符号器の状態はフレームを
 * 跨いで連続する (畳み込み符号器、ビット遅延線、バイトインタリーブの
 * FIFO)。エネルギー拡散の PRBS だけはフレーム毎に初期化する。 */
struct test_tx_data {
	struct test_tx tx;
	u8 gf_exp[512], gf_log[256];
	u8 rs_gen[16]; /* 生成多項式の係数 (x^0..x^15) */
	u16 disp_state;
	u8 il_fifo[12][187];
	u8 il_idx[12];
	u32 il_count;
	u8 conv_state; /* 6 ビット */
	u8 bit_dly[120];
	u32 bit_dly_pos;
	/* 時間インタリーブ (送信側、STD-B31 3.11.1)。データ番号 k の QPSK 値を
	 * I*((5*k) mod 96) シンボル遅らせる (I=4)。遅延線はフレームを跨いで
	 * 連続し、受信側の遅延と合わせて 95*I シンボルになる。 */
	struct isdbt_oneseg_cplx tx_il_fifo[384][380];
	u16 tx_il_pos[384];
	/* 現在のフレームの QPSK 値 (シンボル順 x スロット順)。 */
	struct isdbt_oneseg_cplx frame_qpsk[204][384];
	u32 frame_symbol; /* フレーム内の次のシンボル (0..203) */
	u32 frame_index;
	u32 packet_index; /* 通しのパケット番号 */
};

/* フレームの QPSK 値が大きい (627 KB) ため、試験用の送信側は静的に置く。 */
static struct test_tx_data txd;

static u8 test_gf_mul(struct test_tx_data *t, u8 a, u8 b)
{
	if (a == 0 || b == 0)
		return 0;
	return t->gf_exp[t->gf_log[a] + t->gf_log[b]];
}

/* GF(256) の表と RS の生成多項式を作る。原始多項式は 0x11d、原始元は 2。
 * 生成多項式 g(x) = ∏(x + α^i) (i=0..15) は多項式の掛け算で求める。 */
static void test_gf_init(struct test_tx_data *t)
{
	u32 x = 1, i;

	for (i = 0; i < 255; i++) {
		t->gf_exp[i] = (u8)x;
		t->gf_log[x] = (u8)i;
		x <<= 1;
		if (x & 0x100)
			x ^= 0x11d;
	}
	for (i = 255; i < 512; i++)
		t->gf_exp[i] = t->gf_exp[i - 255];
	{
		u8 g[17] = { 1 };
		u32 deg = 0;

		for (i = 0; i < 16; i++) {
			u8 a = t->gf_exp[i]; /* α^i */
			u32 k;

			for (k = deg + 1; k >= 1; k--)
				g[k] = (u8)(g[k - 1] ^ test_gf_mul(t, g[k], a));
			g[0] = test_gf_mul(t, g[0], a);
			deg++;
		}
		memcpy(t->rs_gen, g, 16);
	}
}

/* RS(204,188) の符号化。188 バイトのデータに 16 バイトのパリティを付ける。
 * パリティは剰余の係数で、次数の高い方から並べる (out204[188] が x^15)。 */
static void test_rs_encode(struct test_tx_data *t, const u8 *data188, u8 *out204)
{
	u8 parity[16] = { 0 };
	u32 i;
	int k;

	for (i = 0; i < 188; i++) {
		u8 fb = (u8)(data188[i] ^ parity[15]);

		for (k = 15; k >= 1; k--)
			parity[k] = (u8)(parity[k - 1] ^ test_gf_mul(t, t->rs_gen[k], fb));
		parity[0] = test_gf_mul(t, t->rs_gen[0], fb);
	}
	memcpy(out204, data188, 188);
	for (k = 0; k < 16; k++)
		out204[188 + k] = parity[15 - k];
}

/* エネルギー拡散の PRBS を 1 段進める (復調器の oneseg_disp_prbs_step と同じ規則)。 */
static u8 test_disp_step(u16 *state)
{
	u16 s = *state;
	u8 out = (u8)(s & 1u);
	u8 fb = (u8)(((s >> 1) ^ s) & 1u);

	*state = (u16)((s >> 1) | ((u16)fb << 14));
	return out;
}

/* バイトインタリーブ (Forney (12,17) の送信側) へ 1 バイト入れて、1 バイト出す。
 * 分岐 b の FIFO の大きさは 17*b バイトで、分岐 0 は遅延 0。 */
static u8 test_byte_il_feed(struct test_tx_data *t, u8 in)
{
	u32 b = (t->il_count + 11) % 12;
	u32 delay = 17 * b;
	u8 out;

	t->il_count++;
	if (delay == 0)
		return in;
	out = t->il_fifo[b][t->il_idx[b]];
	t->il_fifo[b][t->il_idx[b]] = in;
	t->il_idx[b] = (u8)((t->il_idx[b] + 1) % delay);
	return out;
}

/* 畳み込み符号化 (K=7、G1=171、G2=133) を 1 ビット分進める。 */
static void test_conv_step(struct test_tx_data *t, u8 bit, u8 *g1, u8 *g2)
{
	u8 r = (u8)((bit << 6) | t->conv_state);

	*g1 = test_parity((u8)(r & 0x79));
	*g2 = test_parity((u8)(r & 0x5b));
	t->conv_state = (u8)((r >> 1) & 0x3f);
}

/* 時間インタリーブ (送信側) を 1 シンボル分進める。データ番号 k の QPSK 値を
 * I*((5*k) mod 96) シンボル遅らせる (I=4)。遅延が 0 のキャリアはそのまま通す。 */
static struct isdbt_oneseg_cplx test_time_il_step(struct test_tx_data *t, u32 k,
						  struct isdbt_oneseg_cplx in)
{
	u32 delay = 4 * ((5 * k) % 96); /* I=4 */
	u16 pos;
	struct isdbt_oneseg_cplx out;

	if (delay == 0)
		return in;
	pos = t->tx_il_pos[k];
	out = t->tx_il_fifo[k][pos];
	t->tx_il_fifo[k][pos] = in;
	t->tx_il_pos[k] = (u16)((pos + 1) % delay);
	return out;
}

/* 試験用の TS パケットを作る。packet_index をペイロードに埋め込み、
 * 復号後にバイト単位で照合できるようにする。PID は 0x100。 */
static void test_make_ts(struct test_tx_data *t, u8 *ts)
{
	u32 idx = t->packet_index;
	u32 j;

	ts[0] = 0x47;
	ts[1] = 0x41; /* PID 0x100 の上位 (TEI 0、PUSI 1) */
	ts[2] = 0x00;
	ts[3] = (u8)(0x10 | (idx & 0x0f)); /* CC */
	ts[4] = (u8)((idx >> 24) & 0xff);
	ts[5] = (u8)((idx >> 16) & 0xff);
	ts[6] = (u8)((idx >> 8) & 0xff);
	ts[7] = (u8)(idx & 0xff);
	for (j = 8; j < 188; j++)
		ts[j] = (u8)((idx + j) & 0xff);
	t->packet_index++;
}

/* packet_index から期待する TS パケットを再生成する (照合用)。 */
static void test_expected_ts(u32 idx, u8 *ts)
{
	u32 j;

	ts[0] = 0x47;
	ts[1] = 0x41;
	ts[2] = 0x00;
	ts[3] = (u8)(0x10 | (idx & 0x0f));
	ts[4] = (u8)((idx >> 24) & 0xff);
	ts[5] = (u8)((idx >> 16) & 0xff);
	ts[6] = (u8)((idx >> 8) & 0xff);
	ts[7] = (u8)(idx & 0xff);
	for (j = 8; j < 188; j++)
		ts[j] = (u8)((idx + j) & 0xff);
}

/* 1 フレーム分 (64 パケット) を符号化して、204 シンボル分の QPSK 値を
 * frame_qpsk へ作る。時間インタリーブ (I=4) を掛ける。 */
static void test_tx_data_make_frame(struct test_tx_data *t)
{
	static u8 rs_out[64 * 204];
	static u8 dispersed[13056];
	static u8 interleaved[13056];
	u32 p, i, s;

	/* 1. 64 パケットを RS 符号化する。 */
	for (p = 0; p < 64; p++) {
		u8 ts[188];

		test_make_ts(t, ts);
		test_rs_encode(t, ts, rs_out + p * 204);
	}
	/* 2. エネルギー拡散 (フレーム先頭で PRBS を初期化、同期バイトは XOR しない)。
	 * 実信号ではフレーム先頭の PRBS 位相が 0x4a80 を 7 ステップ進めた
	 * 0x4095 であるため、ここでもその値から始める。 */
	t->disp_state = 0x4095;
	for (i = 0; i < 13056; i++) {
		u8 b = rs_out[i];
		u8 mask = 0;
		u32 j;

		for (j = 0; j < 8; j++)
			mask = (u8)((mask << 1) | test_disp_step(&t->disp_state));
		if (i % 204 != 0)
			b ^= mask;
		dispersed[i] = b;
	}
	/* 3. バイトインタリーブ (FIFO の状態はフレームを跨いで連続)。 */
	for (i = 0; i < 13056; i++)
		interleaved[i] = test_byte_il_feed(t, dispersed[i]);
	/* 4. シンボル毎に、畳み込み符号化 + パンクチャ + ビットインタリーブ +
	 * QPSK + 周波数インタリーブを行う。 */
	for (s = 0; s < 204; s++) {
		u8 coded_bits[768];
		u32 n = 0, k, b;

		for (i = 0; i < 64; i++) {
			u8 byte = interleaved[s * 64 + i];

			for (b = 0; b < 8; b += 2) {
				u8 bit0 = (u8)((byte >> (7 - b)) & 1u);
				u8 bit1 = (u8)((byte >> (6 - b)) & 1u);
				u8 g1_0, g2_0, g1_1, g2_1;

				test_conv_step(t, bit0, &g1_0, &g2_0);
				test_conv_step(t, bit1, &g1_1, &g2_1);
				/* X1, Y1, Y2 を出し、X2 は落とす (レート 2/3)。 */
				coded_bits[n++] = g1_0;
				coded_bits[n++] = g2_0;
				coded_bits[n++] = g2_1;
			}
		}
		/* b0 = 偶数番目、b1 = 奇数番目。b1 を 120 ビット遅らせる。
		 * その後、時間インタリーブ (I=4) で QPSK 値を遅らせてから、
		 * 周波数インタリーブのスロットへ置く。 */
		for (k = 0; k < 384; k++) {
			u8 b0 = coded_bits[2 * k];
			u8 b1 = coded_bits[2 * k + 1];
			u8 b1_dly = t->bit_dly[t->bit_dly_pos];
			struct isdbt_oneseg_cplx q;
			u32 slot = isdbt_oneseg_freq_rand[k];

			t->bit_dly[t->bit_dly_pos] = b1;
			t->bit_dly_pos = (t->bit_dly_pos + 1) % 120;
			q.re = (b0 == 0) ? 1.0f : -1.0f;
			q.im = (b1_dly == 0) ? 1.0f : -1.0f;
			t->frame_qpsk[s][slot] = test_time_il_step(t, k, q);
		}
	}
	t->frame_symbol = 0;
	t->frame_index++;
}

static void test_tx_data_init(struct test_tx_data *t, u32 start_symbol_index)
{
	memset(t, 0, sizeof(*t));
	test_tx_init(&t->tx, start_symbol_index);
	test_gf_init(t);
	t->disp_state = 0x4095;
	test_tx_data_make_frame(t);
	/* 時間インタリーブの遅延線を慣らすための 2 フレーム分。遅延線が空のまま
	 * 始めると、最初のシンボルのデータキャリアのほとんどが 0 になり、
	 * 実際の放送 (連続した信号) とは違う弱い信号になる。慣らしの 2 フレーム
	 * (128 パケット) は使わず、パケット番号だけが進む。 */
	test_tx_data_make_frame(t);
	test_tx_data_make_frame(t);
	/* 途中からの開始では、現在のフレームの途中から出す。 */
	t->frame_symbol = start_symbol_index % 204;
}

/* 1 シンボル分の 8 ビット I/Q を作る。フレームの切れ目で次のフレームを符号化する。 */
static void test_tx_data_symbol(struct test_tx_data *t, u8 *iq_out)
{
	if (t->frame_symbol >= 204)
		test_tx_data_make_frame(t);
	t->tx.data_qpsk = t->frame_qpsk[t->frame_symbol];
	t->frame_symbol++;
	test_tx_symbol(&t->tx, iq_out);
	t->tx.data_qpsk = NULL;
}

/* データ経路の送信側で n_symbols 個のシンボルを復調器へ入れる。 */
static void feed_data_symbols(struct isdbt_oneseg *d, struct test_tx_data *t, u32 n_symbols)
{
	static u8 iq[9216 * 2];
	u32 s;

	for (s = 0; s < n_symbols; s++) {
		u32 fed = 0;

		test_tx_data_symbol(t, iq);
		while (fed < 9216) {
			u32 chunk = (9216 - fed < 4096) ? 9216 - fed : 4096;

			CHECK(isdbt_oneseg_feed(d, iq + fed * 2, chunk) == 0);
			fed += chunk;
		}
	}
}

static void test_demod_smoke(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ, .frame_off = 0 };
	struct isdbt_oneseg *d = NULL;
	struct test_tx tx;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_tmcc tmcc;
	struct isdbt_oneseg_stats stats;
	u8 out[188];

	/* OFDM レート以外は受け付けない。 */
	cfg.sample_rate = 2400000.0f;
	CHECK(isdbt_oneseg_create(&d, &cfg) == -EINVAL);
	cfg.sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ;
	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	CHECK(d != NULL);
	CHECK(isdbt_oneseg_create(NULL, &cfg) == -EINVAL);
	CHECK(isdbt_oneseg_create(&d, NULL) == -EINVAL);

	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	CHECK(lock == ISDBT_ONESEG_UNLOCKED);
	CHECK(isdbt_oneseg_tmcc(d, &tmcc) == -EAGAIN);
	CHECK(isdbt_oneseg_feed(d, NULL, 1) == -EINVAL);
	CHECK(isdbt_oneseg_feed(NULL, out, 1) == -EINVAL);
	CHECK(isdbt_oneseg_lock_state(d, NULL) == -EINVAL);

	/* 1 フレーム分 (204 シンボル) では、まだ TMCC は読めない。
	 * 最初のシンボルには DBPSK の基準が無いため、204 ビットに 1 ビット足りない。 */
	test_tx_init(&tx, 0);
	feed_symbols(d, &tx, 204);
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	CHECK(lock == ISDBT_ONESEG_UNLOCKED);

	/* 2 フレーム目まで入れると、TMCC が読めて TMCC_SYNC になる。
	 * ただし、CP タイミングの取得位置と SP 位相の食い違いで位相の
	 * 探索に入る場合があるため、余裕を持って 2500 シンボルまで入れる。
	 * 読めたフレーム数は取得の経緯で変わるため、1 以上であることだけ確かめる。 */
	feed_symbols(d, &tx, 2296);
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("demod smoke: lock=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_TMCC_SYNC);
	CHECK(lock == ISDBT_ONESEG_TMCC_SYNC);
	CHECK(isdbt_oneseg_tmcc(d, &tmcc) == 0);
	CHECK(tmcc.sync_word == 0x35ee);
	CHECK(tmcc.layer_a.modulation == ISDBT_ONESEG_MOD_QPSK);
	CHECK(tmcc.layer_a.code_rate_num == 2 && tmcc.layer_a.code_rate_den == 3);
	CHECK(tmcc.layer_a.interleave == 4);
	CHECK(tmcc.layer_a.segments == 1);
	CHECK(tmcc.partial_current == true);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("demod smoke: symbols=%u tmcc_frames=%u ts_packets=%u\n", stats.symbols,
	       stats.tmcc_frames, stats.ts_packets);
	CHECK(stats.symbols == 2500);
	CHECK(stats.tmcc_frames >= 1);
	CHECK(stats.ts_packets == 0);

	/* 乱数データのシンボル列からは、RS の同期が取れないため TS は出ない。 */
	CHECK(isdbt_oneseg_drain_ts(d, out, 1) == 0);
	CHECK(isdbt_oneseg_drain_ts(NULL, out, 1) == -EINVAL);
	CHECK(isdbt_oneseg_drain_ts(d, NULL, 1) == -EINVAL);
	CHECK(isdbt_oneseg_stats(d, NULL) == -EINVAL);

	isdbt_oneseg_destroy(d);
	isdbt_oneseg_destroy(NULL);
}

/* SP 位相が 2 ずれた送信でも、位相の探索でロックすること。 */
static void test_demod_phase_search(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ, .frame_off = 0 };
	struct isdbt_oneseg *d = NULL;
	struct test_tx tx;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	test_tx_init(&tx, 2);
	/* 位相 0/1/2 の試行 (816 シンボルずつ) が失敗し、位相 2 か 3 でロックする。
	 * 取得位置のぶれで試行が増える場合に備え、4000 シンボルまで入れる
	 * (816*4 + 408 = 3672 シンボルあれば、4 回の試行の後でも足りる)。 */
	feed_symbols(d, &tx, 4000);
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("demod phase search: lock=%d (expected %d)\n", (int)lock,
	       (int)ISDBT_ONESEG_TMCC_SYNC);
	CHECK(lock == ISDBT_ONESEG_TMCC_SYNC);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("demod phase search: symbols=%u tmcc_frames=%u\n", stats.symbols, stats.tmcc_frames);
	CHECK(stats.symbols == 4000);
	CHECK(stats.tmcc_frames >= 1);
	isdbt_oneseg_destroy(d);
}

/* ------------------------------------------------------------------ */
/* 周波数ランダマイジングの表とキャリア配置                            */
/* ------------------------------------------------------------------ */

static void test_freq_table(void)
{
	bool seen[384] = { false };
	u32 i, k;

	/* ランダマイジングの表が 0..383 の置換であること。 */
	for (i = 0; i < 384; i++) {
		CHECK(isdbt_oneseg_freq_rand[i] < 384);
		CHECK(!seen[isdbt_oneseg_freq_rand[i]]);
		seen[isdbt_oneseg_freq_rand[i]] = true;
	}
	/* AC1/TMCC/SP が重ならないこと。 */
	for (i = 0; i < 4; i++) {
		u32 sym;

		for (sym = 0; sym < 4; sym++)
			CHECK(!isdbt_oneseg_is_sp(isdbt_oneseg_tmcc_carriers[i], sym));
		for (k = 0; k < 8; k++)
			CHECK(isdbt_oneseg_tmcc_carriers[i] != isdbt_oneseg_ac1_carriers[k]);
	}
	for (i = 0; i < 8; i++) {
		u32 sym;

		for (sym = 0; sym < 4; sym++)
			CHECK(!isdbt_oneseg_is_sp(isdbt_oneseg_ac1_carriers[i], sym));
	}
	/* データキャリアは 384 個で、シンボル位相が変わっても同じ。 */
	for (i = 0; i < 4; i++) {
		u32 n = 0;

		for (k = 0; k < 432; k++) {
			if (isdbt_oneseg_is_data_carrier(k, i))
				n++;
		}
		CHECK(n == 384);
	}
}

/* ------------------------------------------------------------------ */
/* Viterbi                                                             */
/* ------------------------------------------------------------------ */

/* 試験用の畳み込み符号器 (局所の状態)。test_conv_step と同じ生成規則で、
 * 情報ビットを 2 個ずつ取り、パンクチャ 2/3 (X1,Y1,Y2 を残し X2 を落とす)
 * で符号化ビットを出す。coded には MSB から詰める。 */
static void test_conv_encode_bits(const u8 *info, u32 ninfo_bits, u8 *coded, u32 *ncoded_bits)
{
	u8 state = 0;
	u32 i, n = 0;

	memset(coded, 0, (ninfo_bits * 3 / 2 + 7) / 8);
	for (i = 0; i + 1 < ninfo_bits; i += 2) {
		u8 b0 = (u8)((info[i >> 3] >> (7 - (i & 7))) & 1u);
		u8 b1 = (u8)((info[(i + 1) >> 3] >> (7 - ((i + 1) & 7))) & 1u);
		u8 r0 = (u8)((b0 << 6) | state);
		u8 g1_0 = test_parity((u8)(r0 & 0x79));
		u8 g2_0 = test_parity((u8)(r0 & 0x5b));
		u8 state1 = (u8)((r0 >> 1) & 0x3f);
		u8 r1 = (u8)((b1 << 6) | state1);
		u8 g2_1 = test_parity((u8)(r1 & 0x5b));

		state = (u8)((r1 >> 1) & 0x3f);
		/* 3 符号化ビットを MSB から詰める。 */
		coded[n >> 3] |= (u8)(g1_0 << (7 - (n & 7)));
		n++;
		coded[n >> 3] |= (u8)(g2_0 << (7 - (n & 7)));
		n++;
		coded[n >> 3] |= (u8)(g2_1 << (7 - (n & 7)));
		n++;
	}
	*ncoded_bits = n;
}

static void test_viterbi(void)
{
	u8 info[128]; /* 1024 情報ビット */
	u8 coded[192]; /* 1536 符号化ビット (1024 * 3/2) を MSB から詰めたもの */
	u8 out[128];
	u32 out_len = 0, ncoded = 0, i;

	for (i = 0; i < sizeof(info); i++)
		info[i] = (u8)(test_rand() * 256.0);
	test_conv_encode_bits(info, 1024, coded, &ncoded);
	CHECK(ncoded == 1536);
	CHECK(isdbt_oneseg_viterbi_decode(coded, ncoded, out, &out_len) == 0);
	CHECK(out_len == 128);
	CHECK(memcmp(out, info, 128) == 0);

	/* 符号化ビットに離れた誤りを入れても、訂正して元へ戻る。 */
	{
		u8 bad[192];
		static const u32 flip_bits[4] = { 10, 100, 500, 1000 };
		u32 f;

		memcpy(bad, coded, sizeof(bad));
		for (f = 0; f < 4; f++)
			bad[flip_bits[f] >> 3] ^= (u8)(1u << (7 - (flip_bits[f] & 7)));
		CHECK(isdbt_oneseg_viterbi_decode(bad, ncoded, out, &out_len) == 0);
		CHECK(out_len == 128);
		CHECK(memcmp(out, info, 128) == 0);
	}

	/* 引数の検査。 */
	CHECK(isdbt_oneseg_viterbi_decode(NULL, 12, out, &out_len) == -EINVAL);
	CHECK(isdbt_oneseg_viterbi_decode(coded, 0, out, &out_len) == -EINVAL);
	CHECK(isdbt_oneseg_viterbi_decode(coded, 10, out, &out_len) == -EINVAL);
	CHECK(isdbt_oneseg_viterbi_decode(coded, ncoded, NULL, &out_len) == -EINVAL);
	CHECK(isdbt_oneseg_viterbi_decode(coded, ncoded, out, NULL) == -EINVAL);
}

/* ------------------------------------------------------------------ */
/* RS(204,188)                                                         */
/* ------------------------------------------------------------------ */

static void test_rs(void)
{
	u8 data[188], code[204], out[188];
	u32 i;

	for (i = 0; i < sizeof(data); i++)
		data[i] = (u8)(test_rand() * 256.0);
	/* test_tx_data の RS 符号器を使う (GF 表の初期化を含む)。 */
	memset(&txd, 0, sizeof(txd));
	test_gf_init(&txd);
	test_rs_encode(&txd, data, code);
	/* 誤りなしで復号できる。 */
	CHECK(isdbt_oneseg_rs_correct(code, out) == 0);
	CHECK(memcmp(out, data, 188) == 0);
	/* 8 バイトまでの誤りは訂正できる。 */
	{
		u8 bad[204];

		memcpy(bad, code, sizeof(bad));
		for (i = 0; i < 8; i++)
			bad[i * 23] ^= 0x55;
		CHECK(isdbt_oneseg_rs_correct(bad, out) == 0);
		CHECK(memcmp(out, data, 188) == 0);
	}
	/* 9 バイトの誤りは、元のデータへは戻らない (訂正不能か誤訂正)。 */
	{
		u8 bad[204];
		int rc;

		memcpy(bad, code, sizeof(bad));
		for (i = 0; i < 9; i++)
			bad[i * 23] ^= 0x55;
		rc = isdbt_oneseg_rs_correct(bad, out);
		CHECK(rc != 0 || memcmp(out, data, 188) != 0);
	}
	/* 引数の検査。 */
	CHECK(isdbt_oneseg_rs_correct(NULL, out) == -EINVAL);
	CHECK(isdbt_oneseg_rs_correct(code, NULL) == -EINVAL);
}

/* ------------------------------------------------------------------ */
/* データ経路の端から端の往復                                          */
/* ------------------------------------------------------------------ */

/* 取り出した TS パケットを、ペイロードの通し番号から照合する。 */
static void test_check_ts_packets(const u8 *out, u32 total, u32 first_index)
{
	u32 i;

	for (i = 0; i < total; i++) {
		u8 expected[188];
		u32 idx = ((u32)out[i * 188 + 4] << 24) | ((u32)out[i * 188 + 5] << 16) |
			  ((u32)out[i * 188 + 6] << 8) | (u32)out[i * 188 + 7];

		CHECK(idx == first_index + i);
		test_expected_ts(idx, expected);
		CHECK(memcmp(out + i * 188, expected, 188) == 0);
	}
}

static void test_datapath_roundtrip(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ, .frame_off = 0 };
	struct isdbt_oneseg *d = NULL;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	/* 開始シンボルは 4。シンボル 0 は送信側インタリーブの初期状態
	 * (全分岐が空) で、復調器の定常状態を前提とした分岐位相と合わず、
	 * TS が出ない。実受信では受信機は常に送信途中で同調するため、
	 * この初期過渡は現実の条件ではなく、4 シンボル (SP 位相は 0 のまま)
	 * 進めた定常状態から始める。midstream 試験が途中開始も別途確認する。 */
	test_tx_data_init(&txd, 4);
	/* 8 フレーム分 (1632 シンボル) を 204 シンボルずつ入れては TS を取り出す。
	 * TS キューは 256 パケットまでしかためられないため、途中で取り出さないと
	 * 古いパケットが捨てられて sync_loss が数えられる。時間インタリーブの
	 * 遅れ (380 シンボル) と、TMCC を読んで I を取り直すまでの損失があるため、
	 * 慣らしの 2 フレームと、取り直しで捨てる 2 フレームの後、フレーム 4 から
	 * 出る。4 フレーム分 (256 パケット) のうち、バイトデインタリーブの遅延
	 * (11 TSP) で最後の 11 パケットがまだ出ていないため、245 パケットになる。 */
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("datapath roundtrip: lock=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	printf("datapath roundtrip: ts_packets=%u\n", total);
	CHECK(total == 245);
	test_check_ts_packets(out, total, 256);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("datapath roundtrip: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss, stats.tei,
	       stats.cc_errors);
	CHECK(stats.ts_packets == total);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	isdbt_oneseg_destroy(d);
}

/* 周波数オフセット付きの往復。送信側に CFO を掛けても、復調器の内部の
 * 補正で CFO 無しと同じ 245 パケットがきれいに出ること。+9400 Hz は
 * 実信号と同じ大きさ (9.5 ビン分) で、-5000 Hz は逆向きの確認。
 * 補正周波数の推定値も、掛けた値の近くに収まること。 */
static void test_datapath_cfo_one(float cfo)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ, .frame_off = 0 };
	struct isdbt_oneseg *d = NULL;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	test_tx_data_init(&txd, 4);
	/* test_tx_data_init は送信側を 0 で初期化するため、その後で CFO を入れる。 */
	txd.tx.cfo_hz = cfo;
	txd.tx.cfo_phase = 0.0;
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("datapath cfo (%.0f Hz): lock=%d (expected %d)\n", cfo, (int)lock,
	       (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	printf("datapath cfo (%.0f Hz): ts_packets=%u\n", cfo, total);
	CHECK(total == 245);
	test_check_ts_packets(out, total, 256);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("datapath cfo (%.0f Hz): symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u cfo=%.1f\n",
	       cfo, stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss,
	       stats.tei, stats.cc_errors, stats.cfo_hz);
	CHECK(stats.ts_packets == total);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	CHECK(fabsf(stats.cfo_hz - cfo) < 50.0f);
	isdbt_oneseg_destroy(d);
}

static void test_datapath_cfo(void)
{
	test_datapath_cfo_one(9400.0f);
	test_datapath_cfo_one(-5000.0f);
}

/* 直流オフセット付きの往復。送信側に直流を足しても、復調器の feed() の
 * 直流除去で CFO 無しと同じ 245 パケットがきれいに出ること。+0.1 は
 * 実測 (ch27 で |DC|/RMS 約 0.3%、信号 RMS 0.68 に対して約 0.002)
 * の 50 倍近い大きさで、利得やドングル違いで直流が大きい場合の余裕を
 * 見る。-0.1 は逆向きの確認。 */
static void test_datapath_dc_one(float dc_re, float dc_im)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ, .frame_off = 0 };
	struct isdbt_oneseg *d = NULL;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	test_tx_data_init(&txd, 4);
	/* test_tx_data_init は送信側を 0 で初期化するため、その後で直流を入れる。 */
	txd.tx.dc_re = dc_re;
	txd.tx.dc_im = dc_im;
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("datapath dc (%+.1f, %+.1f): lock=%d (expected %d)\n", dc_re, dc_im,
	       (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	printf("datapath dc (%+.1f, %+.1f): ts_packets=%u\n", dc_re, dc_im, total);
	CHECK(total == 245);
	test_check_ts_packets(out, total, 256);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("datapath dc (%+.1f, %+.1f): symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u\n",
	       dc_re, dc_im, stats.symbols, stats.tmcc_frames, stats.ts_packets,
	       stats.sync_loss, stats.tei, stats.cc_errors);
	CHECK(stats.ts_packets == total);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	isdbt_oneseg_destroy(d);
}

static void test_datapath_dc(void)
{
	test_datapath_dc_one(0.1f, 0.1f);
	test_datapath_dc_one(-0.1f, -0.1f);
}

/* フレーム同期の自動取得。合成データでは frame_off=0 が見つかるため、
 * 手動で 0 を指定した roundtrip と同じ 245 パケットが出ること。 */
static void test_frame_sync_auto(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ,
					    .frame_off = ISDBT_ONESEG_FRAME_OFF_AUTO };
	struct isdbt_oneseg *d = NULL;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	test_tx_data_init(&txd, 4);
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("frame sync auto: lock=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	printf("frame sync auto: ts_packets=%u\n", total);
	CHECK(total == 245);
	test_check_ts_packets(out, total, 256);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("frame sync auto: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss, stats.tei,
	       stats.cc_errors);
	CHECK(stats.ts_packets == total);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	isdbt_oneseg_destroy(d);
}

/* チャンネル切り替えの再取得。自動取得でロックした後、入力の途切れ
 * (バッファあふれ) で同期を取り直し、フレーム内位置の違う流れを
 * 入れても、試行を取り直して再ロックすること。流れ B はシンボル 103
 * から始める (残る先頭がシンボル 104 で 104 % 4 == 0 のため SP 位相の
 * 探索は不要だが、フレームの途中からのため frame_off は流れ A の 0
 * とは違う)。 */
static void test_frame_sync_reacquire(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ,
					    .frame_off = ISDBT_ONESEG_FRAME_OFF_AUTO };
	struct isdbt_oneseg *d = NULL;
	struct test_tx_data txd;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	static u8 big[46080 * 2];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	/* 流れ A (シンボル 4 から): 自動取得でロックし、TS が出る。
	 * シンボル 0 は送信側インタリーブの初期状態 (全分岐が空) で、
	 * 復調器の定常状態を前提とした分岐位相と合わず TS が出ないため、
	 * roundtrip と同じく 4 から始める。 */
	test_tx_data_init(&txd, 4);
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	CHECK(total == 245);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	CHECK(stats.ts_packets == 245);

	/* チャンネル切り替え: 流れ B (シンボル 103 から) を、バッファ
	 * (4 シンボル = 36864 ペア) を超える 1 回の feed() で入れる。
	 * 5 シンボル (46080 ペア) を渡すと、先頭の 1 シンボル分が捨てられ、
	 * あふれで同期が取り直された上で、末尾の 4 シンボル分がシンボル
	 * 境界に揃ったまま残る。残る先頭はシンボル 104 (104 % 4 == 0) の
	 * ため SP 位相の探索は不要だが、フレームの途中から始まるため
	 * frame_off は流れ A の 0 とは違う。 */
	test_tx_data_init(&txd, 103);
	{
		u32 s;

		for (s = 0; s < 5; s++)
			test_tx_data_symbol(&txd, big + s * 9216 * 2);
		CHECK(isdbt_oneseg_feed(d, big, 46080) == 0);
	}
	/* 切り替え直後に残っている TS があれば捨てる。 */
	n = isdbt_oneseg_drain_ts(d, out, 512);
	CHECK(n >= 0);
	total = 0;
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("frame sync reacquire: lock=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	printf("frame sync reacquire: ts_packets=%u\n", total);
	CHECK(total > 0);
	/* 流れ B の送信側もパケット番号 256 から始まる。 */
	test_check_ts_packets(out, total, 256);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("frame sync reacquire: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss, stats.tei,
	       stats.cc_errors);
	CHECK(stats.ts_packets == 245 + total);
	CHECK(stats.sync_loss == 0);
	/* 内訳の合計が sync_loss と一致すること。 */
	CHECK(stats.sync_loss == stats.sync_rs_fail + stats.sync_ts_miss +
	      stats.sync_rs_bad + stats.sync_queue_drop + stats.sync_frame_drop);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	isdbt_oneseg_destroy(d);
}

/* チャンネル切り替えの取り直し (frame_off を保つ)。自動取得でロックした後、
 * isdbt_oneseg_reset_sync_keep_frame で同期状態だけを捨て、別の流れを
 * 入れても、取得した frame_off を使ったまま再ロックすること。流れ B は
 * シンボル 103 から始める (test_frame_sync_reacquire と同じ条件)。
 * 統計は累積のため、取り直しでは 0 にならない。 */
static void test_frame_sync_keep_frame(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ,
					    .frame_off = ISDBT_ONESEG_FRAME_OFF_AUTO };
	struct isdbt_oneseg *d = NULL;
	struct test_tx_data txd;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	static u8 big[46080 * 2];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	/* 流れ A (シンボル 4 から): 自動取得でロックし、TS が出る。 */
	test_tx_data_init(&txd, 4);
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	CHECK(total == 245);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	CHECK(stats.ts_packets == 245);

	/* 切り替え: 同期状態だけを捨てる。ロックは外れ、統計は累積のまま。 */
	isdbt_oneseg_reset_sync_keep_frame(d);
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	CHECK(lock == ISDBT_ONESEG_UNLOCKED);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	CHECK(stats.ts_packets == 245);

	/* 流れ B (シンボル 103 から) を、バッファ (4 シンボル = 36864 ペア)
	 * を超える 1 回の feed() で入れる。test_frame_sync_reacquire と同じく、
	 * 先頭の 1 シンボル分が捨てられ、残る先頭はシンボル 104 になる。 */
	test_tx_data_init(&txd, 103);
	{
		u32 s;

		for (s = 0; s < 5; s++)
			test_tx_data_symbol(&txd, big + s * 9216 * 2);
		CHECK(isdbt_oneseg_feed(d, big, 46080) == 0);
	}
	/* 切り替え直後に残っている TS があれば捨てる。 */
	n = isdbt_oneseg_drain_ts(d, out, 512);
	CHECK(n >= 0);
	total = 0;
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("frame sync keep frame: lock=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	printf("frame sync keep frame: ts_packets=%u\n", total);
	CHECK(total > 0);
	/* 流れ B の送信側もパケット番号 256 から始まる。 */
	test_check_ts_packets(out, total, 256);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("frame sync keep frame: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss, stats.tei,
	       stats.cc_errors);
	CHECK(stats.ts_packets == 245 + total);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	isdbt_oneseg_destroy(d);
}

/* 統計のリセットは数えだけを戻し、同期の状態には触れない。ロックした
 * まま続きを入れても TS が出続け、数えは 0 から始まる。 */
static void test_stats_reset(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ,
					    .frame_off = ISDBT_ONESEG_FRAME_OFF_AUTO };
	struct isdbt_oneseg *d = NULL;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	test_tx_data_init(&txd, 4);
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(total == 245);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	CHECK(stats.ts_packets == total);
	CHECK(stats.symbols > 0);

	isdbt_oneseg_reset_stats(d);
	isdbt_oneseg_reset_stats(NULL);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	CHECK(stats.symbols == 0);
	CHECK(stats.tmcc_frames == 0);
	CHECK(stats.ts_packets == 0);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	CHECK(stats.cfo_hz == 0.0f);
	CHECK(stats.sym_period == (float)ISDBT_ONESEG_SYMBOL_LEN);

	total = 0;
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("stats reset: lock=%d ts_packets after reset=%u\n", (int)lock, total);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	CHECK(total > 0);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	CHECK(stats.ts_packets == total);
	isdbt_oneseg_destroy(d);
}

/* 無信号 (0x80 = 直流の中点) を n_symbols 個のシンボル分入れる。
 * 送信側は進めないため、再開したときに送信の続きが入る。 */
static void feed_silence_symbols(struct isdbt_oneseg *d, u32 n_symbols)
{
	static u8 iq[9216 * 2];
	u32 s;

	memset(iq, 0x80, sizeof(iq));
	for (s = 0; s < n_symbols; s++) {
		u32 fed = 0;

		while (fed < 9216) {
			u32 chunk = (9216 - fed < 4096) ? 9216 - fed : 4096;

			CHECK(isdbt_oneseg_feed(d, iq + fed * 2, chunk) == 0);
			fed += chunk;
		}
	}
}

/* TMCC のフライホイール。ロック後に TMCC が 816 シンボル読めなくても、
 * 20 フレーム (4080 シンボル) までは取り直さず、前回の TMCC の設定の
 * ままデータ経路を進める。無信号を 10 フレーム分入れてから送信を再開し、
 * 取り直しが起きないことと TS が再開することを確かめる。さらに、
 * 3 回分のフライホイール窓を超える無信号では全取り直しが起き、送信の
 * 再開で再ロックすることを確かめる。 */
static void test_tmcc_flywheel(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ,
					    .frame_off = ISDBT_ONESEG_FRAME_OFF_AUTO };
	struct isdbt_oneseg *d = NULL;
	struct test_tx_data txd;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[4096 * 188];
	u32 total = 0, chunk;
	u32 before;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	/* 流れ A (シンボル 4 から): 自動取得でロックし、TS が出る。 */
	test_tx_data_init(&txd, 4);
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 4096 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	CHECK(total == 245);

	/* 10 フレーム (2040 シンボル) の無信号。816 シンボルを超えるが、
	 * フライホイールの 4080 シンボルには届かないため、取り直しは
	 * 起きない。無信号の長さはフレーム (204 シンボル) の倍数で、SP 位相
	 * (4 シンボル周期) も揃うため、再開した送信と復調器の枠は合う。 */
	feed_silence_symbols(d, 2040);
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("tmcc flywheel: lock after gap=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("tmcc flywheel: after gap: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u cfo=%.1f cfo_sw=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss,
	       stats.cfo_hz, stats.cfo_switches);
	CHECK(stats.cfo_switches == 0);
	CHECK(stats.flywheel_soft_reacq == 0);

	/* 送信を再開し、8 フレーム分入れる。TS が再開すること。 */
	before = stats.ts_packets;
	for (chunk = 0; chunk < 8; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 4096 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("tmcc flywheel: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u(rs=%u,miss=%u,bad=%u,q=%u,frm=%u) tei=%u cc_errors=%u cfo=%.1f cfo_sw=%u holds=%u soft=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss,
	       stats.sync_rs_fail, stats.sync_ts_miss, stats.sync_rs_bad,
	       stats.sync_queue_drop, stats.sync_frame_drop,
	       stats.tei, stats.cc_errors, stats.cfo_hz, stats.cfo_switches,
	       stats.flywheel_holds, stats.flywheel_soft_reacq);
	CHECK(stats.flywheel_holds >= 1);
	CHECK(stats.ts_packets > before);
	CHECK(stats.tei == 0);
	/* 途切れで失われた途中のパケットは、送信側の連番が続くため、
	 * 再開した最初のパケットで CC が 1 回だけ飛ぶ。合成送信は PID が
	 * 1 つだけのため、飛びは最大で 1 回である。フライホイールは CC の
	 * 追跡を残すため、この飛びは正しく数える。全取り直しでは cc_n が
	 * 0 に戻り、飛びは隠れる。 */
	CHECK(stats.cc_errors <= 1);
	CHECK(stats.sync_loss == stats.sync_rs_fail + stats.sync_ts_miss +
	      stats.sync_rs_bad + stats.sync_queue_drop + stats.sync_frame_drop);

	/* 65 フレーム (13260 シンボル) の無信号。フライホイールの窓
	 * (4080 シンボル) を 3 回超えるため、2 回のソフトな取り直しの後に
	 * 全取り直しが起きる。 */
	feed_silence_symbols(d, 13260);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("tmcc flywheel: after long gap: cfo_sw=%u holds=%u soft=%u sync_loss=%u\n",
	       stats.cfo_switches, stats.flywheel_holds, stats.flywheel_soft_reacq, stats.sync_loss);
	CHECK(stats.flywheel_soft_reacq == 2);
	CHECK(stats.cfo_switches >= 1);

	/* 送信を再開し、32 フレーム分入れる。取り直しから再ロックし、TS が
	 * 再開すること。SP 位相の試行 (最大 4 回 x 816 シンボル = 16 フ
	 * レーム) と TMCC の再読 (最大 2 フレーム) に加え、遅延線に残る
	 * 無信号のゴミでフレーム同期の試行が数フレーム失敗し、データの
	 * 満たしにも数フレームかかるため、最悪で 24 フレームほど要する。
	 * 24 フレームでは足りないことがあるため、32 フレーム入れる。 */
	before = stats.ts_packets;
	for (chunk = 0; chunk < 32; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 4096 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("tmcc flywheel: lock after long gap=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("tmcc flywheel: after long gap resume: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u(rs=%u,miss=%u,bad=%u,q=%u,frm=%u) tei=%u cc_errors=%u cfo=%.1f cfo_sw=%u holds=%u soft=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss,
	       stats.sync_rs_fail, stats.sync_ts_miss, stats.sync_rs_bad,
	       stats.sync_queue_drop, stats.sync_frame_drop,
	       stats.tei, stats.cc_errors, stats.cfo_hz, stats.cfo_switches,
	       stats.flywheel_holds, stats.flywheel_soft_reacq);
	CHECK(stats.ts_packets > before);
	CHECK(stats.tei == 0);
	/* 短い途切れと同じく、途切れで失われたパケットの分だけ CC が
	 * 1 回飛ぶ (合成送信は PID が 1 つだけのため、最大で 1 回)。 */
	CHECK(stats.cc_errors <= 1);
	CHECK(stats.sync_loss == stats.sync_rs_fail + stats.sync_ts_miss +
	      stats.sync_rs_bad + stats.sync_queue_drop + stats.sync_frame_drop);
	isdbt_oneseg_destroy(d);
}

/* フレームの途中から入れても、完全なフレームから TS が出ること。
 * 開始シンボルは 152 (152 % 4 == 0 のため、SP 位相の探索は不要)。
 * 慣らしの 2 フレームの後、フレーム 2 の途中 (シンボル 152) から入れる。 */
static void test_datapath_midstream(void)
{
	struct isdbt_oneseg_config cfg = { .sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ, .frame_off = 0 };
	struct isdbt_oneseg *d = NULL;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	struct isdbt_oneseg_stats stats;
	static u8 out[512 * 188];
	u32 total = 0, chunk;
	int n;

	CHECK(isdbt_oneseg_create(&d, &cfg) == 0);
	test_tx_data_init(&txd, 152);
	/* 6 フレーム分 (1224 シンボル) を 204 シンボルずつ入れては TS を取り出す。
	 * シンボル 152 から 1224 シンボル分を入れる (フレーム 2 の残り 52 +
	 * フレーム 3,4,5,6,7 + フレーム 8 の 152 シンボル)。フレーム 2 は
	 * 部分フレームとして捨てられ、フレーム 4 から出る。フレームは
	 * パケット列の切れ目でまとめて処理するため、最後のフレーム 6 はまだ
	 * 処理されず、フレーム 4,5 の 2*64 パケットのうち、バイトデインタリーブの
	 * 遅延で 11 TSP がまだ出ていないため、2*64 - 11 = 117 パケットになる。 */
	for (chunk = 0; chunk < 6; chunk++) {
		feed_data_symbols(d, &txd, 204);
		n = isdbt_oneseg_drain_ts(d, out + total * 188, 512 - total);
		CHECK(n >= 0);
		total += (u32)n;
	}
	CHECK(isdbt_oneseg_lock_state(d, &lock) == 0);
	printf("datapath midstream: lock=%d (expected %d)\n", (int)lock, (int)ISDBT_ONESEG_LOCKED);
	CHECK(lock == ISDBT_ONESEG_LOCKED);
	printf("datapath midstream: ts_packets=%u\n", total);
	CHECK(total == 117);
	test_check_ts_packets(out, total, 256);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("datapath midstream: symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u\n",
	       stats.symbols, stats.tmcc_frames, stats.ts_packets, stats.sync_loss, stats.tei,
	       stats.cc_errors);
	CHECK(stats.ts_packets == total);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);
	isdbt_oneseg_destroy(d);
}

int main(void)
{
	test_fft_vs_dft();
	test_fft_small();
	test_prbs();
	test_time_deint_delay();
	test_cp_timing();
	test_cp_freq();
	test_tmcc_parse();
	test_equalize();
	test_timing_error();
	test_demod_smoke();
	test_demod_phase_search();
	test_freq_table();
	test_viterbi();
	test_rs();
	test_datapath_roundtrip();
	test_datapath_cfo();
	test_datapath_dc();
	test_frame_sync_auto();
	test_frame_sync_reacquire();
	test_frame_sync_keep_frame();
	test_stats_reset();
	test_tmcc_flywheel();
	test_datapath_midstream();

	if (failures) {
		fprintf(stderr, "isdbt_oneseg_test: %d failure(s)\n", failures);
		return 1;
	}

	printf("isdbt_oneseg_test: all checks passed\n");
	return 0;
}
