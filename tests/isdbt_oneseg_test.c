// SPDX-License-Identifier: GPL-2.0-only
/*
 * isdbt_oneseg の単体試験。
 *
 * 検証するもの (すべて合成した入力で、実信号ではない):
 *   - FFT が naive DFT と一致すること (8192 点、float の誤差範囲で)
 *   - CP 相関が合成 OFDM シンボルの先頭を見つけること
 *   - TMCC の DBPSK 収集と 204 ビットのパース (層 A の値を含む)
 *   - SP によるチャンネル推定と等化 (既知のチャンネルを回復できること)
 *   - 復調器の端から端の動作 (合成シンボル列から TMCC_SYNC になること)
 *   - SP 位相の探索 (送信側のシンボル位相がずれていてもロックすること)
 *   - Viterbi/RS が未実装であること (-ENOSYS を返すこと)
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
	/* 全ビット 1 からの最初の 5 出力は、帰還 b9 ^ b0 の手計算で 1,1,1,1,1。
	 * 遷移後の状態も同じ手計算で確かめる。 */
	static const u16 expected_states[5] = { 0x3ff, 0x1ff, 0x4ff, 0x67f, 0x33f };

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
	CHECK(isdbt_oneseg_prbs_step(NULL) == 0);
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
 * のセグメント 0 の値 (等化の比較用) を返す。 */
static void make_freq_symbol(struct isdbt_oneseg_cplx *freq, u32 symbol_index,
			     const struct isdbt_oneseg_cplx *tmcc_phase, bool apply_channel,
			     struct isdbt_oneseg_cplx *tx_seg)
{
	float refs[36];
	u32 k, sp_i = 0;

	test_sp_refs(symbol_index, refs);
	for (k = 0; k < 8192; k++) {
		freq[k].re = 0.0f;
		freq[k].im = 0.0f;
	}
	for (k = 0; k < 432; k++) {
		u32 bin = test_bin(2592 + k);
		struct isdbt_oneseg_cplx v;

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
		} else {
			v.re = (test_rand() < 0.5) ? 1.0f : -1.0f;
			v.im = (test_rand() < 0.5) ? 1.0f : -1.0f;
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
	make_freq_symbol(freq, 0, tmcc_phase, false, NULL);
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

/* ------------------------------------------------------------------ */
/* TMCC パース                                                         */
/* ------------------------------------------------------------------ */

static void set_tmcc_field(u8 *bits, u32 first, u32 count, u32 value)
{
	u32 i;

	for (i = 0; i < count; i++)
		bits[first + i] = (u8)((value >> (count - 1 - i)) & 1u);
}

/* 層 A = QPSK/2/3/時間インタリーブ I=1/1 セグメント、部分受信ありの TMCC。 */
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
	set_tmcc_field(bits, 34, 3, 1); /* 層 A: I=1 (モード 3) */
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
	set_tmcc_field(bits, 74, 3, 1);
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
	CHECK(tmcc.layer_a.interleave == 1);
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
	make_freq_symbol(freq, 0, tmcc_phase, true, tx_seg);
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
	make_freq_symbol(freq, 1, tmcc_phase, false, tx_seg);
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
/* 復調器の端から端 (合成シンボル列)                                   */
/* ------------------------------------------------------------------ */

/* 送信側のシンボル生成器。TMCC の DBPSK 位相をシンボル間で引き継ぐ。 */
struct test_tx {
	u8 tmcc_bits[204];
	struct isdbt_oneseg_cplx tmcc_phase[4];
	u32 symbol_index; /* 送信側のシンボル番号 (SP 位相の基準) */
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
	make_freq_symbol(freq, tx->symbol_index, tx->tmcc_phase, false, NULL);
	make_time_symbol(time_sym, freq);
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
		int ri = (int)(127.5f + 127.5f * time_sym[i].re * scale + 0.5f);
		int qi = (int)(127.5f + 127.5f * time_sym[i].im * scale + 0.5f);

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

static void test_demod_smoke(void)
{
	struct isdbt_oneseg_config cfg = { ISDBT_ONESEG_OFDM_RATE_HZ };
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
	CHECK(tmcc.layer_a.interleave == 1);
	CHECK(tmcc.layer_a.segments == 1);
	CHECK(tmcc.partial_current == true);
	CHECK(isdbt_oneseg_stats(d, &stats) == 0);
	printf("demod smoke: symbols=%u tmcc_frames=%u ts_packets=%u\n", stats.symbols,
	       stats.tmcc_frames, stats.ts_packets);
	CHECK(stats.symbols == 2500);
	CHECK(stats.tmcc_frames >= 1);
	CHECK(stats.ts_packets == 0);

	/* データ経路は未実装のため、TS は出ない。 */
	CHECK(isdbt_oneseg_drain_ts(d, out, 1) == -ENOSYS);
	CHECK(isdbt_oneseg_drain_ts(NULL, out, 1) == -EINVAL);
	CHECK(isdbt_oneseg_stats(d, NULL) == -EINVAL);

	isdbt_oneseg_destroy(d);
	isdbt_oneseg_destroy(NULL);
}

/* SP 位相が 2 ずれた送信でも、位相の探索でロックすること。 */
static void test_demod_phase_search(void)
{
	struct isdbt_oneseg_config cfg = { ISDBT_ONESEG_OFDM_RATE_HZ };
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
/* 未実装のデータ経路                                                  */
/* ------------------------------------------------------------------ */

static void test_stubs(void)
{
	u8 out[188];
	u32 out_len = 0;

	CHECK(isdbt_oneseg_viterbi_decode(NULL, 0, out, &out_len) == -ENOSYS);
	CHECK(isdbt_oneseg_rs_correct(NULL, out) == -ENOSYS);
}

int main(void)
{
	test_fft_vs_dft();
	test_fft_small();
	test_prbs();
	test_cp_timing();
	test_tmcc_parse();
	test_equalize();
	test_demod_smoke();
	test_demod_phase_search();
	test_stubs();

	if (failures) {
		fprintf(stderr, "isdbt_oneseg_test: %d failure(s)\n", failures);
		return 1;
	}

	printf("isdbt_oneseg_test: all checks passed\n");
	return 0;
}
