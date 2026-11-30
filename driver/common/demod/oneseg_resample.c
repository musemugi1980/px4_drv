// SPDX-License-Identifier: GPL-2.0-only
/*
 * ISDB-T ワンセグ用の標本レート変換 (oneseg_resample.c)
 *
 * ホスト専用の層。浮動小数点を使うため、カーネルモジュールへ組み込めない
 * (driver/Kbuild へ追加しないこと。下の #error が誤った追加を止める)。
 *
 * 2.4 MS/s から OFDM レート (512/63 MHz) への 640/189 変換を、ポリ
 * フェーズ FIR で行う。係数は Kaiser 窓 (β=5.0) の窓付き sinc で、
 * scipy.signal.resample_poly の既定の設計 (half_len = 10 x 640、
 * 遮断 1.2 MHz) と同じにし、オフライン試験の再標本化と一致させる。
 * 係数は生成時に double で計算し、直流の利得が 1 になるよう正規化
 * する (scipy の firwin が直流利得 1 へ正規化するのと同じ)。
 *
 * 出力 m は、中心の入力標本を m x 189/640 とし、その前後 10 入力標本
 * 分の窓で作る。係数の中心は 6400 番目で、出力の式は
 *   y[m] = Σ_j h[p + 640j] x[n0 - j]
 *   (r = m x 189 + 6400、n0 = r/640、p = r mod 640)
 * となる。フィルタが中心対称のため正味の遅延はなく、インパルスは
 * 出力 100 x 640/189 番目に現れる (scipy と同じアライメント)。
 * 入力列の先頭と末尾の外側はゼロとみなす。
 */

#include "oneseg_resample.h"

#ifdef __KERNEL__
#error "oneseg_resample は浮動小数点を使うホスト専用の層のため、カーネルモジュールへ組み込めません (driver/Kbuild へ追加しないでください)。"
#endif

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 入力の履歴は、出力 1 標本が使う 21 タップ分より十分に大きい 128 ペア
 * のリングバッファにためる。process() は入力を 32 ペアずつの小分けで
 * 入れ、小分けのたびに出せる出力を出すため、出す時点での中心の入力
 * 標本は常に入力の末尾から 52 ペア以内にあり、128 ペアの履歴で足りる。
 * 出力の中心は入力 1 ペアあたり 189/640 しか進まないため、使う最古の
 * 標本は常に入力の末尾から 21 ペア以内にある。 */
#define RESAMPLE_HIST_PAIRS 128
/* process() が一度に入れる入力の小分け (ペア数)。履歴の上限
 * (128 - 20 = 108) より十分に小さい。 */
#define RESAMPLE_FEED_CHUNK_PAIRS 32

struct oneseg_resample {
	float *coef; /* 12801 タップの係数 */
	float hist[2 * RESAMPLE_HIST_PAIRS]; /* I/Q 交互の入力履歴 */
	u64 in_total; /* 入れた入力ペア数 */
	u64 out_total; /* 出した出力ペア数 */
};

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Kaiser 窓の β。scipy.signal.resample_poly の既定と同じ 5.0。 */
#define RESAMPLE_KAISER_BETA 5.0

/* 第 1 種変形 Bessel 関数 I0(x)。x <= 5 の範囲で、級数は十数項で
 * double の精度まで収束する。 */
static double resample_bessel_i0(double x)
{
	double sum = 1.0, term = 1.0, x2 = x * x / 4.0;
	int k;

	for (k = 1; k < 40; k++) {
		term *= x2 / ((double)k * (double)k);
		sum += term;
		if (term < 1e-16 * sum)
			break;
	}
	return sum;
}

/* 係数を生成する。sinc((k-D)/640) に Kaiser 窓を掛け、直流の利得が
 * 1 になるよう係数の和で割る。scipy の firwin(12801, 1/640,
 * kaiser 5.0) x 640 と、倍精度の誤差の範囲で一致する。 */
static void resample_make_coef(float *coef)
{
	double i0_beta = resample_bessel_i0(RESAMPLE_KAISER_BETA);
	double norm = 0.0;
	int k;

	for (k = 0; k < ONESEG_RESAMPLE_TAPS; k++) {
		double d = (double)(k - ONESEG_RESAMPLE_HALF_LEN);
		double arg = d / (double)ONESEG_RESAMPLE_UP;
		double s = (arg == 0.0) ? 1.0 :
			sin(M_PI * arg) / (M_PI * arg);
		double x = d / (double)ONESEG_RESAMPLE_HALF_LEN;
		double w = resample_bessel_i0(RESAMPLE_KAISER_BETA *
			sqrt(1.0 - x * x)) / i0_beta;

		coef[k] = (float)(s * w);
		/* 直流の利得の正規化は、係数の和を 640 で割った値で行う。
		 * 窓なしの sinc の和が 640 になるため、この値は 1 に近い。 */
		norm += s * w / (double)ONESEG_RESAMPLE_UP;
	}
	for (k = 0; k < ONESEG_RESAMPLE_TAPS; k++)
		coef[k] = (float)((double)coef[k] / norm);
}

int oneseg_resample_create(struct oneseg_resample **out)
{
	struct oneseg_resample *r;

	if (!out)
		return -EINVAL;
	r = calloc(1, sizeof(*r));
	if (!r)
		return -ENOMEM;
	r->coef = malloc(sizeof(float) * ONESEG_RESAMPLE_TAPS);
	if (!r->coef) {
		free(r);
		return -ENOMEM;
	}
	resample_make_coef(r->coef);
	*out = r;
	return 0;
}

void oneseg_resample_destroy(struct oneseg_resample *r)
{
	if (!r)
		return;
	free(r->coef);
	free(r);
}

void oneseg_resample_reset(struct oneseg_resample *r)
{
	if (!r)
		return;
	memset(r->hist, 0, sizeof(r->hist));
	r->in_total = 0;
	r->out_total = 0;
}

void oneseg_resample_counts(const struct oneseg_resample *r,
			    u64 *in_total, u64 *out_total)
{
	if (!r)
		return;
	if (in_total)
		*in_total = r->in_total;
	if (out_total)
		*out_total = r->out_total;
}

/* 入力列の idx 番目の標本を返す。列の外側 (まだ入っていない末尾と、
 * 先頭より前) はゼロとみなす。 */
static void resample_get(const struct oneseg_resample *r, s64 idx,
			 float *re, float *im)
{
	u64 slot;

	if (idx < 0 || idx >= (s64)r->in_total) {
		*re = 0.0f;
		*im = 0.0f;
		return;
	}
	slot = (u64)idx & (RESAMPLE_HIST_PAIRS - 1);
	*re = r->hist[2 * slot];
	*im = r->hist[2 * slot + 1];
}

/* 出力 1 ペアを作る。idx が in_total 未満のときにだけ呼ぶ。 */
static void resample_one(const struct oneseg_resample *r, u64 out_idx,
			 float *re, float *im)
{
	u64 rr = out_idx * ONESEG_RESAMPLE_DOWN + ONESEG_RESAMPLE_HALF_LEN;
	u64 n0 = rr / ONESEG_RESAMPLE_UP;
	u64 p = rr % ONESEG_RESAMPLE_UP;
	int j_max = (int)((ONESEG_RESAMPLE_TAPS - 1 - p) / ONESEG_RESAMPLE_UP);
	float acc_re = 0.0f, acc_im = 0.0f;
	int j;

	for (j = 0; j <= j_max; j++) {
		float h = r->coef[p + (u64)j * ONESEG_RESAMPLE_UP];
		float x_re, x_im;

		resample_get(r, (s64)n0 - j, &x_re, &x_im);
		acc_re += h * x_re;
		acc_im += h * x_im;
	}
	*re = acc_re;
	*im = acc_im;
}

/* 次の出力の中心の入力標本が入り済みかどうか。 */
static bool resample_next_ready(const struct oneseg_resample *r)
{
	u64 rr = r->out_total * ONESEG_RESAMPLE_DOWN + ONESEG_RESAMPLE_HALF_LEN;

	return (rr / ONESEG_RESAMPLE_UP) < r->in_total;
}

int oneseg_resample_process(struct oneseg_resample *r, const float *in,
			    u32 nin, float *out, u32 out_cap, u32 *n_out)
{
	u32 pos = 0, n = 0;

	if (!r || !n_out)
		return -EINVAL;
	if (nin > 0 && !in)
		return -EINVAL;
	if (out_cap > 0 && !out)
		return -EINVAL;
	*n_out = 0;
	/* 出す分は、今回の入力で中心が入る出力が最大で
	 * ceil(nin x 640/189) + 1 個になる。out_cap が足りなければ、
	 * 入力を入れる前に -ENOSPC を返す。途中で入力を入れてから
	 * 出し切れないと、出し残した出力の履歴が後の入力で上書き
	 * されてしまうため、入れる前に足りることを確認する。 */
	if (nin > 0 && out_cap <
	    (u32)(((u64)nin * ONESEG_RESAMPLE_UP +
		   (ONESEG_RESAMPLE_DOWN - 1)) / ONESEG_RESAMPLE_DOWN) + 1)
		return -ENOSPC;
	/* 入力は 32 ペアずつの小分けで入れ、小分けのたびに出せる出力を
	 * 出す。まとめて入れてから出すと、出す時点では履歴 (128 ペア)
	 * より古い入力が必要になり、正しい標本が読めなくなる。 */
	while (pos < nin) {
		u32 c = nin - pos;
		u32 k;

		if (c > RESAMPLE_FEED_CHUNK_PAIRS)
			c = RESAMPLE_FEED_CHUNK_PAIRS;
		for (k = 0; k < c; k++) {
			u64 slot = r->in_total & (RESAMPLE_HIST_PAIRS - 1);

			r->hist[2 * slot] = in[2 * (pos + k)];
			r->hist[2 * slot + 1] = in[2 * (pos + k) + 1];
			r->in_total++;
		}
		pos += c;
		while (n < out_cap && resample_next_ready(r)) {
			resample_one(r, r->out_total, &out[2 * n],
				     &out[2 * n + 1]);
			r->out_total++;
			n++;
		}
	}
	*n_out = n;
	return 0;
}

int oneseg_resample_flush(struct oneseg_resample *r, float *out,
			  u32 out_cap, u32 *n_out)
{
	u64 total;
	u32 n = 0;

	if (!r || !n_out)
		return -EINVAL;
	if (out_cap > 0 && !out)
		return -EINVAL;
	*n_out = 0;
	/* 総出力は ceil(in_total x 640/189)。末尾の外側はゼロとみなす
	 * ため、中心が入力の末尾を過ぎた出力も作る。 */
	total = (r->in_total * ONESEG_RESAMPLE_UP +
		 (ONESEG_RESAMPLE_DOWN - 1)) / ONESEG_RESAMPLE_DOWN;
	while (n < out_cap && r->out_total < total) {
		resample_one(r, r->out_total, &out[2 * n], &out[2 * n + 1]);
		r->out_total++;
		n++;
	}
	*n_out = n;
	return 0;
}
