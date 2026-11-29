// SPDX-License-Identifier: GPL-2.0-only
/*
 * ISDB-T ワンセグのソフトウェア復調器 (isdbt_oneseg.c)
 *
 * ホスト専用の層。浮動小数点を使うため、カーネルモジュールへ組み込めない
 * (driver/Kbuild へ追加しないこと。下の #error が誤った追加を止める)。
 * 復調器は USB を直接呼ばず、feed() へ渡された標本だけから処理するため、
 * 記録した IQ からのオフライン試験ができる。
 *
 * パイプライン (この段階で動く範囲):
 *   feed() -> CP 相関でシンボルタイミング -> FFT (8192) -> SP による
 *   チャンネル推定と等化 -> TMCC の DBPSK 復号と 204 ビットのパース
 *   -> (ここまで。Viterbi/デインタリーブ/RS は未実装で -ENOSYS)
 *
 * 検証が残る仮定は isdbt_oneseg.h の冒頭にまとめてある。特に、SP の
 * 位置と参照値、TMCC の位相基準は、記録した IQ と照合するまで、規格の
 * 読み取りからの仮定である。
 */

#include "isdbt_oneseg.h"

#ifdef __KERNEL__
#error "isdbt_oneseg は浮動小数点を使うホスト専用の層のため、カーネルモジュールへ組み込めません (driver/Kbuild へ追加しないでください)。"
#endif

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define ONESEG_PI 3.14159265358979323846f

/* 復調器が一度にためる入力の上限 (4 シンボル分)。タイミング取得に
 * 必要な 2 シンボルを満たし、USB のバルク転送の 1 回分より十分に大きい。 */
#define ONESEG_BUF_SYMBOLS 4

/* TMCC フレームが読めないままこのシンボル数を超えたら、同期を取り直す。
 * 816 = 204 x 4。最初のフレームは B0 の基準が無いため 2 フレーム目で
 * 初めて読め (408 シンボル目)、ビット誤りで逃したときの 3 フレーム目
 * (815 シンボル目) まで余裕を持たせて 4 フレーム分としている。 */
#define ONESEG_SYNC_RETRY_SYMBOLS 816

/* SP の推定値が 0 に近いとき、等化の分母が 0 になるのを避ける下限。 */
#define ONESEG_CH_MIN_MAG2 1e-12f

const u16 isdbt_oneseg_tmcc_carriers[4] = { 101, 131, 286, 349 };

/* チャンネルキャリア番号 (0..5616) から FFT のビン番号へ。
 * 5617 キャリアは DC を中心に対称に並び、チャンネルキャリア 2808 が DC。 */
static u32 oneseg_bin(u32 channel_carrier)
{
	return (channel_carrier + ISDBT_ONESEG_FFT_SIZE - ISDBT_ONESEG_DC_CARRIER) %
	       ISDBT_ONESEG_FFT_SIZE;
}

int isdbt_oneseg_fft(struct isdbt_oneseg_cplx *x, u32 n, bool inverse)
{
	u32 i, j, len, half;
	float ang, wpr, wpi;

	if (!x || n < 2 || (n & (n - 1)))
		return -EINVAL;

	/* ビット反転並べ替え */
	for (i = 1, j = 0; i < n; i++) {
		u32 bit = n >> 1;

		for (; j & bit; bit >>= 1)
			j ^= bit;
		j ^= bit;
		if (i < j) {
			struct isdbt_oneseg_cplx tmp = x[i];

			x[i] = x[j];
			x[j] = tmp;
		}
	}

	/* 段ごとの回転因子は漸化式で求める (段あたりの cosf/sinf を 1 回だけにする)。 */
	for (len = 2; len <= n; len <<= 1) {
		ang = 2.0f * ONESEG_PI / (float)len * (inverse ? 1.0f : -1.0f);
		wpr = cosf(ang);
		wpi = sinf(ang);
		half = len >> 1;
		for (i = 0; i < n; i += len) {
			float wr = 1.0f, wi = 0.0f;

			for (j = 0; j < half; j++) {
				struct isdbt_oneseg_cplx u = x[i + j];
				struct isdbt_oneseg_cplx v = x[i + j + half];
				float vr = v.re * wr - v.im * wi;
				float vi = v.re * wi + v.im * wr;
				float wtemp;

				x[i + j].re = u.re + vr;
				x[i + j].im = u.im + vi;
				x[i + j + half].re = u.re - vr;
				x[i + j + half].im = u.im - vi;
				wtemp = wr;
				wr = wr * wpr - wi * wpi;
				wi = wtemp * wpi + wi * wpr;
			}
		}
	}

	if (inverse) {
		for (i = 0; i < n; i++) {
			x[i].re /= (float)n;
			x[i].im /= (float)n;
		}
	}
	return 0;
}

/* CP 相関の大きさの 2 乗。オフセット o の CP (1024 標本) と、その
 * 8192 標本後の複製との相関。DC 成分 (mre, mim) を引いてから求める。 */
static float oneseg_cp_corr(const struct isdbt_oneseg_cplx *x, u32 o, float mre, float mim)
{
	float re = 0.0f, im = 0.0f;
	u32 i;

	for (i = 0; i < ISDBT_ONESEG_CP_LEN; i++) {
		float a_re = x[o + i].re - mre, a_im = x[o + i].im - mim;
		float b_re = x[o + i + ISDBT_ONESEG_FFT_SIZE].re - mre;
		float b_im = x[o + i + ISDBT_ONESEG_FFT_SIZE].im - mim;

		/* conj(a) * b */
		re += a_re * b_re + a_im * b_im;
		im += a_re * b_im - a_im * b_re;
	}
	return re * re + im * im;
}

int isdbt_oneseg_cp_timing(const struct isdbt_oneseg_cplx *x, u32 len, u32 *offset)
{
	double mre = 0.0, mim = 0.0, mp = 0.0;
	float thresh2, best_mag = -1.0f;
	u32 i, o, best = 0;

	if (!x || !offset || len < ISDBT_ONESEG_SYMBOL_LEN)
		return -EINVAL;

	/* バッファの平均 (DC 成分) と、DC を除いた平均電力を求める。 */
	for (i = 0; i < len; i++) {
		mre += (double)x[i].re;
		mim += (double)x[i].im;
	}
	mre /= (double)len;
	mim /= (double)len;
	for (i = 0; i < len; i++) {
		double dr = (double)x[i].re - mre;
		double di = (double)x[i].im - mim;

		mp += dr * dr + di * di;
	}
	mp /= (double)len;

	/* 真の境界での相関は、CP 長 x 平均電力にほぼ等しい。しきい値を
	 * その 80% とすると、どのシンボルの境界も超え、雑音は超えない。
	 * 最大値との比ではなく平均電力との比で決めるのは、最初のシンボル
	 * が後のシンボルより少し弱いだけでは見逃さないためである。
	 * 最初にしきい値を超えたオフセットを返すことで、最も早いシンボル
	 * 境界を選び、シンボルを飛ばさない。超える位置は真の境界より
	 * 数百標本ほど手前になるが、CP の範囲内の巡回シフトであり、
	 * SP による等化で吸収される。 */
	thresh2 = 0.8f * (float)ISDBT_ONESEG_CP_LEN * (float)mp;
	thresh2 *= thresh2;
	for (o = 0; o + ISDBT_ONESEG_SYMBOL_LEN <= len; o++) {
		float mag = oneseg_cp_corr(x, o, (float)mre, (float)mim);

		if (mag > best_mag) {
			best_mag = mag;
			best = o;
		}
		if (mag >= thresh2) {
			*offset = o;
			return 0;
		}
	}
	/* しきい値を超える位置が無ければ、最大の相関を持つオフセットを返す。 */
	*offset = best;
	return 0;
}

bool isdbt_oneseg_is_sp(u32 seg_carrier, u32 symbol_index)
{
	if (seg_carrier >= ISDBT_ONESEG_SEG_CARRIERS)
		return false;
	/* SP は 12 キャリア間隔で、シンボルごとに 3 キャリアずつ回転する。 */
	return (seg_carrier % 12) == 3 * (symbol_index % 4);
}

u8 isdbt_oneseg_prbs_step(u16 *state)
{
	u16 s;
	u8 out, fb;

	if (!state)
		return 0;
	s = *state;
	out = (u8)(s & 1u);
	/* g(x) = x^11 + x^9 + 1 の帰還: 新しいビットは b9 ^ b0。 */
	fb = (u8)(((s >> 9) ^ s) & 1u);
	*state = (u16)((s >> 1) | ((u16)fb << 10));
	return out;
}

/* セグメント 0 の SP 36 個の参照値 (+1/-1) を求める。PRBS はシンボル
 * ごとに全ビット 1 から全帯域を走査して生成する (STD-B31 3.13.1 の
 * Table 3-16 の注記と同じ生成方法)。SP の位置だけがシンボルで回転する。 */
static int oneseg_sp_refs(u32 symbol_index, float *refs)
{
	u16 state = 0x7ff;
	u32 carrier, n = 0;

	for (carrier = 0; carrier <= ISDBT_ONESEG_SEGMENT0_FIRST + ISDBT_ONESEG_SEG_CARRIERS - 1;
	     carrier++) {
		u8 bit = isdbt_oneseg_prbs_step(&state);

		if (carrier >= ISDBT_ONESEG_SEGMENT0_FIRST) {
			u32 seg = carrier - ISDBT_ONESEG_SEGMENT0_FIRST;

			if (isdbt_oneseg_is_sp(seg, symbol_index)) {
				if (n >= 36)
					return -EINVAL;
				/* Wi = 0 を +1、Wi = 1 を -1 とする。 */
				refs[n++] = (bit == 0) ? 1.0f : -1.0f;
			}
		}
	}
	return (n == 36) ? 0 : -EINVAL;
}

int isdbt_oneseg_equalize(const struct isdbt_oneseg_cplx *fft_out, u32 symbol_index,
			  struct isdbt_oneseg_cplx *seg_out)
{
	float refs[36];
	struct isdbt_oneseg_cplx h_sp[36];
	u32 sp_carrier[36];
	u32 i, k, n = 0;
	int rc;

	if (!fft_out || !seg_out)
		return -EINVAL;
	rc = oneseg_sp_refs(symbol_index, refs);
	if (rc)
		return rc;
	for (k = 0; k < ISDBT_ONESEG_SEG_CARRIERS; k++) {
		if (isdbt_oneseg_is_sp(k, symbol_index))
			sp_carrier[n++] = k;
	}
	if (n != 36)
		return -EINVAL;

	/* SP 位置のチャンネル推定値 H = 受信値 / 参照値 (参照値は ±1)。 */
	for (i = 0; i < 36; i++) {
		u32 bin = oneseg_bin(ISDBT_ONESEG_SEGMENT0_FIRST + sp_carrier[i]);

		h_sp[i].re = fft_out[bin].re * refs[i];
		h_sp[i].im = fft_out[bin].im * refs[i];
	}

	/* 線形補間で全キャリアの H を求め、受信値を H で割って等化する。
	 * 両端の外側は端の推定値をそのまま使う。 */
	for (k = 0; k < ISDBT_ONESEG_SEG_CARRIERS; k++) {
		struct isdbt_oneseg_cplx h;
		u32 bin = oneseg_bin(ISDBT_ONESEG_SEGMENT0_FIRST + k);
		float denom;

		if (k <= sp_carrier[0]) {
			h = h_sp[0];
		} else if (k >= sp_carrier[35]) {
			h = h_sp[35];
		} else {
			u32 j = 0;
			float t;

			while (j < 35 && sp_carrier[j + 1] < k)
				j++;
			t = (float)(k - sp_carrier[j]) /
			    (float)(sp_carrier[j + 1] - sp_carrier[j]);
			h.re = h_sp[j].re + t * (h_sp[j + 1].re - h_sp[j].re);
			h.im = h_sp[j].im + t * (h_sp[j + 1].im - h_sp[j].im);
		}
		denom = h.re * h.re + h.im * h.im;
		if (denom < ONESEG_CH_MIN_MAG2) {
			seg_out[k].re = 0.0f;
			seg_out[k].im = 0.0f;
		} else {
			seg_out[k].re = (fft_out[bin].re * h.re + fft_out[bin].im * h.im) / denom;
			seg_out[k].im = (fft_out[bin].im * h.re - fft_out[bin].re * h.im) / denom;
		}
	}
	return 0;
}

/* TMCC のビット列から count ビットを MSB から読む。 */
static u32 oneseg_tmcc_field(const u8 *bits, u32 first, u32 count)
{
	u32 v = 0, i;

	for (i = 0; i < count; i++)
		v = (v << 1) | bits[first + i];
	return v;
}

/* 13 ビットの階層パラメータを読む。値の表は STD-B31 Table 3-28/3-29/3-30。 */
static void oneseg_layer_parse(const u8 *bits, u32 first, struct isdbt_oneseg_layer *layer)
{
	static const int rate_num[8] = { 1, 2, 3, 5, 7, 0, 0, 0 };
	static const int rate_den[8] = { 2, 3, 4, 6, 8, 0, 0, 0 };
	static const int il_mode3[8] = { 0, 1, 2, 4, -1, -1, -1, -1 };
	u32 mod = oneseg_tmcc_field(bits, first, 3);
	u32 rate = oneseg_tmcc_field(bits, first + 3, 3);
	u32 il = oneseg_tmcc_field(bits, first + 6, 3);
	u32 seg = oneseg_tmcc_field(bits, first + 9, 4);

	layer->modulation = (int)mod;
	layer->code_rate_num = rate_num[rate];
	layer->code_rate_den = rate_den[rate];
	layer->interleave = il_mode3[il];
	layer->segments = (int)seg;
}

int isdbt_oneseg_tmcc_parse(const u8 *bits, struct isdbt_oneseg_tmcc *tmcc)
{
	u32 sync;

	if (!bits || !tmcc)
		return -EINVAL;
	sync = oneseg_tmcc_field(bits, 1, 16);
	if (sync != ISDBT_ONESEG_TMCC_SYNC_W0 && sync != ISDBT_ONESEG_TMCC_SYNC_W1)
		return -EAGAIN;
	tmcc->sync_word = (u16)sync;
	tmcc->segment_type = (u8)oneseg_tmcc_field(bits, 17, 3);
	tmcc->system_id = (u8)oneseg_tmcc_field(bits, 20, 2);
	tmcc->switching_indicator = (u8)oneseg_tmcc_field(bits, 22, 4);
	tmcc->ews_flag = bits[26] != 0;
	tmcc->partial_current = bits[27] != 0;
	tmcc->partial_next = bits[67] != 0;
	oneseg_layer_parse(bits, 28, &tmcc->layer_a);
	oneseg_layer_parse(bits, 41, &tmcc->layer_b);
	oneseg_layer_parse(bits, 54, &tmcc->layer_c);
	/* BCH のパリティ検査は未実装のため、parity_checked は false のまま。 */
	tmcc->parity_checked = false;
	return 0;
}

int isdbt_oneseg_viterbi_decode(const u8 *bits, u32 nbits, u8 *out, u32 *out_len)
{
	(void)bits;
	(void)nbits;
	(void)out;
	(void)out_len;
	/* 拘束長 7 の Viterbi は未実装。成功のふりをしない。 */
	return -ENOSYS;
}

int isdbt_oneseg_rs_correct(const u8 *packet204, u8 *packet188)
{
	(void)packet204;
	(void)packet188;
	/* RS(204,188) は未実装。成功のふりをしない。 */
	return -ENOSYS;
}

struct isdbt_oneseg_tmcc_collect {
	struct isdbt_oneseg_cplx prev[4]; /* 前シンボルの TMCC キャリア値 */
	bool prev_valid;
	u8 win[ISDBT_ONESEG_TMCC_BITS]; /* 直近 204 ビットのスライディングウィンドウ */
	u32 win_pos; /* 次に書く位置 */
	u32 bits_collected; /* 集めたビット数 (204 未満は同期探索をしない) */
	u32 disagreements; /* 多数決が 2-2 になった回数 */
};

struct isdbt_oneseg {
	float sample_rate;
	struct isdbt_oneseg_cplx *sample_buf;
	u32 buf_len;
	bool timed;
	u32 symbol_start;
	u32 symbol_index;
	u32 symbols_since_tmcc; /* 最後に TMCC を読めてからのシンボル数 */
	u32 sp_phase_offset; /* SP 位相のずれの候補 (0..3)。TMCC が読めないまま
				* 3 フレーム分を超えたら次の候補へ進む。 */
	struct isdbt_oneseg_cplx *fft_buf;
	struct isdbt_oneseg_cplx *seg_buf;
	struct isdbt_oneseg_tmcc_collect tmcc;
	struct isdbt_oneseg_tmcc tmcc_last;
	bool tmcc_valid;
	enum isdbt_oneseg_lock lock;
	struct isdbt_oneseg_stats stats;
};

/* 同期状態だけを捨てて取り直す。入力の欠落やチャンネル切り替えの後、
 * 古い同期や TMCC の途中経過を次へ引き継がないための処理。 */
static void oneseg_reset_sync(struct isdbt_oneseg *d)
{
	d->timed = false;
	d->symbol_start = 0;
	d->symbol_index = 0;
	d->symbols_since_tmcc = 0;
	memset(&d->tmcc, 0, sizeof(d->tmcc));
	d->tmcc_valid = false;
	d->lock = ISDBT_ONESEG_UNLOCKED;
}

int isdbt_oneseg_create(struct isdbt_oneseg **out, const struct isdbt_oneseg_config *cfg)
{
	struct isdbt_oneseg *d;
	float rate;

	if (!out || !cfg)
		return -EINVAL;
	rate = cfg->sample_rate;
	/* 2.4 MS/s など OFDM レート以外は、デシメーションが未実装のため受け付けない。 */
	if (rate < ISDBT_ONESEG_OFDM_RATE_HZ * 0.9999f ||
	    rate > ISDBT_ONESEG_OFDM_RATE_HZ * 1.0001f)
		return -EINVAL;
	d = calloc(1, sizeof(*d));
	if (!d)
		return -ENOMEM;
	d->sample_buf = malloc(sizeof(*d->sample_buf) * ISDBT_ONESEG_SYMBOL_LEN * ONESEG_BUF_SYMBOLS);
	d->fft_buf = malloc(sizeof(*d->fft_buf) * ISDBT_ONESEG_FFT_SIZE);
	d->seg_buf = malloc(sizeof(*d->seg_buf) * ISDBT_ONESEG_SEG_CARRIERS);
	if (!d->sample_buf || !d->fft_buf || !d->seg_buf) {
		isdbt_oneseg_destroy(d);
		return -ENOMEM;
	}
	d->sample_rate = rate;
	*out = d;
	return 0;
}

void isdbt_oneseg_destroy(struct isdbt_oneseg *d)
{
	if (!d)
		return;
	free(d->sample_buf);
	free(d->fft_buf);
	free(d->seg_buf);
	free(d);
}

/* 1 シンボル分の等化済みセグメントから TMCC ビットを 1 個集める。
 * 4 本の TMCC キャリアは同じビットを運ぶため、多数決で 1 ビットにする。
 * DBPSK のため、位相の変化が π に近ければ 1、0 に近ければ 0。 */
static void oneseg_tmcc_collect(struct isdbt_oneseg *d, const struct isdbt_oneseg_cplx *seg)
{
	u32 i, votes = 0;
	int bit;

	if (!d->tmcc.prev_valid) {
		for (i = 0; i < 4; i++)
			d->tmcc.prev[i] = seg[isdbt_oneseg_tmcc_carriers[i]];
		d->tmcc.prev_valid = true;
		return;
	}
	for (i = 0; i < 4; i++) {
		struct isdbt_oneseg_cplx cur = seg[isdbt_oneseg_tmcc_carriers[i]];
		struct isdbt_oneseg_cplx prev = d->tmcc.prev[i];
		float re = prev.re * cur.re + prev.im * cur.im; /* Re(conj(prev) * cur) */

		if (re < 0)
			votes++;
		d->tmcc.prev[i] = cur;
	}
	if (votes == 2) {
		/* 2-2 は判定不能。0 として集め、disagreements を数える。 */
		d->tmcc.disagreements++;
		bit = 0;
	} else {
		bit = (votes >= 3) ? 1 : 0;
	}
	d->tmcc.win[d->tmcc.win_pos] = (u8)bit;
	d->tmcc.win_pos = (d->tmcc.win_pos + 1) % ISDBT_ONESEG_TMCC_BITS;
	if (d->tmcc.bits_collected < ISDBT_ONESEG_TMCC_BITS)
		d->tmcc.bits_collected++;
	if (d->tmcc.bits_collected < ISDBT_ONESEG_TMCC_BITS)
		return;
	/* 直近 204 ビットの B1..B16 が同期語か調べる。 */
	{
		u8 frame[ISDBT_ONESEG_TMCC_BITS];
		u32 j;
		struct isdbt_oneseg_tmcc parsed;

		for (j = 0; j < ISDBT_ONESEG_TMCC_BITS; j++)
			frame[j] = d->tmcc.win[(d->tmcc.win_pos + j) % ISDBT_ONESEG_TMCC_BITS];
		if (isdbt_oneseg_tmcc_parse(frame, &parsed) == 0) {
			d->tmcc_last = parsed;
			d->tmcc_valid = true;
			d->lock = ISDBT_ONESEG_TMCC_SYNC;
			d->stats.tmcc_frames++;
			d->symbols_since_tmcc = 0;
		}
	}
}

int isdbt_oneseg_feed(struct isdbt_oneseg *d, const u8 *iq, u32 npairs)
{
	u32 i;

	if (!d || !iq)
		return -EINVAL;

	/* 1 回の入力がバッファより大きい場合は、末尾だけを使う。 */
	if (npairs > ISDBT_ONESEG_SYMBOL_LEN * ONESEG_BUF_SYMBOLS) {
		iq += 2 * (npairs - ISDBT_ONESEG_SYMBOL_LEN * ONESEG_BUF_SYMBOLS);
		npairs = ISDBT_ONESEG_SYMBOL_LEN * ONESEG_BUF_SYMBOLS;
		oneseg_reset_sync(d);
		d->buf_len = 0;
	}
	/* 入れる分だけ古いシンボルを捨てる。途切れたため同期状態は取り直す。 */
	while (d->buf_len + npairs > ISDBT_ONESEG_SYMBOL_LEN * ONESEG_BUF_SYMBOLS) {
		if (d->buf_len < ISDBT_ONESEG_SYMBOL_LEN)
			break;
		memmove(d->sample_buf, d->sample_buf + ISDBT_ONESEG_SYMBOL_LEN,
			sizeof(*d->sample_buf) * (d->buf_len - ISDBT_ONESEG_SYMBOL_LEN));
		d->buf_len -= ISDBT_ONESEG_SYMBOL_LEN;
		oneseg_reset_sync(d);
	}
	for (i = 0; i < npairs; i++) {
		d->sample_buf[d->buf_len].re = ((float)iq[2 * i] - 127.5f) / 127.5f;
		d->sample_buf[d->buf_len].im = ((float)iq[2 * i + 1] - 127.5f) / 127.5f;
		d->buf_len++;
	}

	/* タイミング未取得で 2 シンボル分たまったら CP 相関で探す。 */
	if (!d->timed && d->buf_len >= 2 * ISDBT_ONESEG_SYMBOL_LEN) {
		u32 off = 0;

		if (isdbt_oneseg_cp_timing(d->sample_buf, d->buf_len, &off) == 0) {
			d->symbol_start = off;
			d->timed = true;
		}
	}

	/* たまったシンボルを処理する。 */
	while (d->timed && d->buf_len - d->symbol_start >= ISDBT_ONESEG_SYMBOL_LEN) {
		memcpy(d->fft_buf, d->sample_buf + d->symbol_start + ISDBT_ONESEG_CP_LEN,
		       sizeof(*d->fft_buf) * ISDBT_ONESEG_FFT_SIZE);
		if (isdbt_oneseg_fft(d->fft_buf, ISDBT_ONESEG_FFT_SIZE, false) != 0)
			return -EINVAL; /* 起きないはずの内部エラー */
		if (isdbt_oneseg_equalize(d->fft_buf, d->symbol_index + d->sp_phase_offset,
				      d->seg_buf) != 0)
			return -EINVAL; /* 起きないはずの内部エラー */
		oneseg_tmcc_collect(d, d->seg_buf);
		d->symbol_index++;
		d->symbols_since_tmcc++;
		d->stats.symbols++;
		d->symbol_start += ISDBT_ONESEG_SYMBOL_LEN;
		/* TMCC が 4 フレーム分読めなければ、ここで同期を取り直す。
		 * ループの中で判定するため、1 回の試行はちょうど 816 シンボルで
		 * 区切られ、試行ごとの開始シンボルが 4 の倍数だけ進む。
		 * 誤ったタイミングで処理を続けないための措置。原因が SP 位相の
		 * ずれ (フレーム境界との食い違い) の可能性があるため、次の位相の
		 * 候補を試す。4 候補を一巡しても読めなければ、0 へ戻って繰り返す。 */
		if (d->symbols_since_tmcc >= ONESEG_SYNC_RETRY_SYMBOLS) {
			u32 remain = d->buf_len - d->symbol_start;

			/* 未処理の残りを先頭へ詰めてから同期状態を捨てる。
			 * 詰めずに捨てると、次回のタイミング取得が処理済みの
			 * 古い標本を見ることになる。 */
			memmove(d->sample_buf, d->sample_buf + d->symbol_start,
				sizeof(*d->sample_buf) * remain);
			d->buf_len = remain;
			d->sp_phase_offset = (d->sp_phase_offset + 1) % 4;
			oneseg_reset_sync(d);
			break;
		}
	}

	/* 処理済みの先頭を詰める。 */
	if (d->timed && d->symbol_start > 0) {
		u32 remain = d->buf_len - d->symbol_start;

		memmove(d->sample_buf, d->sample_buf + d->symbol_start,
			sizeof(*d->sample_buf) * remain);
		d->buf_len = remain;
		d->symbol_start = 0;
	}

	return 0;
}

int isdbt_oneseg_lock_state(struct isdbt_oneseg *d, enum isdbt_oneseg_lock *state)
{
	if (!d || !state)
		return -EINVAL;
	*state = d->lock;
	return 0;
}

int isdbt_oneseg_tmcc(struct isdbt_oneseg *d, struct isdbt_oneseg_tmcc *tmcc)
{
	if (!d || !tmcc)
		return -EINVAL;
	if (!d->tmcc_valid)
		return -EAGAIN;
	*tmcc = d->tmcc_last;
	return 0;
}

int isdbt_oneseg_drain_ts(struct isdbt_oneseg *d, u8 *out, u32 max_packets)
{
	(void)out;
	(void)max_packets;
	if (!d)
		return -EINVAL;
	/* Viterbi/RS のデータ経路が未実装のため、TS は出ない。 */
	return -ENOSYS;
}

int isdbt_oneseg_stats(struct isdbt_oneseg *d, struct isdbt_oneseg_stats *stats)
{
	if (!d || !stats)
		return -EINVAL;
	*stats = d->stats;
	return 0;
}
