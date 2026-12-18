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
 *   -> データキャリアの抽出、周波数デインタリーブ、QPSK 判定、
 *   時間デインタリーブ、ビットデインタリーブ -> フレーム単位の
 *   Viterbi 復号 -> バイトデインタリーブ、エネルギー拡散解除、
 *   RS(204,188) 訂正 -> 188 バイトの TS (drain_ts)。
 * シンボル毎に SP の位相傾きからタイミング誤差を推定し、シンボル周期と
 * 次のシンボルへの進みを追従するため、標本レートの誤差で FFT 窓が
 * 少しずつ遅れることはない。周波数オフセットは、CP 相関の位相と SP の
 * 差分相関で取得し、NCO で入力標本を回して補正する (オフラインの事前
 * 補正は要らない)。DC 除去は未実装である。
 * 時間デインタリーブは、TMCC から読んだ層 A の I を使い、データ番号 i の
 * (b0,b1) を I*(95 - ((5*i) mod 96)) シンボル遅らせる (STD-B31 3.11.1)。
 * パケット列が 95*I シンボル遅れるため、フレーム境界の確定も同じだけ
 * 遅らせる。I を読むまでの入力は、最初の完全なフレームとともに捨てる。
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

/* ロック後に TMCC が読めないままこのシンボル数を超えたら、フライホイール
 * でも乗り越えきれないとみなし、frame_off を残して取り直す。
 * 4080 = 204 x 20 (20 フレーム、約 4.6 秒)。実測の途切れは数フレーム程度
 * で、20 フレームあればそのほとんどを乗り越えられる。TMCC の設定
 * (層 A の I) は放送中は変わらないため、途切れの間もデータ経路は
 * 前回の設定のまま進める。 */
#define ONESEG_TMCC_FLYWHEEL_SYMBOLS 4080
/* フライホイールの取り直しがこの回数連続で TMCC を読めなければ、信号が
 * 本当に無いか復調が外れたとみなし、全取り直しでロックを外す。3 回目は
 * 4080 x 3 = 12240 シンボル (約 13.9 秒) の途切れになる。 */
#define ONESEG_TMCC_REACQ_FAILS_MAX 2

/* SP の推定値が 0 に近いとき、等化の分母が 0 になるのを避ける下限。 */
#define ONESEG_CH_MIN_MAG2 1e-12f

/* シンボルタイミングの追従ループのゲイン。SP の位相傾きから推定した
 * 誤差 τ (標本数、τ < 0 は FFT 窓が遅い) で、シンボル周期と次のシンボル
 * への進みを調整する。進みは period + KP*τ、周期は period += KI*τ で
 * 更新する。標本レートの誤差 -16.7 ppm (周期のずれ 0.155 標本/
 * シンボル) は、積分で吸収する。比例 0.05、積分 0.005 は、2 次の
 * ループの極が |λ| ≈ 0.98 で安定になる値で、数十シンボルで追い込む。 */
#define ONESEG_TIMING_KP 0.05f
#define ONESEG_TIMING_KI 0.005f
/* タイミング誤差の推定の使用範囲。隣接 SP 間の位相差は 682.67 標本で
 * 折り返すため、|τ| が 341 標本を超えると符号が反転する。取得直後の
 * 誤差はその範囲内であるため、300 標本で切る。 */
#define ONESEG_TIMING_MAX_ERR 300.0f
/* シンボル周期の推定の許容範囲。標本レートの誤差が ±500 ppm までと
 * 仮定し、9216 から ±5 標本までとする。 */
#define ONESEG_TIMING_PERIOD_MIN ((float)ISDBT_ONESEG_SYMBOL_LEN - 5.0f)
#define ONESEG_TIMING_PERIOD_MAX ((float)ISDBT_ONESEG_SYMBOL_LEN + 5.0f)
/* タイミング推定の信用度のしきい値。隣接 SP の複素積の和の大きさを、
 * 大きさの和で割った値 (位相差の揃い具合) がこれ未満なら、SP の位相が
 * 違うか信号が無く、推定は信用できない。乱れた位相では 0.2 前後、揃った
 * 位相では 0.9 前後になる。 */
#define ONESEG_TIMING_MIN_COHERENCE 0.5f

/* 周波数オフセットの取得の探索範囲。搬送波間隔 (標本レート / 8192 =
 * 992.06 Hz) の整数倍で、±32 ビン = ±31.7 kHz まで探す。チューナーの
 * 水晶誤差 (実測 +17 ppm で +9.4 kHz) と、その 2 倍近い余裕を見る。
 * 1 シンボルの FFT に対する SP の差分相関で決める。 */
#define ONESEG_CFO_SEARCH_SPACINGS 32
/* 整数ビン分の候補の保持数。確からしさの順に残し、TMCC が読めなければ
 * 次の候補へ進む。 */
#define ONESEG_CFO_CANDIDATES 6
/* 整数ビン分の候補として認める、SP の差分相関の揃い具合の下限。
 * 揃った SP では 0.9 前後、データキャリアだけの位置では 0.2 前後になる。
 * 0.5 では、端数が分からないままの FFT (最大で半ビン分のずれ) で誤った
 * 候補が 0.55 まで出ることがあり、再試行が 6 候補を一巡するまで正しい
 * 取得に戻れなかった。実信号の正しい候補は 0.98 のため、0.7 とする。 */
#define ONESEG_CFO_MIN_COHERENCE 0.7f
/* 取得後の残留オフセットの追従ループのゲイン。シンボル毎に CP 相関の
 * 位相から残留を測り、0.3 倍だけ補正周波数へ足す。ドリフトは
 * +13 Hz/s と遅いため、数シンボルで追い込む。 */
#define ONESEG_CFO_FINE_GAIN 0.3f
/* 1 回の追従で受け付ける残留オフセットの上限。折り返し (±496 Hz) の
 * 付近で雑音が跳ねても、大きな飛びを入れない。 */
#define ONESEG_CFO_FINE_MAX_STEP 400.0f
/* 補正周波数の許容範囲。チューナーの水晶誤差では届かない値で、暴走を止める。 */
#define ONESEG_CFO_MAX_FREQ 50000.0f
/* 追従の更新に使う CP 相関の揃い具合の下限と、相関の絶対的な大きさの
 * 下限 (CP 1024 標本の Σ|a|^2、a は平均を引いた標本)。coherence は
 * 正規化した比のため、無信号でも 0.5 を超えることがある。無信号のとき
 * 直流除去フィルタの過渡 (直流の残りが減衰するもの) が CP 相関に通り、
 * 揃い具合は 0.5-0.78 で位相は -π 付近 (周波数 -496 Hz 相当) になる。
 * 実測では、その過渡の sum_a2 は 2e-3 以下で、実信号では 100 以上、
 * 弱い信号でも 10 程度になるため、1.0 とする。これ未満の測定は -EAGAIN
 * で返し、補正周波数を動かさない。動かすと、CP 位相が搬送波間隔の
 * 整数倍には盲目のため、1 ビンずれたまま戻れなくなり TMCC が読めなくなる。 */
#define ONESEG_CFO_CP_MIN_POWER 1.0f
#define ONESEG_CFO_CP_MIN_COHERENCE 0.5f
/* NCO の (cos, sin) の正規化の間隔 (標本数)。倍精度の漸化式の誤差は
 * 小さいが、長時間の累積を避けるため定期的に直す。 */
#define ONESEG_CFO_RENORM_SAMPLES 4096

/* 直流除去の 1 次高域通過フィルタの係数。y = x - x_prev + R*y_prev。
 * RTL-SDR は直接変換のため IQ に直流成分 (中心のスパイク) が乗る。
 * 遮断周波数は (1-R)*fs/(2π) で約 129 Hz と、搬送波間隔 992 Hz や
 * セグメント幅 429 kHz より十分に狭く、中心のキャリアにもほとんど
 * 影響しない。時定数 1/(1-R) = 10000 標本 (約 1.2 ms) で、直流の
 * ゆっくりした漂いには追従する。実測では ch27 の |DC|/RMS は約 0.3%
 * と小さく、除去なしでも TS は出るため、これは将来の条件 (利得や
 * ドングル違いで直流が大きい場合) への最小限の備えである。 */
#define ONESEG_DC_BLOCK_R 0.9999f

const u16 isdbt_oneseg_tmcc_carriers[4] = { 101, 131, 286, 349 };

/* セグメント 0 の AC1 キャリア (STD-B31 Table 3-14(c))。 */
const u16 isdbt_oneseg_ac1_carriers[8] = { 7, 89, 206, 209, 226, 244, 377, 407 };

/* セグメント内キャリアランダマイジング (STD-B31 Table 3-13(c)、モード 3)。
 * 回転後のデータ i はデータスロット table[i] へ置かれる。表が 0..383 の
 * 置換であることは、試験で確認する。 */
const u16 isdbt_oneseg_freq_rand[384] = {
	62, 13, 371, 11, 285, 336, 365, 220, 226, 92, 56, 46,
	120, 175, 298, 352, 172, 235, 53, 164, 368, 187, 125, 82,
	5, 45, 173, 258, 135, 182, 141, 273, 126, 264, 286, 88,
	233, 61, 249, 367, 310, 179, 155, 57, 123, 208, 14, 227,
	100, 311, 205, 79, 184, 185, 328, 77, 115, 277, 112, 20,
	199, 178, 143, 152, 215, 204, 139, 234, 358, 192, 309, 183,
	81, 129, 256, 314, 101, 43, 97, 324, 142, 157, 90, 214,
	102, 29, 303, 363, 261, 31, 22, 52, 305, 301, 293, 177,
	116, 296, 85, 196, 191, 114, 58, 198, 16, 167, 145, 119,
	245, 113, 295, 193, 232, 17, 108, 283, 246, 64, 237, 189,
	128, 373, 302, 320, 239, 335, 356, 39, 347, 351, 73, 158,
	276, 243, 99, 38, 287, 3, 330, 153, 315, 117, 289, 213,
	210, 149, 383, 337, 339, 151, 241, 321, 217, 30, 334, 161,
	322, 49, 176, 359, 12, 346, 60, 28, 229, 265, 288, 225,
	382, 59, 181, 170, 319, 341, 86, 251, 133, 344, 361, 109,
	44, 369, 268, 257, 323, 55, 317, 381, 121, 360, 260, 275,
	190, 19, 63, 18, 248, 9, 240, 211, 150, 230, 332, 231,
	71, 255, 350, 355, 83, 87, 154, 218, 138, 269, 348, 130,
	160, 278, 377, 216, 236, 308, 223, 254, 25, 98, 300, 201,
	137, 219, 36, 325, 124, 66, 353, 169, 21, 35, 107, 50,
	106, 333, 326, 262, 252, 271, 263, 372, 136, 0, 366, 206,
	159, 122, 188, 6, 284, 96, 26, 200, 197, 186, 345, 340,
	349, 103, 84, 228, 212, 2, 67, 318, 1, 74, 342, 166,
	194, 33, 68, 267, 111, 118, 140, 195, 105, 202, 291, 259,
	23, 171, 65, 281, 24, 165, 8, 94, 222, 331, 34, 238,
	364, 376, 266, 89, 80, 253, 163, 280, 247, 4, 362, 379,
	290, 279, 54, 78, 180, 72, 316, 282, 131, 207, 343, 370,
	306, 221, 132, 7, 148, 299, 168, 224, 48, 47, 357, 313,
	75, 104, 70, 147, 40, 110, 374, 69, 146, 37, 375, 354,
	174, 41, 32, 304, 307, 312, 15, 272, 134, 242, 203, 209,
	380, 162, 297, 327, 10, 93, 42, 250, 156, 338, 292, 144,
	378, 294, 329, 127, 270, 76, 95, 91, 244, 274, 27, 51
};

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

/* CP 相関の複素数値。オフセット o の CP (1024 標本) と、その
 * 8192 標本後の複製との Σ conj(a) * b の実部と虚部を書く。DC 成分
 * (mre, mim) を引いてから求める。*sum_a2 へ Σ |a|^2 を書く。
 * 位相は 2π*f*8192/標本レート (f は周波数オフセット) になる。 */
static void oneseg_cp_corr_cplx(const struct isdbt_oneseg_cplx *x, u32 o, float mre, float mim,
				float *re, float *im, float *sum_a2)
{
	float sre = 0.0f, sim = 0.0f, sa2 = 0.0f;
	u32 i;

	for (i = 0; i < ISDBT_ONESEG_CP_LEN; i++) {
		float a_re = x[o + i].re - mre, a_im = x[o + i].im - mim;
		float b_re = x[o + i + ISDBT_ONESEG_FFT_SIZE].re - mre;
		float b_im = x[o + i + ISDBT_ONESEG_FFT_SIZE].im - mim;

		/* conj(a) * b */
		sre += a_re * b_re + a_im * b_im;
		sim += a_re * b_im - a_im * b_re;
		sa2 += a_re * a_re + a_im * a_im;
	}
	*re = sre;
	*im = sim;
	*sum_a2 = sa2;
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

int isdbt_oneseg_cp_freq(const struct isdbt_oneseg_cplx *x, u32 len, u32 offset,
			 float *freq_hz, float *coherence)
{
	double mre = 0.0, mim = 0.0;
	float re, im, sum_a2, mag, coh, phase;

	if (!x || !freq_hz || !coherence)
		return -EINVAL;
	if (offset + ISDBT_ONESEG_SYMBOL_LEN > len)
		return -EINVAL;

	/* シンボル窓 (9216 標本) の平均 (DC 成分) を引く。 */
	{
		u32 i;

		for (i = 0; i < ISDBT_ONESEG_SYMBOL_LEN; i++) {
			mre += (double)x[offset + i].re;
			mim += (double)x[offset + i].im;
		}
		mre /= (double)ISDBT_ONESEG_SYMBOL_LEN;
		mim /= (double)ISDBT_ONESEG_SYMBOL_LEN;
	}
	oneseg_cp_corr_cplx(x, offset, (float)mre, (float)mim, &re, &im, &sum_a2);
	mag = sqrtf(re * re + im * im);
	if (sum_a2 <= 0.0f)
		return -EAGAIN;
	/* 絶対的な大きさも見る。coherence は正規化した比のため、無信号の
	 * 過渡でも 0.5 を超えることがある (ONESEG_CFO_CP_MIN_POWER の注記)。 */
	if (sum_a2 < ONESEG_CFO_CP_MIN_POWER)
		return -EAGAIN;
	coh = mag / sum_a2;
	if (coh < ONESEG_CFO_CP_MIN_COHERENCE)
		return -EAGAIN;
	/* 位相差は 2π*f*8192/標本レートのため、f = arg * 標本レート / (2π*8192)。
	 * arg は ±π のため、f は搬送波間隔の半分 (±496 Hz) の範囲で折り返す。 */
	phase = atan2f(im, re);
	*freq_hz = phase * (float)ISDBT_ONESEG_OFDM_RATE_HZ /
		   (2.0f * ONESEG_PI * (float)ISDBT_ONESEG_FFT_SIZE);
	*coherence = coh;
	return 0;
}

bool isdbt_oneseg_is_sp(u32 seg_carrier, u32 symbol_index)
{
	if (seg_carrier >= ISDBT_ONESEG_SEG_CARRIERS)
		return false;
	/* SP は 12 キャリア間隔で、シンボルごとに 3 キャリアずつ回転する。 */
	return (seg_carrier % 12) == 3 * (symbol_index % 4);
}

bool isdbt_oneseg_is_data_carrier(u32 seg_carrier, u32 symbol_index)
{
	u32 i;

	if (seg_carrier >= ISDBT_ONESEG_SEG_CARRIERS)
		return false;
	if (isdbt_oneseg_is_sp(seg_carrier, symbol_index))
		return false;
	for (i = 0; i < 4; i++) {
		if (seg_carrier == isdbt_oneseg_tmcc_carriers[i])
			return false;
	}
	for (i = 0; i < 8; i++) {
		if (seg_carrier == isdbt_oneseg_ac1_carriers[i])
			return false;
	}
	return true;
}

u8 isdbt_oneseg_prbs_step(u16 *state)
{
	u16 s;
	u8 out, fb;

	if (!state)
		return 0;
	s = *state;
	out = (u8)(s & 1u);
	/* g(x) = x^11 + x^9 + 1 の帰還。出力は D11 (最下位ビット) で、
	 * 新しいビットは D11 ^ D9、すなわち b0 ^ b2 である。
	 * STD-B31 Table 3-16 のセグメント毎の初期値と突き合わせると、
	 * b9 ^ b0 では合わず、b0 ^ b2 で全 13 セグメントが一致する。
	 * (セグメント 0 の初期値は 00100001011 = 0x10b。) */
	fb = (u8)(((s >> 2) ^ s) & 1u);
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

/* SP 位置のチャンネル推定値 H を 36 個求める。等化とタイミング推定で
 * 共有する。h_sp と sp_carrier へ、セグメント内位置の昇順で 36 個を書く。
 * 引数が NULL のときは -EINVAL。 */
static int oneseg_sp_estimates(const struct isdbt_oneseg_cplx *fft_out, u32 symbol_index,
			       struct isdbt_oneseg_cplx *h_sp, u32 *sp_carrier)
{
	float refs[36];
	u32 i, k, n = 0;
	int rc;

	if (!fft_out || !h_sp || !sp_carrier)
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
	return 0;
}

int isdbt_oneseg_equalize(const struct isdbt_oneseg_cplx *fft_out, u32 symbol_index,
			  struct isdbt_oneseg_cplx *seg_out)
{
	struct isdbt_oneseg_cplx h_sp[36];
	u32 sp_carrier[36];
	u32 k;
	int rc;

	if (!fft_out || !seg_out)
		return -EINVAL;
	rc = oneseg_sp_estimates(fft_out, symbol_index, h_sp, sp_carrier);
	if (rc)
		return rc;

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

int isdbt_oneseg_timing_error(const struct isdbt_oneseg_cplx *fft_out, u32 symbol_index,
			      float *timing_err)
{
	struct isdbt_oneseg_cplx h_sp[36];
	u32 sp_carrier[36];
	struct isdbt_oneseg_cplx sum = { 0.0f, 0.0f };
	float denom = 0.0f;
	u32 i;
	int rc;

	if (!fft_out || !timing_err)
		return -EINVAL;
	rc = oneseg_sp_estimates(fft_out, symbol_index, h_sp, sp_carrier);
	if (rc)
		return rc;
	/* 隣接 SP の複素積 conj(h[i]) * h[i+1] は、位相差が -2π*12*τ/8192
	 * の phasor になる (τ は真のシンボル境界 - FFT 窓の開始)。和の偏角
	 * がその位相差の平均で、大きさが位相差の揃い具合になる。共通の位相
	 * 回転 (残留 CFO など) は差で消える。 */
	for (i = 0; i + 1 < 36; i++) {
		float re = h_sp[i].re * h_sp[i + 1].re + h_sp[i].im * h_sp[i + 1].im;
		float im = h_sp[i].re * h_sp[i + 1].im - h_sp[i].im * h_sp[i + 1].re;
		float m0 = sqrtf(h_sp[i].re * h_sp[i].re + h_sp[i].im * h_sp[i].im);
		float m1 = sqrtf(h_sp[i + 1].re * h_sp[i + 1].re +
				 h_sp[i + 1].im * h_sp[i + 1].im);

		sum.re += re;
		sum.im += im;
		denom += m0 * m1;
	}
	if (denom <= 0.0f)
		return -EAGAIN;
	/* 位相差が揃っていなければ、SP の位相が違うか信号が無い。 */
	if (sqrtf(sum.re * sum.re + sum.im * sum.im) < ONESEG_TIMING_MIN_COHERENCE * denom)
		return -EAGAIN;
	/* τ = -arg(S)*8192/(2π*12)。成功したときだけ *timing_err を書く。 */
	*timing_err = -atan2f(sum.im, sum.re) * (float)ISDBT_ONESEG_FFT_SIZE /
		      (2.0f * ONESEG_PI * 12.0f);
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

/* 時間デインタリーブの受信側の遅れ (シンボル数)。STD-B31 3.11.1 の
 * 送信側は、データキャリア i の QPSK シンボルを I*((5*i) mod 96)
 * シンボル遅らせる。受信側はその補数 I*(95 - ((5*i) mod 96)) を使い、
 * 送受信の合計は 95*I シンボルで全キャリアで同じになる。i は周波数
 * デインタリーブ後のデータ番号 (0..383) で、遅延の単位は OFDM シンボル
 * である。i=19, 115, 211, 307 (5*i が 95 mod 96) は遅延 0 になる。 */
u32 isdbt_oneseg_time_deint_delay(u32 carrier, int interleave)
{
	if (interleave <= 0 || carrier >= ISDBT_ONESEG_DATA_CARRIERS)
		return 0;
	return (u32)interleave * (95u - ((5u * carrier) % 96u));
}

/* Viterbi の分岐表 (状態と入力ビットから、次状態と符号器の出力 2 ビット)。
 * 生成多項式は G1 = 171 (8 進) = 0x79、G2 = 133 (8 進) = 0x5b。
 * 7 ビットのシフトレジスタは [u, s5, s4, s3, s2, s1, s0] で、次状態は
 * その上位 6 ビットになる。 */
static u8 oneseg_vit_next[64][2];
static u8 oneseg_vit_out[64][2]; /* 出力は (g1 << 1) | g2 の 2 ビット */
static bool oneseg_vit_ready;

static u8 oneseg_parity(u8 v)
{
	v ^= v >> 4;
	v ^= v >> 2;
	v ^= v >> 1;
	return v & 1;
}

static void oneseg_vit_init(void)
{
	u32 s, u;

	if (oneseg_vit_ready)
		return;
	for (s = 0; s < 64; s++) {
		for (u = 0; u < 2; u++) {
			u8 r = (u8)((u << 6) | s);
			u8 g1 = oneseg_parity((u8)(r & 0x79));
			u8 g2 = oneseg_parity((u8)(r & 0x5b));

			oneseg_vit_next[s][u] = (u8)((r >> 1) & 0x3f);
			oneseg_vit_out[s][u] = (u8)((g1 << 1) | g2);
		}
	}
	oneseg_vit_ready = true;
}

#define ONESEG_VIT_INF (1 << 30)

/* パックされた符号化ビット (MSB から詰めた) を 1 ビット読む。 */
static u8 oneseg_coded_bit(const u8 *coded, u32 bit)
{
	return (u8)((coded[bit >> 3] >> (7 - (bit & 7))) & 1u);
}

/* Viterbi の本体。coded は硬判定の符号化ビット (パンクチャ後) を MSB から
 * 詰めたもの、nbits は 4 の倍数。out へ情報ビットを MSB から詰める。
 * hist は ninfo 個の u64 の作業領域で、ステップ毎に 64 状態分の生存者の
 * 前状態 (0/1) を残す。パンクチャはレート 2/3 の形 (X1,Y1,Y2 を残し X2 を
 * 落とす) で、情報ビット t が奇数のときは X が消去されている。
 * 次状態 ns へは、前状態 ((ns & 0x1f) << 1) | {0,1} から、入力
 * (ns >> 5) & 1 で入る。 */
static int oneseg_viterbi_run(const u8 *coded, u32 nbits, u8 *out, u64 *hist)
{
	u32 ninfo = nbits * 2 / 3;
	u32 t, ns;
	s32 metric[64], next_metric[64];
	int best_state = 0;
	s32 best = ONESEG_VIT_INF;

	oneseg_vit_init();
	for (ns = 0; ns < 64; ns++)
		metric[ns] = ONESEG_VIT_INF;
	metric[0] = 0;
	for (t = 0; t < ninfo; t++) {
		u32 p = t / 2;
		u8 x, y;
		bool x_erased, y_erased;
		u64 decisions = 0;

		if ((t & 1) == 0) {
			x = oneseg_coded_bit(coded, 3 * p);
			y = oneseg_coded_bit(coded, 3 * p + 1);
			x_erased = false;
			y_erased = false;
		} else {
			/* レート 2/3 のパンクチャは X=10, Y=11 で、2 ビット目は
			 * X が落ち、Y が残る (X1, Y1, Y2)。 */
			x = 0;
			y = oneseg_coded_bit(coded, 3 * p + 2);
			x_erased = true;
			y_erased = false;
		}
		for (ns = 0; ns < 64; ns++)
			next_metric[ns] = ONESEG_VIT_INF;
		for (ns = 0; ns < 64; ns++) {
			u32 u = (ns >> 5) & 1;
			u32 base = (ns & 0x1f) << 1;
			u8 o0 = oneseg_vit_out[base][u];
			u8 o1 = oneseg_vit_out[base | 1][u];
			s32 c0, c1;

			/* 分岐の Hamming 距離 (消去したビットは数えない)。 */
			c0 = metric[base] + (!x_erased && ((o0 >> 1) != x)) +
			     (!y_erased && ((o0 & 1) != y));
			c1 = metric[base | 1] + (!x_erased && ((o1 >> 1) != x)) +
			     (!y_erased && ((o1 & 1) != y));
			if (c0 <= c1) {
				next_metric[ns] = c0;
			} else {
				next_metric[ns] = c1;
				decisions |= (u64)1 << ns;
			}
		}
		memcpy(metric, next_metric, sizeof(metric));
		hist[t] = decisions;
	}
	/* 最終状態はパスメトリックが最小のもの。 */
	for (ns = 0; ns < 64; ns++) {
		if (metric[ns] < best) {
			best = metric[ns];
			best_state = (int)ns;
		}
	}
	/* トレースバック。ステップ t の入力ビットは (cur >> 5) & 1 で、
	 * 前状態は ((cur & 0x1f) << 1) | hist[t] のビット cur になる。 */
	{
		u32 cur = (u32)best_state;
		int i;

		memset(out, 0, (ninfo + 7) / 8);
		for (i = (int)ninfo - 1; i >= 0; i--) {
			u32 u = (cur >> 5) & 1;
			u32 pred_lsb = (u32)((hist[i] >> cur) & 1u);
			u32 prev = ((cur & 0x1f) << 1) | pred_lsb;

			if (u)
				out[i >> 3] |= (u8)(0x80u >> (i & 7));
			cur = prev;
		}
	}
	return 0;
}

int isdbt_oneseg_viterbi_decode(const u8 *bits, u32 nbits, u8 *out, u32 *out_len)
{
	u64 *hist;
	u32 ninfo;
	int rc;

	if (!bits || !out || !out_len)
		return -EINVAL;
	/* パンクチャ周期 4 と、出力のバイト境界 (情報ビット数が 8 の倍数)
	 * の両方を満たすため、nbits は 12 の倍数でなければならない。 */
	if (nbits == 0 || nbits % 12 != 0)
		return -EINVAL;
	ninfo = nbits * 2 / 3;
	hist = malloc(sizeof(*hist) * ninfo);
	if (!hist)
		return -ENOMEM;
	rc = oneseg_viterbi_run(bits, nbits, out, hist);
	free(hist);
	if (rc)
		return rc;
	*out_len = ninfo / 8;
	return 0;
}

/* RS(204,188) の GF(256) 表。原始多項式は 0x11d、原始元は 2。 */
static u8 oneseg_gf_exp[512];
static u8 oneseg_gf_log[256];
static bool oneseg_gf_ready;

static void oneseg_gf_init(void)
{
	u32 x = 1;
	u32 i;

	if (oneseg_gf_ready)
		return;
	for (i = 0; i < 255; i++) {
		oneseg_gf_exp[i] = (u8)x;
		oneseg_gf_log[x] = (u8)i;
		x <<= 1;
		if (x & 0x100)
			x ^= 0x11d;
	}
	for (i = 255; i < 512; i++)
		oneseg_gf_exp[i] = oneseg_gf_exp[i - 255];
	oneseg_gf_ready = true;
}

static u8 oneseg_gf_mul(u8 a, u8 b)
{
	if (a == 0 || b == 0)
		return 0;
	return oneseg_gf_exp[oneseg_gf_log[a] + oneseg_gf_log[b]];
}

static u8 oneseg_gf_div(u8 a, u8 b)
{
	if (a == 0)
		return 0;
	/* b が 0 の場合は呼ばない。 */
	return oneseg_gf_exp[oneseg_gf_log[a] - oneseg_gf_log[b] + 255];
}

#define ONESEG_RS_NROOTS 16
#define ONESEG_RS_DATA 188
#define ONESEG_RS_LEN 204

/* 受信符号語 (204 バイト、先頭が最高次) のシンドローム S[i] = r(α^i)。 */
static void oneseg_rs_syndrome(const u8 *recv, u8 *syn)
{
	u32 i, j;

	for (i = 0; i < ONESEG_RS_NROOTS; i++) {
		u8 s = 0;
		u8 x = oneseg_gf_exp[i]; /* α^i */

		for (j = 0; j < ONESEG_RS_LEN; j++)
			s = oneseg_gf_mul(s, x) ^ recv[j];
		syn[i] = s;
	}
}

/* シンドロームから誤り位置多項式 Λ(x) を求める (Berlekamp-Massey)。
 * Λ は昇冪の係数列で、Λ[0] = 1。戻り値は誤りの個数 (次数)。
 * 次数が 8 を超えるときは 9 以上の値を返し、呼び出し側で訂正不能とする。 */
static u32 oneseg_rs_berlekamp_massey(const u8 *syn, u8 *lambda)
{
	u8 b[ONESEG_RS_NROOTS + 1];
	u8 t[ONESEG_RS_NROOTS + 1];
	u32 l = 0, m = 1, n, i;
	u8 bval = 1;

	memset(lambda, 0, ONESEG_RS_NROOTS + 1);
	memset(b, 0, sizeof(b));
	lambda[0] = 1;
	b[0] = 1;
	for (n = 0; n < ONESEG_RS_NROOTS; n++) {
		u8 d = syn[n];

		for (i = 1; i <= l; i++)
			d ^= oneseg_gf_mul(lambda[i], syn[n - i]);
		if (d == 0) {
			m++;
			continue;
		}
		memcpy(t, lambda, sizeof(t));
		/* lambda -= (d / bval) * x^m * b (GF(2) では減算は XOR)。 */
		{
			u8 coef = oneseg_gf_div(d, bval);
			u32 j;

			for (j = 0; j + m <= ONESEG_RS_NROOTS; j++) {
				if (b[j])
					lambda[j + m] ^= oneseg_gf_mul(coef, b[j]);
			}
		}
		if (2 * l <= n) {
			l = n + 1 - l;
			memcpy(b, t, sizeof(b));
			bval = d;
			m = 1;
		} else {
			m++;
		}
	}
	return l;
}

/* 多項式 (昇冪の係数列、coef[0] が定数項) を x で評価する (Horner)。 */
static u8 oneseg_rs_poly_eval(const u8 *coef, u32 degree, u8 x)
{
	u8 y = 0;
	int i;

	for (i = (int)degree; i >= 0; i--)
		y = oneseg_gf_mul(y, x) ^ coef[i];
	return y;
}

/* 誤り位置多項式 Λ の根から誤り位置を求め、Forney の式で大きさを
 * 求めて訂正する。recv は 204 バイトで、訂正結果をその場で書き換える。
 * 訂正できたときは 0、できないときは -EBADMSG。 */
static int oneseg_rs_correct_block(u8 *recv, const u8 *syn, const u8 *lambda, u32 nerr)
{
	u8 omega[ONESEG_RS_NROOTS];
	u8 deriv[ONESEG_RS_NROOTS];
	u32 i, j, nfound = 0;

	/* 誤り評価多項式 Ω(x) = (Λ(x) * S(x)) mod x^16。 */
	for (i = 0; i < ONESEG_RS_NROOTS; i++) {
		u8 v = 0;
		u32 k;

		for (k = 0; k <= i; k++)
			v ^= oneseg_gf_mul(lambda[k], syn[i - k]);
		omega[i] = v;
	}
	/* Λ'(x) の係数 (特性 2 のため、奇数次の項だけが残る)。 */
	memset(deriv, 0, sizeof(deriv));
	for (i = 1; i <= nerr; i += 2)
		deriv[i - 1] = lambda[i];
	/* バイト位置 j の多項式の次数は e = 203 - j。Λ(α^-e) = 0 が誤り位置。 */
	for (j = 0; j < ONESEG_RS_LEN; j++) {
		u32 e = ONESEG_RS_LEN - 1 - j;
		u8 x = oneseg_gf_exp[(255 - (e % 255)) % 255]; /* α^-e */
		u8 magnitude;

		if (oneseg_rs_poly_eval(lambda, nerr, x) != 0)
			continue;
		nfound++;
		/* Forney: 誤りの大きさは X_k * Ω(X_k^-1) / Λ'(X_k^-1)。
		 * 生成多項式の最初の根が α^0 (fcr=0) であるため、X_k の因子
		 * が要る。X_k = α^e。 */
		magnitude = oneseg_gf_mul(oneseg_gf_exp[e],
					   oneseg_gf_div(oneseg_rs_poly_eval(omega, ONESEG_RS_NROOTS - 1, x),
							 oneseg_rs_poly_eval(deriv, nerr - 1, x)));
		recv[j] ^= magnitude;
	}
	if (nfound != nerr)
		return -EBADMSG;
	/* 訂正後のシンドロームが全て 0 であることを確認する。 */
	{
		u8 syn2[ONESEG_RS_NROOTS];

		oneseg_rs_syndrome(recv, syn2);
		for (i = 0; i < ONESEG_RS_NROOTS; i++) {
			if (syn2[i] != 0)
				return -EBADMSG;
		}
	}
	return 0;
}

int isdbt_oneseg_rs_correct(const u8 *packet204, u8 *packet188)
{
	u8 recv[ONESEG_RS_LEN];
	u8 syn[ONESEG_RS_NROOTS];
	u8 lambda[ONESEG_RS_NROOTS + 1];
	u32 nerr, i;
	bool clean = true;
	int rc;

	if (!packet204 || !packet188)
		return -EINVAL;
	oneseg_gf_init();
	memcpy(recv, packet204, ONESEG_RS_LEN);
	oneseg_rs_syndrome(recv, syn);
	for (i = 0; i < ONESEG_RS_NROOTS; i++) {
		if (syn[i] != 0) {
			clean = false;
			break;
		}
	}
	if (clean) {
		memcpy(packet188, recv, ONESEG_RS_DATA);
		return 0;
	}
	nerr = oneseg_rs_berlekamp_massey(syn, lambda);
	if (nerr == 0 || nerr > ONESEG_RS_NROOTS / 2)
		return -EBADMSG;
	rc = oneseg_rs_correct_block(recv, syn, lambda, nerr);
	if (rc)
		return rc;
	memcpy(packet188, recv, ONESEG_RS_DATA);
	return 0;
}

struct isdbt_oneseg_tmcc_collect {
	struct isdbt_oneseg_cplx prev[4]; /* 前シンボルの TMCC キャリア値 */
	bool prev_valid;
	u8 win[ISDBT_ONESEG_TMCC_BITS]; /* 直近 204 ビットのスライディングウィンドウ */
	u32 win_pos; /* 次に書く位置 */
	u32 bits_collected; /* 集めたビット数 (204 未満は同期探索をしない) */
	u32 disagreements; /* 多数決が 2-2 になった回数 */
};

/* フレーム単位の符号化ビットをためるバッファの大きさ (4 フレーム分)。
 * TMCC が 816 シンボル (4 フレーム) 読めなければ同期を取り直すため、
 * これを超えることはない。frame_bits は符号化ビット (1 フレーム
 * 19,584 バイト) をためるため、情報バイト数 (13,056) ではなく
 * 符号化バイト数で寸法を決める。 */
#define ONESEG_CODED_FRAME_BYTES (ISDBT_ONESEG_CODED_BITS_PER_FRAME / 8)
#define ONESEG_FRAME_BUF_BYTES (ONESEG_CODED_FRAME_BYTES * 4)
/* バイトデインタリーブの出力の保持 (2 フレーム分)。同期探索と RS 用。 */
#define ONESEG_DEINT_BUF_BYTES (ISDBT_ONESEG_FRAME_BYTES * 2)
/* バイトデインタリーブ (Forney (12,17)) の送受信の合計遅延。
 * 分岐 b の FIFO は送信側で 17*b バイト、受信側で 17*(11-b) バイトだが、
 * 分岐を 12 バイト毎に切り替えるため、流れの中での遅延は
 * 204*b + 204*(11-b) = 2244 バイト (11 TSP) になる。 */
#define ONESEG_BYTE_DEINT_DELAY 2244
/* ビットデインタリーブ (b0 の 120 対遅延) による符号化ビット列の遅れ。
 * 120 対は 240 ビット = 30 バイトで、デインタリーブ後の列は送信側より
 * 30 バイト遅れる。TMCC の境界では、直前に終わったフレームの末尾
 * 30 バイトがまだ遅延線の中にあるため、フレームはその分だけ遅れて
 * 揃う。 */
#define ONESEG_BIT_DEINT_DELAY_BYTES 30
/* 時間デインタリーブの受信側の最大の遅れ (95*I シンボル、I=4 のとき 380)。
 * STD-B31 3.11.1 の送信側の遅延は I*((5*i) mod 96) で、受信側はその補数を
 * 使うため、受信側の最大の遅れも 95*I になる。遅延線は最大の I=4 で寸法を決める。 */
#define ONESEG_TIME_DEINT_MAX_DELAY (95 * 4)
/* 実信号で測ったエネルギー拡散の PRBS 位相 (ch27 の記録 IQ、2026-11-30)。
 * フレーム先頭での PRBS の位相は、規格の初期値 0x4a80 から 7 ステップ
 * 進んだもの (0x4095) で、ブロック先頭のオフセットは 8F+7 (F は
 * フレーム内位置) になる。70 ブロック・2 フレームで一致を確認した。 */
#define ONESEG_DISP_INIT 0x4095

/* 整数ビン分の候補 (1 個)。spacing は搬送波間隔の整数倍、phase は
 * SP 位相 (0..3)、coherence は SP の差分相関の揃い具合 (0..1)。 */
struct oneseg_cfo_candidate {
	int spacing;
	u32 phase;
	float coherence;
};

struct isdbt_oneseg {
	float sample_rate;
	struct isdbt_oneseg_cplx *sample_buf;
	u32 buf_len;
	bool timed;
	u32 symbol_start;
	u32 symbol_index;
	u32 symbols_since_tmcc; /* 最後に TMCC を読めてからのシンボル数 */
	bool flywheel_hold; /* TMCC が 816 シンボル読めず、取り直さずに乗り越えている最中。 */
	u32 tmcc_reacq_fails; /* フライホイールの取り直しが連続で TMCC を読めなかった回数。 */
	u32 sp_phase_offset; /* SP 位相のずれの候補 (0..3)。TMCC が読めないまま
				* 3 フレーム分を超えたら次の候補へ進む。 */
	/* シンボルタイミングの追従。sym_period は推定したシンボル周期
	 * (標本数)、sym_phase は次のシンボルへの進みの小数部の累積
	 * (0 <= sym_phase < 1) である。固定の 9216 では、標本レートの誤差で
	 * FFT 窓が少しずつ遅れるため、SP の位相傾きから推定した誤差で
	 * 周期と進みを追従する。 */
	float sym_period;
	float sym_phase;
	/* 周波数オフセットの補正 (NCO)。cfo_freq は推定したオフセット
	 * (Hz、補正は exp(-j*2π*f*t) を掛ける)。cfo_cos/cfo_sin は
	 * 次に入る標本の回転 (cos θ, sin θ) で、cfo_step_cos/cfo_step_sin
	 * は 1 標本あたりの回転 (cos/sin(2π*f/標本レート)) である。
	 * 標本が入るたびに漸化式で回す。cfo_raw_buf は、バッファの中身が
	 * まだ補正されていない (cfo_freq が 0 のまま入った) ことを示し、
	 * 取得時にまとめて補正する。cfo_cand は整数ビン分の候補で、
	 * 確からしさの順に並べ、TMCC が読めなければ cfo_cand_idx を進める。 */
	float cfo_freq;
	float cfo_frac; /* 取得時に測った端数 (1 ビン未満、Hz)。候補の周波数は
			 * cfo_frac + spacing * 搬送波間隔で決まる。 */
	double cfo_cos, cfo_sin;
	double cfo_step_cos, cfo_step_sin;
	u32 cfo_renorm_count;
	bool cfo_raw_buf;
	struct oneseg_cfo_candidate cfo_cand[ONESEG_CFO_CANDIDATES];
	u32 cfo_n_cand;
	u32 cfo_cand_idx;
	u32 cfo_acq_tmcc_frames; /* 今の候補を採用したときの TMCC 読取数。
				 * 再試行のときに増えていれば、候補は合っていて
				 * 信号の側が変わった (切替や途切れ) ため、候補を
				 * 進めるのではなく取り直す。 */
	struct isdbt_oneseg_cplx *cfo_buf; /* 取得時の 1 シンボル分の作業域 (9216 標本) */
	/* 直流除去フィルタの状態 (前回の入力と出力)。feed() の NCO より前で
	 * 使う。直流はチューナのベースバンドでは 0 Hz にあるため、NCO で
	 * 回した後では -CFO へ移って除去できなくなる。 */
	float dc_prev_in_re, dc_prev_in_im;
	float dc_prev_out_re, dc_prev_out_im;
	struct isdbt_oneseg_cplx *fft_buf;
	struct isdbt_oneseg_cplx *seg_buf;
	struct isdbt_oneseg_tmcc_collect tmcc;
	struct isdbt_oneseg_tmcc tmcc_last;
	bool tmcc_valid;
	enum isdbt_oneseg_lock lock;
	struct isdbt_oneseg_stats stats;

	/* データ経路 */
	u8 *frame_bits; /* 符号化ビットのバッファ (バイト詰め) */
	u32 frame_nbytes; /* frame_bits にたまったバイト数 */
	u32 frame_total; /* デインタリーブ後にためた総バイト数 (ストリーム位置) */
	u32 frame_next_end; /* 次に確定するフレームのデータ末尾のストリーム位置
			     * (0 は未確定) */
	u8 vit_tail[ISDBT_ONESEG_VIT_TAIL_BITS / 8]; /* 前フレーム末尾の符号化ビット */
	u8 *vit_coded; /* Viterbi への入力 (テール + 1 フレーム分) */
	u64 *vit_hist; /* Viterbi のトレースバック用作業領域 */
	u8 *vit_out; /* Viterbi の情報ビット出力 */
	u8 bit_dly[120]; /* b0 の 120 ビット遅延線 */
	u32 bit_dly_pos;
	/* 時間デインタリーブ (STD-B31 3.11.1)。データ番号 i の (b0,b1) を
	 * I*(95 - ((5*i) mod 96)) シンボル遅らせる。遅延線は (b0 | b1<<1) を
	 * 1 バイトに詰めてため、遅延 0 のキャリアは通すだけになる。
	 * I は TMCC の層 A から読む。time_il が -1 (未読) のときは遅延 0 とする。 */
	int time_il;
	u8 time_dly[ISDBT_ONESEG_DATA_CARRIERS][ONESEG_TIME_DEINT_MAX_DELAY];
	u16 time_dly_pos[ISDBT_ONESEG_DATA_CARRIERS];
	/* TMCC の境界の確定の保留。時間デインタリーブでパケット列が 95*I
	 * シンボル遅れるため、TMCC の境界の確定も遅らせる。frame_end_delay は
	 * 確定までの残りシンボル数、frame_end_discard_syms は確定時に捨てる
	 * 範囲 (シンボル数) である。 */
	bool frame_end_pending;
	u32 frame_end_delay;
	u32 frame_end_discard_syms;
	/* バイトデインタリーブ (Forney (12,17))。分岐 b の FIFO の大きさは
	 * 17*(11-b) バイトで、分岐 11 は遅延 0。 */
	u8 deint_fifo[12][187];
	u8 deint_idx[12];
	u32 deint_in_total; /* デインタリーブへ入れたバイト数 */
	u32 deint_out_total; /* デインタリーブから出たバイト数 */
	u32 frame_off; /* 入力列の先頭のフレーム内位置 (設定値、0..13055) */
	u32 deint_branch_off; /* 分岐位相のずれ ((frame_off-1) mod 12) */
	bool frame_off_auto; /* cfg->frame_off が自動取得だった。 */
	bool frame_sync_needed; /* 自動取得が有効で、frame_off をまだ決めていない。 */
	u8 *deint_buf; /* デインタリーブ出力の保持 */
	u32 deint_buf_len;
	u32 deint_buf_start; /* deint_buf[0] の出力位置 */
	bool deint_synced;
	/* エネルギー拡散解除 (PRBS g(x) = x^15 + x^14 + 1)。 */
	u16 disp_state; /* 15 ビット LFSR */
	u32 disp_pos; /* フレーム内の次のバイト位置 */
	/* TS キュー */
	u8 ts_queue[ISDBT_ONESEG_TS_QUEUE_PACKETS][ISDBT_ONESEG_TS_LEN];
	u32 ts_q_head, ts_q_tail, ts_q_count;
	/* CC の連続性確認 (PID 毎に直前の CC を覚える)。 */
	u16 cc_pid[16];
	u8 cc_last[16];
	u32 cc_n;
};

/* 補正周波数を変える。NCO の位相 (cfo_cos/cfo_sin) はそのまま進め、
 * 1 標本あたりの回転だけを変えるため、位相の飛びは作らない。
 * stats.cfo_hz も更新する。 */
static void oneseg_cfo_set_rate(struct isdbt_oneseg *d, float freq)
{
	double step;

	if (freq > ONESEG_CFO_MAX_FREQ)
		freq = ONESEG_CFO_MAX_FREQ;
	if (freq < -ONESEG_CFO_MAX_FREQ)
		freq = -ONESEG_CFO_MAX_FREQ;
	d->cfo_freq = freq;
	d->stats.cfo_hz = freq;
	step = 2.0 * 3.14159265358979323846 * (double)freq /
	       (double)ISDBT_ONESEG_OFDM_RATE_HZ;
	d->cfo_step_cos = cos(step);
	d->cfo_step_sin = sin(step);
}

/* バッファの中身を、補正周波数 freq でまとめて回す (取得時)。
 * バッファの先頭を位相 0 として、標本 i を exp(-j*2π*freq*i/標本レート)
 * で回す。回した後、NCO の (cos, sin) をバッファの末尾の位相に合わせ、
 * この後に入る標本が同じ基準で回るようにする。 */
static void oneseg_cfo_derotate_buf(struct isdbt_oneseg *d, float freq)
{
	double phase = 0.0;
	double step = 2.0 * 3.14159265358979323846 * (double)freq /
		      (double)ISDBT_ONESEG_OFDM_RATE_HZ;
	u32 i;

	for (i = 0; i < d->buf_len; i++) {
		double c = cos(phase), s = sin(phase);
		float re = d->sample_buf[i].re, im = d->sample_buf[i].im;

		d->sample_buf[i].re = (float)(re * c + im * s);
		d->sample_buf[i].im = (float)(im * c - re * s);
		phase += step;
	}
	d->cfo_cos = cos(phase);
	d->cfo_sin = sin(phase);
	d->cfo_renorm_count = 0;
}

/* 整数ビン分の探索。fft_out は端数だけ補正した 1 シンボルの FFT で、
 * SP の位置が整数ビン分ずれている。SP 位相 (4 通り) と整数ビン分
 * (±32 ビン) の全組み合わせで、隣接 SP の差分相関
 * Σ conj(Y_k) * Y_{k+1} * ref_k * ref_{k+1} の揃い具合を測る。
 * チャンネルは 12 キャリアの間で滑らかなため、差で消え、正しい
 * (位相、ビン分) だけが揃う。確からしさの順に最大 6 個を候補として
 * 残し、個数を返す。最良の揃い具合がしきい値未満なら 0 を返す。 */
static u32 oneseg_cfo_search(struct isdbt_oneseg *d, const struct isdbt_oneseg_cplx *fft_out)
{
	struct oneseg_cfo_candidate all[(2 * ONESEG_CFO_SEARCH_SPACINGS + 1) * 4];
	u32 n_all = 0, p, i;
	int m;

	for (p = 0; p < 4; p++) {
		float refs[36];
		u32 k0_base;

		if (oneseg_sp_refs(p, refs) != 0)
			continue;
		k0_base = 3 * p;
		for (m = -ONESEG_CFO_SEARCH_SPACINGS; m <= ONESEG_CFO_SEARCH_SPACINGS; m++) {
			float sre = 0.0f, sim = 0.0f, den = 0.0f;

			for (i = 0; i + 1 < 36; i++) {
				int cc0 = (int)ISDBT_ONESEG_SEGMENT0_FIRST + (int)(k0_base + 12 * i) + m;
				int cc1 = cc0 + 12;
				struct isdbt_oneseg_cplx y0 = fft_out[oneseg_bin((u32)cc0)];
				struct isdbt_oneseg_cplx y1 = fft_out[oneseg_bin((u32)cc1)];
				float rr = refs[i] * refs[i + 1];
				float m0 = sqrtf(y0.re * y0.re + y0.im * y0.im);
				float m1 = sqrtf(y1.re * y1.re + y1.im * y1.im);

				sre += (y0.re * y1.re + y0.im * y1.im) * rr;
				sim += (y0.re * y1.im - y0.im * y1.re) * rr;
				den += m0 * m1;
			}
			if (den <= 0.0f)
				continue;
			all[n_all].spacing = m;
			all[n_all].phase = p;
			all[n_all].coherence = sqrtf(sre * sre + sim * sim) / den;
			n_all++;
		}
	}
	if (n_all == 0)
		return 0;
	/* 確からしさの順に最大 6 個を残す (単純な選択ソート)。 */
	d->cfo_n_cand = 0;
	while (d->cfo_n_cand < ONESEG_CFO_CANDIDATES && d->cfo_n_cand < n_all) {
		u32 best = d->cfo_n_cand, j;
		float bc = all[best].coherence;

		for (j = d->cfo_n_cand + 1; j < n_all; j++) {
			if (all[j].coherence > bc) {
				bc = all[j].coherence;
				best = j;
			}
		}
		if (d->cfo_n_cand == 0 && bc < ONESEG_CFO_MIN_COHERENCE)
			return 0;
		{
			struct oneseg_cfo_candidate tmp = all[d->cfo_n_cand];

			all[d->cfo_n_cand] = all[best];
			all[best] = tmp;
		}
		d->cfo_cand[d->cfo_n_cand].spacing = all[d->cfo_n_cand].spacing;
		d->cfo_cand[d->cfo_n_cand].phase = all[d->cfo_n_cand].phase;
		d->cfo_cand[d->cfo_n_cand].coherence = all[d->cfo_n_cand].coherence;
		d->cfo_n_cand++;
	}
	d->cfo_cand_idx = 0;
	return d->cfo_n_cand;
}

/* 周波数オフセットの取得。CP 相関の位相から端数 (1 ビン未満) を求め、
 * 1 シンボル分を端数だけ回して FFT し、整数ビン分と SP 位相を探す。
 * 最良の候補で補正周波数を決め、バッファをまとめて回す。候補が
 * 見つからなければ端数だけを補正し、SP 位相はそのままにする。
 * バッファは取得時にまだ補正されていない (cfo_raw_buf) 前提で呼ぶ。 */
static void oneseg_cfo_acquire(struct isdbt_oneseg *d)
{
	float frac = 0.0f, coh = 0.0f, freq;
	u32 i, n;

	/* 取得のたびに TMCC 読取数の基準を取り直す。候補が見つかった
	 * ときだけでなく、測れないとき (無信号で CP 相関が -EAGAIN) や
	 * 候補が無いときも基準を進める。進めないと、基準が古いまま残り、
	 * TMCC 読取数との比較 (フライホイールの入口) がいつまでも真に
	 * なって、取得し直しの試行へ戻れなくなる。基準を進めれば、取得の
	 * 後に TMCC が読めれば候補は合っていたことになり、読めなければ
	 * 取得し直しの試行へ進む。 */
	d->cfo_acq_tmcc_frames = d->stats.tmcc_frames;

	/* 取得の窓の位置を、CP 相関が最大の位置へ寄せる。CP 取得は、
	 * しきい値を超えた最初の位置をシンボル境界とするため、真の境界
	 * より数百標本ほど手前になることがある。データ経路はタイミングの
	 * 追従で収束するため問題にならないが、取得は 1 シンボルだけを見て
	 * SP 位相を決めるため、窓が 2 シンボルにまたがると誤った位相
	 * (揃い具合 1.0 の偽の候補) を返す。実測では、取り直しの後の取得で
	 * 窓が 399 標本手前になり、CP 相関が 1/3 に落ち、SP 位相がずれて
	 * いた。境界の前後 1024 標本の範囲で最大の位置へ寄せてから測る。 */
	{
		double mre = 0.0, mim = 0.0;
		float best_mag = -1.0f;
		u32 best_o = d->symbol_start, o, i;

		for (i = 0; i < ISDBT_ONESEG_SYMBOL_LEN; i++) {
			mre += (double)d->sample_buf[d->symbol_start + i].re;
			mim += (double)d->sample_buf[d->symbol_start + i].im;
		}
		mre /= (double)ISDBT_ONESEG_SYMBOL_LEN;
		mim /= (double)ISDBT_ONESEG_SYMBOL_LEN;
		for (o = d->symbol_start;
		     o + ISDBT_ONESEG_SYMBOL_LEN <= d->buf_len &&
			     o <= d->symbol_start + ISDBT_ONESEG_CP_LEN;
		     o++) {
			float mg = oneseg_cp_corr(d->sample_buf, o,
						  (float)mre, (float)mim);

			if (mg > best_mag) {
				best_mag = mg;
				best_o = o;
			}
		}
		d->symbol_start = best_o;
	}

	/* CP 相関の位相から端数を求める。測れなければ (相関が弱いときは
	 * -EAGAIN)、整数ビン分の探索はしない。端数が分からないまま FFT すると
	 * 最大で半ビン分のずれが残り、SP の差分相関が正しい候補と紛らわしい
	 * 値を出す (誤った候補が 0.55 まで出たことがある)。補正なしで進み、
	 * 再試行で取り直す。 */
	if (isdbt_oneseg_cp_freq(d->sample_buf, d->buf_len, d->symbol_start, &frac, &coh) != 0) {
		d->cfo_frac = 0.0f;
		oneseg_cfo_set_rate(d, 0.0f);
		/* 端数も測れていないため、前の取得の候補の一覧は当てに
		 * ならない。残すと、取り直しの試行が古い候補を順に試す
		 * ことになるため、ここで捨てる。 */
		d->cfo_n_cand = 0;
		d->cfo_cand_idx = 0;
		d->cfo_raw_buf = false;
		return;
	}
	d->cfo_frac = frac;
	/* 1 シンボル分を端数だけ回して FFT する。位相の基準はシンボルの
	 * 先頭で、定数の位相ずれは差分相関で消える。 */
	{
		double phase = 0.0;
		double step = 2.0 * 3.14159265358979323846 * (double)frac /
			      (double)ISDBT_ONESEG_OFDM_RATE_HZ;

		for (i = 0; i < ISDBT_ONESEG_SYMBOL_LEN; i++) {
			double c = cos(phase), s = sin(phase);
			float re = d->sample_buf[d->symbol_start + i].re;
			float im = d->sample_buf[d->symbol_start + i].im;

			d->cfo_buf[i].re = (float)(re * c + im * s);
			d->cfo_buf[i].im = (float)(im * c - re * s);
			phase += step;
		}
	}
	memcpy(d->fft_buf, d->cfo_buf + ISDBT_ONESEG_CP_LEN,
	       sizeof(*d->fft_buf) * ISDBT_ONESEG_FFT_SIZE);
	if (isdbt_oneseg_fft(d->fft_buf, ISDBT_ONESEG_FFT_SIZE, false) != 0)
		return; /* 起きないはずの内部エラー。補正なしで進む。 */
	n = oneseg_cfo_search(d, d->fft_buf);
	if (n > 0) {
		freq = frac + (float)d->cfo_cand[0].spacing *
			       ((float)ISDBT_ONESEG_OFDM_RATE_HZ / (float)ISDBT_ONESEG_FFT_SIZE);
		d->sp_phase_offset = d->cfo_cand[0].phase;
	} else {
		freq = frac;
	}
	oneseg_cfo_set_rate(d, freq);
	oneseg_cfo_derotate_buf(d, freq);
	d->cfo_raw_buf = false;
}

/* 同期状態だけを捨てて取り直す。入力の欠落やチャンネル切り替えの後、
 * 古い同期や TMCC の途中経過を次へ引き継がないための処理。
 * データ経路の途中経過も、古いチャンネルやタイミングのものとして
 * 同時に捨てる。 */
static void oneseg_reset_data(struct isdbt_oneseg *d)
{
	d->frame_nbytes = 0;
	d->frame_total = 0;
	d->frame_next_end = 0;
	memset(d->vit_tail, 0, sizeof(d->vit_tail));
	memset(d->bit_dly, 0, sizeof(d->bit_dly));
	d->bit_dly_pos = 0;
	/* 時間デインタリーブの遅延線と、保留中の境界の確定を捨てる。
	 * I (time_il) は捨てない。次の TMCC で同じ I が読めればそのまま使い、
	 * 違えば oneseg_time_il_update がここをもう一度呼ぶ。 */
	memset(d->time_dly, 0, sizeof(d->time_dly));
	memset(d->time_dly_pos, 0, sizeof(d->time_dly_pos));
	d->frame_end_pending = false;
	d->frame_end_delay = 0;
	d->frame_end_discard_syms = 0;
	memset(d->deint_fifo, 0, sizeof(d->deint_fifo));
	memset(d->deint_idx, 0, sizeof(d->deint_idx));
	d->deint_in_total = 0;
	d->deint_out_total = 0;
	d->deint_buf_len = 0;
	d->deint_buf_start = 0;
	d->deint_synced = false;
	/* エネルギー拡散の PRBS はフレーム先頭で ONESEG_DISP_INIT から
	 * 始まる (規格の初期値 0x4a80 を 7 ステップ進めたもの)。
	 * 最初のフレームは r=0, disp_pos=0 でリセット条件 (r < disp_pos) が
	 * 偽になるため、ここで初期値を入れておく。 */
	d->disp_state = ONESEG_DISP_INIT;
	d->disp_pos = 0;
	d->ts_q_head = 0;
	d->ts_q_tail = 0;
	d->ts_q_count = 0;
	d->cc_n = 0;
}

/* 同期の取り直し。rearm_frame が真のときは、自動取得のフレーム同期の
 * 試行も取り直す。偽のときは、取得済みの frame_off を残す。frame_off は
 * パイプライン遅延の定数で、チャンネル切り替えの前後で変わらないことが
 * 実信号での確認で分かっているため、切り替えの取り直しでは残す。
 * 内部の取り直し (TMCC を見失った場合) も、ロック後で frame_off が
 * 取得済みのときは、フライホイールのソフトな取り直しとしてこれを使い、
 * frame_off の取り直しは連続して読めない場合に限る。手動の指定値は
 * 試験用の上書きとして残す。 */
static void oneseg_reset_sync_impl(struct isdbt_oneseg *d, bool rearm_frame)
{
	d->timed = false;
	d->symbol_start = 0;
	d->symbol_index = 0;
	d->symbols_since_tmcc = 0;
	/* 乗り越えの途中経過も取り直す。連続失敗の数えは、全取り直しの
	 * ときだけ 0 に戻す (ソフトな取り直しでは引き継ぐ)。 */
	d->flywheel_hold = false;
	if (rearm_frame)
		d->tmcc_reacq_fails = 0;
	/* タイミングの追従も取り直す。取り直しの前後で周期の推定を引き継ぐと、
	 * 違う SP 位相の試行での推定が次の試行を汚染する。 */
	d->sym_period = (float)ISDBT_ONESEG_SYMBOL_LEN;
	d->sym_phase = 0.0f;
	d->stats.timing_err = 0.0f;
	d->stats.sym_period = (float)ISDBT_ONESEG_SYMBOL_LEN;
	/* 直流除去フィルタも取り直す。入力が途切れてからの続きに古い
	 * 推定を残すと、約 1.2 ms の過渡が次のシンボルへ入る。 */
	d->dc_prev_in_re = 0.0f;
	d->dc_prev_in_im = 0.0f;
	d->dc_prev_out_re = 0.0f;
	d->dc_prev_out_im = 0.0f;
	memset(&d->tmcc, 0, sizeof(d->tmcc));
	d->tmcc_valid = false;
	d->lock = ISDBT_ONESEG_UNLOCKED;
	/* 自動取得では、取り直しの後の入力列は先頭のフレーム内位置が変わる
	 * ため、フレーム同期の試行も取り直す。チャンネル切り替えでは
	 * frame_off は変わらないことが実信号での確認で分かっているため、
	 * 切り替えの取り直しは isdbt_oneseg_reset_sync_keep_frame を使う。 */
	if (rearm_frame && d->frame_off_auto) {
		d->frame_off = 0;
		d->deint_branch_off = 11;
		d->frame_sync_needed = true;
	}
	oneseg_reset_data(d);
}

static void oneseg_reset_sync(struct isdbt_oneseg *d)
{
	oneseg_reset_sync_impl(d, true);
}

void isdbt_oneseg_reset_sync_keep_frame(struct isdbt_oneseg *d)
{
	if (!d)
		return;
	oneseg_reset_sync_impl(d, false);
	/* チャンネル切り替えは、新しいチャンネルでの取り直しである。
	 * フレームのパイプライン遅延 (frame_off) は残すが、取得の基準
	 * (cfo_acq_tmcc_frames) は今の TMCC 読取数へ進める。進めないと、
	 * 前のチャンネルで読んだ TMCC の数が基準より多いまま残り、
	 * フライホイールの入口 (TMCC を読んだ後の途切れ) が真になって、
	 * 新しいチャンネルで TMCC を読む前の試行 (SP 位相の切り替え) へ
	 * 進めなくなる。連続失敗の数えも、切り替えで 0 に戻す。
	 * フライホイール内部のソフトな取り直しは、基準を残す必要がある
	 * ため、こちらではなく oneseg_reset_sync_impl を直接呼ぶ。 */
	d->cfo_acq_tmcc_frames = d->stats.tmcc_frames;
	d->tmcc_reacq_fails = 0;
	/* 候補の一覧も捨てる。候補は前のチャンネルの信号で測ったもので、
	 * 新しいチャンネルでは当てにならない。残すと、取り直しの試行が
	 * 古い候補を順に試す (1 候補あたり 816 シンボル) ことになり、
	 * 新しいチャンネルでの取得が遅れる。 */
	d->cfo_n_cand = 0;
	d->cfo_cand_idx = 0;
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
	d->cfo_buf = malloc(sizeof(*d->cfo_buf) * ISDBT_ONESEG_SYMBOL_LEN);
	d->seg_buf = malloc(sizeof(*d->seg_buf) * ISDBT_ONESEG_SEG_CARRIERS);
	d->frame_bits = malloc(ONESEG_FRAME_BUF_BYTES);
	d->vit_coded = malloc(ISDBT_ONESEG_CODED_BITS_PER_FRAME / 8 +
			      ISDBT_ONESEG_VIT_TAIL_BITS / 8);
	d->vit_hist = malloc(sizeof(*d->vit_hist) *
			     (ISDBT_ONESEG_CODED_BITS_PER_FRAME +
			      ISDBT_ONESEG_VIT_TAIL_BITS) * 2 / 3);
	d->vit_out = malloc((ISDBT_ONESEG_CODED_BITS_PER_FRAME +
			     ISDBT_ONESEG_VIT_TAIL_BITS) * 2 / 3 / 8);
	d->deint_buf = malloc(ONESEG_DEINT_BUF_BYTES);
	if (!d->sample_buf || !d->fft_buf || !d->cfo_buf || !d->seg_buf || !d->frame_bits ||
	    !d->vit_coded || !d->vit_hist || !d->vit_out || !d->deint_buf) {
		isdbt_oneseg_destroy(d);
		return -ENOMEM;
	}
	d->sample_rate = rate;
	/* 周波数オフセットの補正の初期状態。まだ取得していないため
	 * 補正周波数は 0 (NCO は恒等写像) で、バッファは未補正である。 */
	d->cfo_freq = 0.0f;
	d->cfo_frac = 0.0f;
	d->cfo_cos = 1.0;
	d->cfo_sin = 0.0;
	d->cfo_step_cos = 1.0;
	d->cfo_step_sin = 0.0;
	d->cfo_renorm_count = 0;
	d->cfo_raw_buf = true;
	d->cfo_n_cand = 0;
	d->cfo_cand_idx = 0;
	/* 入力列の先頭のフレーム内位置と、それから決まる分岐位相。
	 * 送信側はフレーム内位置 f のバイトを分岐 (f-1) mod 12 へ入れる
	 * ため、入力位置に frame_off を足したものが f になる。分岐は
	 * (f-1) mod 12 = (frame_off - 1) mod 12 だけずらす。
	 * 自動取得 (ISDBT_ONESEG_FRAME_OFF_AUTO) では、最初のフレームの
	 * Viterbi 出力から oneseg_frame_sync_trial が決める。 */
	if (cfg->frame_off == ISDBT_ONESEG_FRAME_OFF_AUTO) {
		d->frame_off = 0;
		d->deint_branch_off = 11;
		d->frame_off_auto = true;
		d->frame_sync_needed = true;
	} else {
		d->frame_off = cfg->frame_off % ISDBT_ONESEG_FRAME_BYTES;
		d->deint_branch_off = (d->frame_off + 11) % 12;
		d->frame_off_auto = false;
		d->frame_sync_needed = false;
	}
	/* データ経路の初期状態を整える。calloc だけでは PRBS の初期値
	 * (ONESEG_DISP_INIT) が入らず、最初のフレームのエネルギー拡散除去が
	 * 働かないため、ここで reset を呼ぶ。時間インタリーブ長は TMCC を
	 * 読むまで未読 (-1) とし、reset では引き継がない。 */
	oneseg_reset_sync(d);
	d->time_il = -1;
	*out = d;
	return 0;
}

void isdbt_oneseg_destroy(struct isdbt_oneseg *d)
{
	if (!d)
		return;
	free(d->sample_buf);
	free(d->fft_buf);
	free(d->cfo_buf);
	free(d->seg_buf);
	free(d->frame_bits);
	free(d->vit_coded);
	free(d->vit_hist);
	free(d->vit_out);
	free(d->deint_buf);
	free(d);
}

/* 1 シンボル分の等化済みセグメントから TMCC ビットを 1 個集める。
 * 4 本の TMCC キャリアは同じビットを運ぶため、多数決で 1 ビットにする。
 * DBPSK のため、位相の変化が π に近ければ 1、0 に近ければ 0。
 * このシンボルでフレームが読めたときは true を返す。そのシンボルは
 * フレームの最後 (位置 203) で、次のシンボルから新しいフレームになる。 */
static bool oneseg_tmcc_collect(struct isdbt_oneseg *d, const struct isdbt_oneseg_cplx *seg)
{
	u32 i, votes = 0;
	int bit;

	if (!d->tmcc.prev_valid) {
		for (i = 0; i < 4; i++)
			d->tmcc.prev[i] = seg[isdbt_oneseg_tmcc_carriers[i]];
		d->tmcc.prev_valid = true;
		return false;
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
		return false;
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
			/* LOCKED の場合は、TMCC の再読で戻さない。 */
			if (d->lock == ISDBT_ONESEG_UNLOCKED)
				d->lock = ISDBT_ONESEG_TMCC_SYNC;
			d->stats.tmcc_frames++;
			d->symbols_since_tmcc = 0;
			/* 乗り越えて再読できた回数を数え、連続失敗を 0 に戻す。 */
			if (d->flywheel_hold) {
				d->stats.flywheel_holds++;
				d->flywheel_hold = false;
			}
			d->tmcc_reacq_fails = 0;
			return true;
		}
	}
	return false;
}

/* エネルギー拡散の PRBS (STD-B31 3.5)。g(x) = x^15 + x^14 + 1、初期値は
 * 100101010000000 (D1..D15)。状態は 15 ビットで、D1 を最上位ビットに
 * 置く (初期値は 0x4a80)。1 段進めて出力ビット (D15) を返す。 */
static u8 oneseg_disp_prbs_step(u16 *state)
{
	u16 s = *state;
	u8 out = (u8)(s & 1u);
	u8 fb = (u8)(((s >> 1) ^ s) & 1u); /* D14 ^ D15 */

	*state = (u16)((s >> 1) | ((u16)fb << 14));
	return out;
}

/* 204 バイトのブロックのエネルギー拡散を解除する (その場で書き換える)。
 * blk はデインタリーブ後の符号語で、r はフレーム内の先頭バイトの位置
 * (0..13055)。同期バイト (フレーム内の 204 バイト毎の先頭) は XOR せず、
 * PRBS はシフトだけを通す。PRBS はフレームの先頭で初期化される。 */
static void oneseg_dedisperse(struct isdbt_oneseg *d, u8 *blk, u32 r)
{
	u32 i, j;

	if (r < d->disp_pos) {
		/* フレームが変わったため、PRBS を先頭から初期化する。 */
		d->disp_state = ONESEG_DISP_INIT;
		d->disp_pos = 0;
	}
	/* 処理済みの位置まで PRBS を進める。 */
	for (i = d->disp_pos; i < r; i++) {
		for (j = 0; j < 8; j++)
			oneseg_disp_prbs_step(&d->disp_state);
	}
	for (i = 0; i < ONESEG_RS_LEN; i++) {
		u8 mask = 0;

		for (j = 0; j < 8; j++)
			mask = (u8)((mask << 1) | oneseg_disp_prbs_step(&d->disp_state));
		/* 同期バイトは XOR しない。ブロックは同期バイトから始まるため、
		 * ブロック内の位置で判定する。フレーム内の位置 r は、デインタ
		 * リーブ出力のフレーム位相がずれると同期バイトの位置と合わない。 */
		if (i % ONESEG_RS_LEN != 0)
			blk[i] ^= mask;
	}
	d->disp_pos = r + ONESEG_RS_LEN;
}

/* バイトデインタリーブ (Forney (12,17)) へ 1 バイト入れて、1 バイト出す。
 * 分岐 b の FIFO の大きさは 17*(11-b) バイトで、分岐 11 は遅延 0。
 * 分岐は入力したバイト数で決まり、フレームの先頭 (1 フレームは 13,056
 * バイトで 12 の倍数) で位相が揃うため、途中からの開始でもフレームの
 * 先頭から入れれば位相は合う。FIFO の初期値は 0 で、最初の 2244 バイト
 * の出力は慣らしの 0 になる。 */
static u8 oneseg_byte_deint_feed(struct isdbt_oneseg *d, u8 in)
{
	u32 b = (d->deint_in_total + d->deint_branch_off) % 12;
	u32 delay = 17 * (11 - b);
	u8 out;

	d->deint_in_total++;
	if (delay == 0)
		return in;
	out = d->deint_fifo[b][d->deint_idx[b]];
	d->deint_fifo[b][d->deint_idx[b]] = in;
	d->deint_idx[b] = (u8)((d->deint_idx[b] + 1) % delay);
	return out;
}

/* 188 バイトの TS をキューへ出す。同期バイト、TEI、CC を確認し、
 * 最初のパケットで LOCKED になる。 */
static void oneseg_ts_emit(struct isdbt_oneseg *d, const u8 *packet)
{
	u32 i;
	u16 pid;
	u8 cc;

	if (packet[0] != 0x47) {
		/* RS の誤訂正などで同期バイトが壊れたものは出さない。 */
		d->stats.sync_loss++;
		d->stats.sync_rs_bad++;
		return;
	}
	if (packet[1] & 0x80)
		d->stats.tei++;
	pid = (u16)(((packet[1] & 0x1f) << 8) | packet[2]);
	cc = (u8)(packet[3] & 0x0f);
	/* NULL パケット (0x1fff) とペイロード無し (afc==2) は CC が
	 * 進まないため、CC の連続性は見ない。 */
	if (pid != 0x1fff && ((packet[3] >> 4) & 0x3) != 2) {
		for (i = 0; i < d->cc_n; i++) {
			if (d->cc_pid[i] == pid) {
				if (cc != (u8)((d->cc_last[i] + 1) & 0x0f))
					d->stats.cc_errors++;
				d->cc_last[i] = cc;
				break;
			}
		}
		if (i == d->cc_n && d->cc_n < 16) {
			d->cc_pid[d->cc_n] = pid;
			d->cc_last[d->cc_n] = cc;
			d->cc_n++;
		}
	}
	if (d->ts_q_count >= ISDBT_ONESEG_TS_QUEUE_PACKETS) {
		/* 取り出しが追いつかなければ、最も古いパケットを捨てる。 */
		d->ts_q_head = (d->ts_q_head + 1) % ISDBT_ONESEG_TS_QUEUE_PACKETS;
		d->ts_q_count--;
		d->stats.sync_loss++;
		d->stats.sync_queue_drop++;
	}
	memcpy(d->ts_queue[d->ts_q_tail], packet, ISDBT_ONESEG_TS_LEN);
	d->ts_q_tail = (d->ts_q_tail + 1) % ISDBT_ONESEG_TS_QUEUE_PACKETS;
	d->ts_q_count++;
	d->stats.ts_packets++;
	if (d->lock == ISDBT_ONESEG_TMCC_SYNC)
		d->lock = ISDBT_ONESEG_LOCKED;
}

/* デインタリーブ出力のバッファから、同期を探して RS ブロックを取り出す。
 * 同期は 0x47 が 204 バイト間隔で 3 個続くことで確かめる。同期が外れたら
 * 取り直す。RS で訂正できないブロックは捨てて sync_loss を数える。 */
static void oneseg_process_deint(struct isdbt_oneseg *d)
{
	u32 consumed = 0;

	for (;;) {
		u32 avail = d->deint_buf_len - consumed;
		u32 i;

		if (!d->deint_synced) {
			/* 同期を探す。バッファの先頭が同期バイトになる位置を調べる。 */
			bool found = false;

			if (avail < ONESEG_RS_LEN * 3)
				break;
			for (i = 0; i + ONESEG_RS_LEN * 2 < avail; i++) {
				if (d->deint_buf[consumed + i] == 0x47 &&
				    d->deint_buf[consumed + i + ONESEG_RS_LEN] == 0x47 &&
				    d->deint_buf[consumed + i + ONESEG_RS_LEN * 2] == 0x47) {
					/* 慣らしの区間 (最初のフレームの手前) は数えない。 */
					d->deint_synced = true;
					consumed += i;
					found = true;
					break;
				}
			}
			if (!found) {
				/* 同期が見つからなければ、最後の 2 ブロック分だけ残して捨てる。 */
				u32 keep = ONESEG_RS_LEN * 2;

				if (avail > keep)
					consumed = avail - keep;
				break;
			}
		}
		/* 同期が取れているときは、同期バイトの位置から 204 バイト単位で処理する。 */
		if (avail < ONESEG_RS_LEN)
			break;
		{
			u32 pos = d->deint_buf_start + consumed;
			u8 block[ONESEG_RS_LEN];
			u8 packet[ONESEG_RS_DATA];
			u32 r;

			if (d->deint_buf[consumed] != 0x47) {
				/* 同期が外れたため、取り直す。 */
				d->stats.sync_loss++;
				d->stats.sync_ts_miss++;
				d->deint_synced = false;
				continue;
			}
			if (pos < ONESEG_BYTE_DEINT_DELAY) {
				/* 最初のフレームの先頭より前の、慣らしの区間は捨てる。 */
				consumed += ONESEG_RS_LEN;
				continue;
			}
			/* 出力位置からフレーム内の位置を求める。出力は入力より
			 * 2244 バイト遅れ、フレームの先頭は出力位置 2244 から始まる。
			 * 入力列はフレームの先頭から frame_off バイト進んだ位置
			 * から始まるため、真の位置は frame_off だけ大きい。 */
			r = (pos - ONESEG_BYTE_DEINT_DELAY + d->frame_off) %
				ISDBT_ONESEG_FRAME_BYTES;
			memcpy(block, d->deint_buf + consumed, ONESEG_RS_LEN);
			oneseg_dedisperse(d, block, r);
			if (isdbt_oneseg_rs_correct(block, packet) == 0) {
				oneseg_ts_emit(d, packet);
			} else {
				d->stats.sync_loss++;
				d->stats.sync_rs_fail++;
			}
			consumed += ONESEG_RS_LEN;
		}
	}
	if (consumed > 0) {
		memmove(d->deint_buf, d->deint_buf + consumed, d->deint_buf_len - consumed);
		d->deint_buf_len -= consumed;
		d->deint_buf_start += consumed;
	}
}

/* フレーム同期の自動取得で、1 つの候補を確かめる RS ブロック数。 */
#define ONESEG_FRAME_SYNC_BLOCKS 3
/* 1 つの分岐で試す同期グリッドの上限。誤ったグリッドへの対処。 */
#define ONESEG_FRAME_SYNC_GRIDS 4

/* フレーム同期の自動取得で、1 ブロック分のエネルギー拡散を解除する
 * (試験用)。blk は 204 バイトで、r はフレーム内の先頭バイトの位置。
 * PRBS はフレーム先頭 (ONESEG_DISP_INIT) から r バイト分進めた状態から
 * 始める。同期バイト (先頭) は XOR しない。oneseg_dedisperse と同じ
 * 規則で、状態を持たない。 */
static void oneseg_trial_dedisperse(u8 *blk, u32 r)
{
	u16 state = ONESEG_DISP_INIT;
	u32 i, j;

	for (i = 0; i < r; i++)
		for (j = 0; j < 8; j++)
			oneseg_disp_prbs_step(&state);
	for (i = 0; i < ONESEG_RS_LEN; i++) {
		u8 mask = 0;

		for (j = 0; j < 8; j++)
			mask = (u8)((mask << 1) | oneseg_disp_prbs_step(&state));
		if (i != 0)
			blk[i] ^= mask;
	}
}

/* フレーム同期の自動取得で、デインタリーブ出力 out の pos0 から始まる
 * グリッドのブロックを frame_off の候補 f で RS 検査する。
 * nblocks 個すべて通れば true。 */
static bool oneseg_trial_rs_blocks(const u8 *out, u32 pos0, u32 f, u32 nblocks)
{
	u32 j;

	for (j = 0; j < nblocks; j++) {
		u32 p = pos0 + j * ONESEG_RS_LEN;
		u32 r;
		u8 blk[ONESEG_RS_LEN];
		u8 packet[ONESEG_RS_DATA];

		if (p + ONESEG_RS_LEN > ISDBT_ONESEG_FRAME_BYTES)
			return false;
		r = (p - ONESEG_BYTE_DEINT_DELAY + f) % ISDBT_ONESEG_FRAME_BYTES;
		memcpy(blk, out + p, ONESEG_RS_LEN);
		oneseg_trial_dedisperse(blk, r);
		if (isdbt_oneseg_rs_correct(blk, packet) != 0)
			return false;
	}
	return true;
}

/* フレーム同期の自動取得。info は 1 フレーム分の Viterbi 出力
 * (13,056 バイト) で、先頭のフレーム内位置は未知。分岐位相 (12 通り)
 * と PRBS 位相を、0x47 のグリッドと RS 検査で決める。見つかれば
 * frame_off (0..13055)、なければ -1。RS が通ることは、ランダムな
 * 内容では 16/16 のシンドロームが 0 にならないため、確かな判定になる。 */
static int oneseg_frame_sync_trial(const u8 *info)
{
	u8 out[ISDBT_ONESEG_FRAME_BYTES];
	int b;

	for (b = 0; b < 12; b++) {
		u8 fifo[12][187];
		u8 idx[12];
		u32 in_total = 0, i, grids = 0;
		u32 pos;

		memset(fifo, 0, sizeof(fifo));
		memset(idx, 0, sizeof(idx));
		/* 分岐位相 b でのバイトデインタリーブ (受信側、FIFO は空から)。
		 * oneseg_byte_deint_feed と同じ規則で、分岐は
		 * (in_total + b) mod 12、遅延は 17*(11-b)。 */
		for (i = 0; i < ISDBT_ONESEG_FRAME_BYTES; i++) {
			u32 br = (in_total + (u32)b) % 12;
			u32 delay = 17 * (11 - br);
			u8 o;

			in_total++;
			if (delay == 0) {
				o = info[i];
			} else {
				o = fifo[br][idx[br]];
				fifo[br][idx[br]] = info[i];
				idx[br] = (u8)((idx[br] + 1) % delay);
			}
			out[i] = o;
		}
		/* 0x47 が 204 バイト間隔で 3 個続くグリッドを探す。慣らしの
		 * 2244 バイトより後だけを見る。 */
		for (pos = ONESEG_BYTE_DEINT_DELAY;
		     pos + ONESEG_RS_LEN * 2 < ISDBT_ONESEG_FRAME_BYTES &&
		     grids < ONESEG_FRAME_SYNC_GRIDS;
		     pos++) {
			u32 fmod, k;

			if (out[pos] != 0x47 || out[pos + ONESEG_RS_LEN] != 0x47 ||
			    out[pos + ONESEG_RS_LEN * 2] != 0x47)
				continue;
			grids++;
			/* グリッドの先頭が同期ブロックであるため、(pos - 2244 + f) は
			 * 204 の倍数で、f mod 204 が決まる。 */
			fmod = (ONESEG_BYTE_DEINT_DELAY + ONESEG_RS_LEN -
				(pos % ONESEG_RS_LEN)) % ONESEG_RS_LEN;
			/* f mod 12 は分岐位相 b と一致しなければならない。 */
			if (fmod % 12 != (u32)((b + 1) % 12))
				continue;
			for (k = 0; k < ISDBT_ONESEG_FRAME_BYTES / ONESEG_RS_LEN; k++) {
				u32 f = fmod + k * ONESEG_RS_LEN;

				if (oneseg_trial_rs_blocks(out, pos, f, ONESEG_FRAME_SYNC_BLOCKS))
					return (int)f;
			}
		}
	}
	return -1;
}

/* 1 フレーム分の符号化ビット (19,584 バイト) を復号する。
 * Viterbi は前フレーム末尾の 192 ビットをテールとして重ね、畳み込み
 * 符号器の連続性を保つ。復号した情報ビット (13,056 バイト) をバイト
 * デインタリーブへ入れ、その出力をバッファへためる。 */
static void oneseg_process_frame(struct isdbt_oneseg *d, const u8 *frame_bits)
{
	u32 i;
	int rc;

	memcpy(d->vit_coded, d->vit_tail, ISDBT_ONESEG_VIT_TAIL_BITS / 8);
	memcpy(d->vit_coded + ISDBT_ONESEG_VIT_TAIL_BITS / 8, frame_bits,
	       ISDBT_ONESEG_CODED_BITS_PER_FRAME / 8);
	rc = oneseg_viterbi_run(d->vit_coded, ISDBT_ONESEG_CODED_BITS_PER_FRAME +
					ISDBT_ONESEG_VIT_TAIL_BITS,
				d->vit_out, d->vit_hist);
	if (rc != 0) {
		/* 起きないはずの内部エラー。フレームを捨てる。 */
		d->stats.sync_loss += ISDBT_ONESEG_TS_PER_FRAME;
		d->stats.sync_frame_drop += ISDBT_ONESEG_TS_PER_FRAME;
		return;
	}
	/* テール分の 16 バイト (128 情報ビット) を飛ばし、フレームの 13,056 バイトを使う。
	 * フレーム同期がまだなら、このフレームの Viterbi 出力から求める。
	 * 求まらなければこのフレームは捨て、次のフレームで取り直す。
	 * テールは呼び出し側が更新するため、ここで捨てても次の復号は保たれる。 */
	if (d->frame_sync_needed) {
		int f = oneseg_frame_sync_trial(d->vit_out + 16);

		if (f < 0)
			return;
		d->frame_off = (u32)f;
		d->deint_branch_off = (d->frame_off + 11) % 12;
		d->frame_sync_needed = false;
	}
	for (i = 0; i < ISDBT_ONESEG_FRAME_BYTES; i++) {
		u8 out = oneseg_byte_deint_feed(d, d->vit_out[16 + i]);

		if (d->deint_buf_len >= ONESEG_DEINT_BUF_BYTES) {
			/* バッファがあふれそうなら、古い方を捨てる。同期探索で取り直す。 */
			memmove(d->deint_buf, d->deint_buf + ONESEG_RS_LEN,
				d->deint_buf_len - ONESEG_RS_LEN);
			d->deint_buf_len -= ONESEG_RS_LEN;
			d->deint_buf_start += ONESEG_RS_LEN;
			d->deint_synced = false;
		}
		d->deint_buf[d->deint_buf_len++] = out;
		d->deint_out_total++;
	}
	oneseg_process_deint(d);
}

/* 符号化ビットを 1 ビット、フレームバッファへためる (MSB から詰める)。
 * バッファがあふれそうなら、TMCC が読めずにたまり続けた分として
 * 古いフレーム分を捨てる。このときフレーム境界の追跡は失われるため、
 * 次の TMCC 境界で取り直す。 */
static void oneseg_frame_put_bit(struct isdbt_oneseg *d, u8 bit, u8 *cur, u32 *nbits)
{
	*cur = (u8)((*cur << 1) | (bit & 1u));
	(*nbits)++;
	if (*nbits < 8)
		return;
	if (d->frame_nbytes >= ONESEG_FRAME_BUF_BYTES) {
		memmove(d->frame_bits, d->frame_bits + ONESEG_CODED_FRAME_BYTES,
			ONESEG_FRAME_BUF_BYTES - ONESEG_CODED_FRAME_BYTES);
		d->frame_nbytes -= ONESEG_CODED_FRAME_BYTES;
		d->frame_next_end = 0;
	}
	d->frame_bits[d->frame_nbytes++] = *cur;
	d->frame_total++;
	*cur = 0;
	*nbits = 0;
}

/* 時間デインタリーブ: データ番号 i の (b0,b1) を遅延線へ入れ、遅れた
 * ものを出す。遅延が 0 のときはそのまま通す。遅延線は (b0 | b1<<1) を
 * 1 バイトに詰めてためる。 */
static void oneseg_time_deint(struct isdbt_oneseg *d, u32 i, u8 b0, u8 b1,
			      u8 *b0_out, u8 *b1_out)
{
	u32 delay = isdbt_oneseg_time_deint_delay(i, d->time_il);
	u16 pos;
	u8 v;

	if (delay == 0) {
		*b0_out = b0;
		*b1_out = b1;
		return;
	}
	pos = d->time_dly_pos[i];
	v = d->time_dly[i][pos];
	d->time_dly[i][pos] = (u8)(b0 | (b1 << 1));
	d->time_dly_pos[i] = (u16)((pos + 1) % delay);
	*b0_out = (u8)(v & 1u);
	*b1_out = (u8)((v >> 1) & 1u);
}

/* TMCC から層 A の時間インタリーブ長 I を取り、変わればデータ経路を
 * 取り直す。I が変わると遅延の大きさとフレームの切れ目の位相が変わる
 * ため、遅延線とフレームの途中経過を捨てて取り直す。初めて読めたときも
 * 同じで、それまでの入力は I が分からないまま通したものとして捨てる
 * (最初の 2 フレームほどは出ない)。 */
static void oneseg_time_il_update(struct isdbt_oneseg *d)
{
	int il;

	if (!d->tmcc_valid)
		return;
	il = d->tmcc_last.layer_a.interleave;
	if (il < 0)
		il = 0;
	if (il == d->time_il)
		return;
	oneseg_reset_data(d);
	d->time_il = il;
}

/* 1 シンボル分の等化済みセグメントから、データ経路へ符号化ビットをためる。
 * frame_end は、このシンボルで TMCC フレームが読めた (フレームの最後)
 * ことを示す。 */
static void oneseg_data_symbol(struct isdbt_oneseg *d, const struct isdbt_oneseg_cplx *seg,
			       bool frame_end)
{
	u8 slot_b0[ISDBT_ONESEG_DATA_CARRIERS];
	u8 slot_b1[ISDBT_ONESEG_DATA_CARRIERS];
	u32 j = 0, k, i;
	u8 frame_byte = 0;
	u32 frame_bits = 0;

	/* データキャリアをセグメント順に抜き出す。SP の位置は等化と同じ
	 * 実効シンボル番号 (symbol_index + sp_phase_offset) で判定する。 */
	for (k = 0; k < ISDBT_ONESEG_SEG_CARRIERS; k++) {
		if (!isdbt_oneseg_is_data_carrier(k, d->symbol_index + d->sp_phase_offset))
			continue;
		if (j >= ISDBT_ONESEG_DATA_CARRIERS)
			break;
		slot_b0[j] = (seg[k].re < 0.0f) ? 1 : 0;
		slot_b1[j] = (seg[k].im < 0.0f) ? 1 : 0;
		j++;
	}
	if (j != ISDBT_ONESEG_DATA_CARRIERS)
		return; /* 起きないはずの内部エラー。シンボルを捨てる。 */
	/* 周波数デインタリーブ (data[i] = slot[table[i]]) と時間デインタリーブ、
	 * QPSK のビットデインタリーブ (b0 を 120 ビット遅らせる) を経て、
	 * 符号化ビットを (b0, b1) の順にフレームバッファへためる。
	 * 送信側の順序はビットインタリーブ -> 時間インタリーブのため、
	 * 受信側は時間デインタリーブ -> ビットデインタリーブの順になる。 */
	for (i = 0; i < ISDBT_ONESEG_DATA_CARRIERS; i++) {
		u8 b0 = slot_b0[isdbt_oneseg_freq_rand[i]];
		u8 b1 = slot_b1[isdbt_oneseg_freq_rand[i]];
		u8 b0_ti, b1_ti;
		u8 b0_out;

		oneseg_time_deint(d, i, b0, b1, &b0_ti, &b1_ti);
		b0_out = d->bit_dly[d->bit_dly_pos];
		d->bit_dly[d->bit_dly_pos] = b0_ti;
		d->bit_dly_pos = (d->bit_dly_pos + 1) % 120;
		oneseg_frame_put_bit(d, b0_out, &frame_byte, &frame_bits);
		oneseg_frame_put_bit(d, b1_ti, &frame_byte, &frame_bits);
	}
	/* フレーム境界の確定は、TMCC の境界より遅らせる。時間デインタリーブで
	 * パケット列が 95*I シンボル遅れるため、TMCC の境界の時点では、対応する
	 * パケット列の境界はまだバッファに届いていない。捨てる範囲は、バッファに
	 * ある分 (フレームの途中からの開始分) に時間デインタリーブの遅れ
	 * (95*I シンボル) を足したもの。確定までの残りは 95*I+1 シンボルで、
	 * 境界のシンボルがバッファに入ってから確定する。
	 * 部分フレームの破棄とフレーム末尾の位置決めは、確定のときに行う。 */
	if (frame_end && d->frame_next_end == 0 && !d->frame_end_pending) {
		int il = d->time_il;

		if (il < 0)
			il = 0;
		d->frame_end_pending = true;
		d->frame_end_delay = 95u * (u32)il + 1;
		d->frame_end_discard_syms =
			d->frame_nbytes / (ISDBT_ONESEG_CODED_BITS_PER_SYMBOL / 8) +
			95u * (u32)il;
	}
	/* 保留中の境界の確定。遅延が 0 になったら、捨てる範囲がバッファに揃った
	 * 時点で確定する。ビット遅延の 30 バイト分だけ遅れることがあるため、
	 * 揃うまで次のシンボルでも試す。 */
	if (d->frame_end_pending) {
		if (d->frame_end_delay > 0)
			d->frame_end_delay--;
		if (d->frame_end_delay == 0) {
			u32 discard = d->frame_end_discard_syms *
					      (ISDBT_ONESEG_CODED_BITS_PER_SYMBOL / 8) +
				      ONESEG_BIT_DEINT_DELAY_BYTES;

			if (discard <= d->frame_nbytes) {
				/* 破棄する範囲の末尾 24 バイトを、次のフレームの
				 * テールにする。 */
				memcpy(d->vit_tail, d->frame_bits + discard -
						    ISDBT_ONESEG_VIT_TAIL_BITS / 8,
				       ISDBT_ONESEG_VIT_TAIL_BITS / 8);
				memmove(d->frame_bits, d->frame_bits + discard,
					d->frame_nbytes - discard);
				d->frame_nbytes -= discard;
				/* 次に確定するフレームの末尾は、バッファの先頭から
				 * 1 フレーム分 (符号化バイト) 進んだストリーム位置になる。 */
				d->frame_next_end = d->frame_total - d->frame_nbytes +
						    ONESEG_CODED_FRAME_BYTES;
				d->frame_end_pending = false;
			}
			/* バッファが足りなければ、保留のまま次のシンボルで試す。 */
		}
	}
	/* データが揃ったフレームを、古い順に確定する。フレームの末尾は
	 * TMCC 境界の 30 バイト後に来るため、確定は TMCC 境界の次の
	 * シンボル以降になる。TMCC の読めなかったフレームがあっても、
	 * たまった分をまとめて処理する。 */
	while (d->frame_next_end != 0 && d->frame_total >= d->frame_next_end &&
	       d->frame_nbytes >= ONESEG_CODED_FRAME_BYTES) {
		oneseg_process_frame(d, d->frame_bits);
		/* 処理したフレームの末尾 24 バイトを、次のフレームのテールにする。 */
		memcpy(d->vit_tail,
		       d->frame_bits + ONESEG_CODED_FRAME_BYTES -
			       ISDBT_ONESEG_VIT_TAIL_BITS / 8,
		       ISDBT_ONESEG_VIT_TAIL_BITS / 8);
		memmove(d->frame_bits, d->frame_bits + ONESEG_CODED_FRAME_BYTES,
			d->frame_nbytes - ONESEG_CODED_FRAME_BYTES);
		d->frame_nbytes -= ONESEG_CODED_FRAME_BYTES;
		d->frame_next_end += ONESEG_CODED_FRAME_BYTES;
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
		float re = ((float)iq[2 * i] - 127.5f) / 127.5f;
		float im = ((float)iq[2 * i + 1] - 127.5f) / 127.5f;
		double c = d->cfo_cos, s = d->cfo_sin, nc;

		/* 直流除去 (1 次の高域通過)。NCO より前で行う。直流は
		 * チューナのベースバンドでは 0 Hz にあり、NCO で回すと
		 * -CFO へ移ってこのフィルタでは除去できなくなる。 */
		{
			float in_re = re, in_im = im;

			re = in_re - d->dc_prev_in_re + ONESEG_DC_BLOCK_R * d->dc_prev_out_re;
			im = in_im - d->dc_prev_in_im + ONESEG_DC_BLOCK_R * d->dc_prev_out_im;
			d->dc_prev_in_re = in_re;
			d->dc_prev_in_im = in_im;
			d->dc_prev_out_re = re;
			d->dc_prev_out_im = im;
		}

		/* NCO で回してからためる (exp(-jθ) を掛ける)。cfo_freq が
		 * 0 のときは (c, s) = (1, 0) の恒等写像になる。位相は
		 * 標本が入るたびに 1 標本分だけ進め、倍精度の漸化式で回す。 */
		d->sample_buf[d->buf_len].re = (float)(re * c + im * s);
		d->sample_buf[d->buf_len].im = (float)(im * c - re * s);
		nc = c * d->cfo_step_cos - s * d->cfo_step_sin;
		s = s * d->cfo_step_cos + c * d->cfo_step_sin;
		c = nc;
		d->cfo_cos = c;
		d->cfo_sin = s;
		if (++d->cfo_renorm_count >= ONESEG_CFO_RENORM_SAMPLES) {
			double norm = 1.0 / sqrt(c * c + s * s);

			d->cfo_cos = c * norm;
			d->cfo_sin = s * norm;
			d->cfo_renorm_count = 0;
		}
		d->buf_len++;
	}

	/* タイミング未取得で 2 シンボル分たまったら CP 相関で探す。 */
	if (!d->timed && d->buf_len >= 2 * ISDBT_ONESEG_SYMBOL_LEN) {
		u32 off = 0;

		if (isdbt_oneseg_cp_timing(d->sample_buf, d->buf_len, &off) == 0) {
			d->symbol_start = off;
			/* バッファがまだ補正されていなければ、ここで周波数
			 * オフセットを取得し、バッファをまとめて回す。
			 * 取得済みのバッファ (再試行の次の候補など) は、入るときに
			 * NCO で回っているため、ここでは何もしない。 */
			if (d->cfo_raw_buf)
				oneseg_cfo_acquire(d);
			d->timed = true;
		}
	}

	/* たまったシンボルを処理する。 */
	while (d->timed && d->buf_len - d->symbol_start >= ISDBT_ONESEG_SYMBOL_LEN) {
		float timing_err = 0.0f;
		float advance_f;
		int advance;
		u32 remain;

		memcpy(d->fft_buf, d->sample_buf + d->symbol_start + ISDBT_ONESEG_CP_LEN,
		       sizeof(*d->fft_buf) * ISDBT_ONESEG_FFT_SIZE);
		if (isdbt_oneseg_fft(d->fft_buf, ISDBT_ONESEG_FFT_SIZE, false) != 0)
			return -EINVAL; /* 起きないはずの内部エラー */
		if (isdbt_oneseg_equalize(d->fft_buf, d->symbol_index + d->sp_phase_offset,
				      d->seg_buf) != 0)
			return -EINVAL; /* 起きないはずの内部エラー */
		/* SP の位相傾きからタイミング誤差を推定し、シンボル周期と進みを
		 * 追従する。推定が信用できない (SP の位相が違う試行中など) ときは
		 * 誤差を 0 として、推定した周期のまま固定の進みで進む。 */
		if (isdbt_oneseg_timing_error(d->fft_buf, d->symbol_index + d->sp_phase_offset,
					      &timing_err) == 0) {
			if (timing_err > ONESEG_TIMING_MAX_ERR)
				timing_err = ONESEG_TIMING_MAX_ERR;
			if (timing_err < -ONESEG_TIMING_MAX_ERR)
				timing_err = -ONESEG_TIMING_MAX_ERR;
			d->stats.timing_err = timing_err;
		}
		/* CP 相関の位相から残留の周波数オフセットを測り、補正周波数を
		 * 1 次のループで追従する。相関が弱いときは更新しない。
		 * 取得直後の残留は端数の推定誤差 (数十 Hz) で、数シンボルで
		 * 追い込む。ドリフト (+13 Hz/s) はこのループで吸収する。 */
		{
			float freq_res = 0.0f, coh = 0.0f;

			if (isdbt_oneseg_cp_freq(d->sample_buf, d->buf_len, d->symbol_start,
						 &freq_res, &coh) == 0) {
				float nf;

				if (freq_res > ONESEG_CFO_FINE_MAX_STEP)
					freq_res = ONESEG_CFO_FINE_MAX_STEP;
				if (freq_res < -ONESEG_CFO_FINE_MAX_STEP)
					freq_res = -ONESEG_CFO_FINE_MAX_STEP;
				nf = d->cfo_freq + ONESEG_CFO_FINE_GAIN * freq_res;
				oneseg_cfo_set_rate(d, nf);
			}
		}
		advance_f = d->sym_period + ONESEG_TIMING_KP * timing_err;
		d->sym_period += ONESEG_TIMING_KI * timing_err;
		if (d->sym_period < ONESEG_TIMING_PERIOD_MIN)
			d->sym_period = ONESEG_TIMING_PERIOD_MIN;
		if (d->sym_period > ONESEG_TIMING_PERIOD_MAX)
			d->sym_period = ONESEG_TIMING_PERIOD_MAX;
		d->stats.sym_period = d->sym_period;
		{
			bool frame_end = oneseg_tmcc_collect(d, d->seg_buf);

			/* TMCC を読めたら層 A の I を取り、変わればデータ経路を取り直す。 */
			oneseg_time_il_update(d);
			oneseg_data_symbol(d, d->seg_buf, frame_end);
		}
		d->symbol_index++;
		d->symbols_since_tmcc++;
		d->stats.symbols++;
		/* 次のシンボルへの進みは、推定した周期に比例項を足したもの。
		 * 小数部は sym_phase へため、整数になった分だけ進む。進みが
		 * 残りの標本を超えるときは残りまでに切り、窓がバッファをはみ
		 * 出さないようにする (次の feed() で続きを処理する)。切った分は
		 * 次のシンボルの誤差として測り直され、ループが吸収する。 */
		d->sym_phase += advance_f;
		advance = (int)floorf(d->sym_phase);
		d->sym_phase -= (float)advance;
		remain = d->buf_len - d->symbol_start;
		if ((u32)advance > remain)
			advance = (int)remain;
		d->symbol_start += (u32)advance;
		/* TMCC が 4 フレーム分読めなければ、ここで同期を取り直す。
		 * ただし、ロック後に TMCC が読めたことがある途切れは、
		 * フライホイールで乗り越える。TMCC の設定 (層 A の I) は
		 * 放送中は変わらないため、短い途切れではデータ経路は前回の
		 * 設定のまま進め、取り直しの費用 (TMCC の再読とフレーム同期
		 * の試行で数フレーム分の TS を捨てる) を払わずに済む。
		 * ループの中で判定するため、1 回の試行はちょうど 816 シンボルで
		 * 区切られ、試行ごとの開始シンボルが 4 の倍数だけ進む。
		 * 誤ったタイミングで処理を続けないための措置。原因が SP 位相の
		 * ずれ (フレーム境界との食い違い) の可能性があるため、次の位相の
		 * 候補を試す。4 候補を一巡しても読めなければ、0 へ戻って繰り返す。 */
		if (d->symbols_since_tmcc >= ONESEG_SYNC_RETRY_SYMBOLS) {
			/* ロック後の途切れで、まだフライホイールの範囲内
			 * (20 フレーム) なら、取り直さずにシンボル処理を続ける。 */
			if (d->stats.tmcc_frames > d->cfo_acq_tmcc_frames &&
			    d->symbols_since_tmcc < ONESEG_TMCC_FLYWHEEL_SYMBOLS) {
				if (d->symbols_since_tmcc == ONESEG_SYNC_RETRY_SYMBOLS)
					d->flywheel_hold = true;
				continue;
			}
			/* ロック後の途切れで、フライホイールの範囲を超えたが、
			 * 連続失敗がまだ少ないときは、ソフトに取り直す。 */
			if (d->stats.tmcc_frames > d->cfo_acq_tmcc_frames &&
			    d->tmcc_reacq_fails < ONESEG_TMCC_REACQ_FAILS_MAX) {
				/* frame_off を残し、SP 位相と CFO を引き継いで
				 * 取り直す。SP の位置は (symbol_index + offset)
				 * % 4 だけで決まるため、次シンボルの実効位相を
				 * offset へ移せば、symbol_index を 0 に戻しても
				 * 位相は保たれる。CFO を引き継ぐため、入った標本は
				 * そのまま使える (buf_len は捨てない)。タイミングの
				 * 追従と TMCC の収集は取り直すため、再読には
				 * 2 フレームほどかかる。 */
				u32 eff_phase = (d->symbol_index + d->sp_phase_offset) % 4;

				/* 公開の isdbt_oneseg_reset_sync_keep_frame
				 * ではなく、内部の impl を直接呼ぶ。公開の方は
				 * チャンネル切り替え用で、取得の基準を今の TMCC
				 * 読取数へ進める。ソフトな取り直しで基準を進め
				 * ると、フライホイールの入口が偽になって、次の
				 * 取り直しが全取り直しになってしまうため、ここでは
				 * 基準と連続失敗の数えを残す。 */
				oneseg_reset_sync_impl(d, false);
				d->sp_phase_offset = eff_phase;
				/* ソフトな取り直しの回数。cfo_switches (全取り直し)
				 * には含まない。sync_loss にも含まない。 */
				d->stats.flywheel_soft_reacq++;
				d->tmcc_reacq_fails++;
				break;
			}
			/* 次の候補を試すのは、採用してから TMCC が一度も
			 * 読めていないときだけ。候補が合っていれば TMCC は
			 * 読めるため、読めた後に途切れたのは信号の側が変わった
			 * (チャンネル切替や途切れ) ことで、古い候補の一覧は
			 * もう当てにならない。そのときは候補を進めず、取り直す。
			 * 取り直しの側は下の else と同じ処理である。 */
			if (d->cfo_n_cand > 0 && d->cfo_cand_idx + 1 < d->cfo_n_cand &&
			    d->stats.tmcc_frames == d->cfo_acq_tmcc_frames) {
				/* 整数ビン分の次の候補を試す。古い補正周波数で
				 * 入った残りの標本は捨て、新しい周波数で入り直す。
				 * NCO の位相はそのまま進め、飛びは作らない。
				 * バッファは空になるため、次は入るときに回った
				 * 標本だけがたまり、取得のし直しは要らない。 */
				float freq;

				d->cfo_cand_idx++;
				freq = d->cfo_frac +
				       (float)d->cfo_cand[d->cfo_cand_idx].spacing *
					       ((float)ISDBT_ONESEG_OFDM_RATE_HZ /
						(float)ISDBT_ONESEG_FFT_SIZE);
				oneseg_cfo_set_rate(d, freq);
				d->sp_phase_offset = d->cfo_cand[d->cfo_cand_idx].phase;
				d->buf_len = 0;
			} else {
				/* 候補を使い切ったため、補正を取り直す。NCO を
				 * 止めてバッファを捨て、SP 位相の次の候補へ進む。
				 * 次の取得では CP 相関から取り直す。
				 * ロック後の途切れでは、ここに来るのはフライホイール
				 * の取り直しが 3 回連続で TMCC を読めなかったとき
				 * だけで、信号が本当に無いとみなして全取り直しする。 */
				d->cfo_n_cand = 0;
				d->cfo_cand_idx = 0;
				oneseg_cfo_set_rate(d, 0.0f);
				d->cfo_cos = 1.0;
				d->cfo_sin = 0.0;
				d->cfo_raw_buf = true;
				d->buf_len = 0;
				d->sp_phase_offset = (d->sp_phase_offset + 1) % 4;
			}
			/* TMCC が読めず全取り直しした回数。sync_loss には含まない。
			 * ソフトな取り直し (frame_off を残すもの) は
			 * flywheel_soft_reacq へ数え、ここには含まない。 */
			d->stats.cfo_switches++;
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
	u32 n = 0;

	if (!d || !out)
		return -EINVAL;
	while (n < max_packets && d->ts_q_count > 0) {
		memcpy(out + n * ISDBT_ONESEG_TS_LEN,
		       d->ts_queue[d->ts_q_head], ISDBT_ONESEG_TS_LEN);
		d->ts_q_head = (d->ts_q_head + 1) % ISDBT_ONESEG_TS_QUEUE_PACKETS;
		d->ts_q_count--;
		n++;
	}
	return (int)n;
}

int isdbt_oneseg_stats(struct isdbt_oneseg *d, struct isdbt_oneseg_stats *stats)
{
	if (!d || !stats)
		return -EINVAL;
	*stats = d->stats;
	return 0;
}

void isdbt_oneseg_reset_stats(struct isdbt_oneseg *d)
{
	if (!d)
		return;
	memset(&d->stats, 0, sizeof(d->stats));
	d->stats.sym_period = (float)ISDBT_ONESEG_SYMBOL_LEN;
	/* 取得の基準は TMCC 読取数と対で動く。読取数だけを 0 へ戻すと
	 * 基準が先の値のまま残り、次の取得判定がその分だけ遅れる。 */
	d->cfo_acq_tmcc_frames = 0;
}
