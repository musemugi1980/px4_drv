// SPDX-License-Identifier: GPL-2.0-only
/*
 * ISDB-T ワンセグのソフトウェア復調器 (isdbt_oneseg.h)
 *
 * RTL-SDR ドングル (RTL2832U) から得た 8 ビット I/Q を入力に、ISDB-T の
 * 中央セグメント (層 A、モード 3、GI 1/8、QPSK、内符号 2/3) を復調して
 * 188 バイトの TS を出す、ホスト側 (Windows/macOS/Linux ユーザーランド)
 * の共通層。ARIB STD-B31 から自前で実装する (gr-isdbt のコードは
 * GPL-3.0-or-later のため移植できない)。
 *
 * この層は浮動小数点を使うため、カーネルモジュールへ組み込めない。
 * driver/Kbuild へ追加しないこと。isdbt_oneseg.c の先頭にも同じ趣旨の
 * #error を置いてある。
 *
 * 入力の契約:
 *   feed() へ渡す I/Q は、OFDM の標本レート (512/63 MHz = 8.126984 MHz)
 *   の 8 ビット符号なし I/Q 交互 (RTL2832U の形式、I が先) とする。
 *   RTL-SDR の 2.4 MS/s から OFDM レートへのデシメーションは、段階 1 の
 *   残りの作業であり、この段階の feed() は 2.4 MS/s を受け付けない
 *   (create() で標本レートを検査し、OFDM レート以外は -EINVAL)。
 *   DC 除去と周波数オフセットの補正も、この段階では未実装である。
 *
 * ロックの状態:
 *   UNLOCKED -> TMCC_SYNC (TMCC の同期語が一致し、層 A の伝送パラメータ
 *   を読めた) -> LOCKED (TS が流れ始めた)。
 *   この段階の骨格では、Viterbi/RS のデータ経路が未実装のため、LOCKED
 *   には到達しない。TMCC_SYNC が到達できる上限である。
 *
 * 戻り値は負の errno (リポジトリの共通の約束)。-ENOSYS は「未実装」
 * (成功のふりをしないための明示の値) である。
 *
 * 検証が残る仮定 (記録した IQ での確認が必要):
 *   - SP の位置は、セグメント内で 12 キャリア間隔、シンボルごとに
 *     3 キャリアずつ回転する (DVB-T と同じ形と仮定)。
 *   - SP の参照値は、PRBS g(x) = x^11 + x^9 + 1 をシンボルごとに全ビット
 *     1 から全帯域へ走査して生成し、Wi = 0 を +1、Wi = 1 を -1 とする
 *     (STD-B31 Table 3-16 の注記と同じ生成方法と仮定)。
 *   - TMCC の DBPSK の位相基準は、全キャリアで +1 とする。
 *   - TMCC の同期語は 0x35EE / 0xCA11 (STD-B31 3.15 の記述から確認)。
 */

#ifndef __ISDBT_ONESEG_H__
#define __ISDBT_ONESEG_H__

#if defined(__linux__) && !defined(PX4_USERLAND)
#include <linux/types.h>
#elif defined(__APPLE__) || defined(PX4_USERLAND)
#include "misc_posix.h"
#include <stdint.h>
typedef uint64_t u64;
typedef int64_t s64;
#elif defined(_WIN32) || defined(_WIN64)
#include "misc_win.h"
#include <stdint.h>
/* misc_win.h は 32 bit までの型だけを定義するため、64 bit の型をここで補う。 */
typedef uint64_t u64;
typedef int64_t s64;
#endif

#ifndef __KERNEL__
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* モード 3、GI 1/8 の OFDM パラメータ (ARIB STD-B31 Table 3-2、3-6)。 */
#define ISDBT_ONESEG_FFT_SIZE 8192
#define ISDBT_ONESEG_CP_LEN 1024
#define ISDBT_ONESEG_SYMBOL_LEN (ISDBT_ONESEG_FFT_SIZE + ISDBT_ONESEG_CP_LEN)
#define ISDBT_ONESEG_SEG_CARRIERS 432
#define ISDBT_ONESEG_CHANNEL_CARRIERS 5617
#define ISDBT_ONESEG_SEGMENT0_FIRST 2592 /* 13 セグメント中、セグメント 0 は 7 番目 */
#define ISDBT_ONESEG_DC_CARRIER 2808 /* 5617 キャリアの中心が DC */
#define ISDBT_ONESEG_TS_LEN 188
#define ISDBT_ONESEG_TMCC_BITS 204
#define ISDBT_ONESEG_TMCC_PARITY_BITS 82

/* TMCC の同期語 (STD-B31 3.15)。フレームのパリティで交互に現れる。 */
#define ISDBT_ONESEG_TMCC_SYNC_W0 0x35EE
#define ISDBT_ONESEG_TMCC_SYNC_W1 0xCA11

/* OFDM の標本レート (512/63 MHz)。feed() が受け付ける唯一のレート。 */
#define ISDBT_ONESEG_OFDM_RATE_HZ 8126984.0f

/* セグメント 0 の TMCC キャリア (セグメント内位置、STD-B31 Table 3-15(c) 同期変調)。 */
extern const u16 isdbt_oneseg_tmcc_carriers[4];

struct isdbt_oneseg_cplx {
	float re;
	float im;
};

enum isdbt_oneseg_lock {
	ISDBT_ONESEG_UNLOCKED = 0,
	ISDBT_ONESEG_TMCC_SYNC,
	ISDBT_ONESEG_LOCKED,
};

/* TMCC の搬送波変調方式 (STD-B31 Table 3-28)。 */
enum isdbt_oneseg_mod {
	ISDBT_ONESEG_MOD_DQPSK = 0,
	ISDBT_ONESEG_MOD_QPSK = 1,
	ISDBT_ONESEG_MOD_16QAM = 2,
	ISDBT_ONESEG_MOD_64QAM = 3,
	ISDBT_ONESEG_MOD_UNUSED = 7,
};

/* TMCC の 13 ビットの階層パラメータ (STD-B31 3.15.6)。
 * 未使用の階層は modulation = ISDBT_ONESEG_MOD_UNUSED、code_rate_num/den = 0、
 * interleave = -1 になる。segments は 4 ビットの値そのまま。 */
struct isdbt_oneseg_layer {
	int modulation;
	int code_rate_num;
	int code_rate_den;
	int interleave; /* モード 3 での時間インタリーブ長 I (0/1/2/4)。-1 は未使用・予約。 */
	int segments;
};

/* TMCC の 204 ビットから読んだ内容。BCH のパリティ検査は未実装のため、
 * parity_checked は常に false である。 */
struct isdbt_oneseg_tmcc {
	u16 sync_word;
	u8 segment_type;
	u8 system_id;
	u8 switching_indicator;
	bool ews_flag;
	bool partial_current;
	bool partial_next;
	struct isdbt_oneseg_layer layer_a;
	struct isdbt_oneseg_layer layer_b;
	struct isdbt_oneseg_layer layer_c;
	bool parity_checked;
};

/* 段階 1 の完了条件 (同期喪失 / TEI / CC = 0) を数えるための計数。 */
struct isdbt_oneseg_stats {
	u32 symbols; /* FFT して処理した OFDM シンボル数 */
	u32 tmcc_frames; /* 同期語が一致して読めた TMCC フレーム数 */
	u32 ts_packets; /* 出した TS パケット数 (データ経路が未実装のため 0) */
	u32 sync_loss;
	u32 tei;
	u32 cc_errors;
};

struct isdbt_oneseg_config {
	float sample_rate; /* Hz。ISDBT_ONESEG_OFDM_RATE_HZ だけを受け付ける。 */
};

struct isdbt_oneseg;

/* 復調器を作る。cfg->sample_rate が OFDM レートでなければ -EINVAL。 */
int isdbt_oneseg_create(struct isdbt_oneseg **out, const struct isdbt_oneseg_config *cfg);
void isdbt_oneseg_destroy(struct isdbt_oneseg *d);

/* 8 ビット符号なし I/Q 交互 (I が先) を npairs 個 (I/Q ペア数) 入れる。
 * 復調器は USB を直接呼ばず、ここへ渡された標本だけから処理する。 */
int isdbt_oneseg_feed(struct isdbt_oneseg *d, const u8 *iq, u32 npairs);
int isdbt_oneseg_lock_state(struct isdbt_oneseg *d, enum isdbt_oneseg_lock *state);
/* 最後に読めた TMCC。まだ読めていなければ -EAGAIN。 */
int isdbt_oneseg_tmcc(struct isdbt_oneseg *d, struct isdbt_oneseg_tmcc *tmcc);
/* 188 バイトの TS を最大 max_packets 個出す。戻り値は出したパケット数。
 * データ経路が未実装のため、この段階では常に -ENOSYS を返す。 */
int isdbt_oneseg_drain_ts(struct isdbt_oneseg *d, u8 *out, u32 max_packets);
int isdbt_oneseg_stats(struct isdbt_oneseg *d, struct isdbt_oneseg_stats *stats);

/*
 * 単体試験から呼べる純粋関数。
 */

/* 基数 2 の FFT (in-place)。n は 2 の冪でなければ -EINVAL。
 * 順方向は X[k] = Σ x[n] e^(-2πi kn/N)、逆方向は 1/N を掛けた
 * x[n] = (1/N) Σ X[k] e^(+2πi kn/N)。 */
int isdbt_oneseg_fft(struct isdbt_oneseg_cplx *x, u32 n, bool inverse);

/* CP 相関でシンボルタイミングを探す。x の中から、CP (1024 標本) と
 * その 8192 標本後の複製との相関が、平均電力から決まるしきい値を
 * 最初に超えるオフセットを返す。最も早いシンボル境界を選ぶためで、
 * シンボルを飛ばさない。超える位置は真の境界より数百標本ほど手前に
 * なるが、CP の範囲内の巡回シフトであり、等化で吸収される。
 * しきい値を超える位置が無ければ、最大の相関を持つオフセットを返す。
 * len < ISDBT_ONESEG_SYMBOL_LEN のときは -EINVAL。 */
int isdbt_oneseg_cp_timing(const struct isdbt_oneseg_cplx *x, u32 len, u32 *offset);

/* セグメント内キャリアが、そのシンボルの散在パイロット (SP) か。 */
bool isdbt_oneseg_is_sp(u32 seg_carrier, u32 symbol_index);

/* SP の PRBS (g(x) = x^11 + x^9 + 1) を 1 段進め、出力ビットを返す。
 * state は 11 ビットの状態 (初期値は全ビット 1 = 0x7ff)。 */
u8 isdbt_oneseg_prbs_step(u16 *state);

/* FFT 出力 (8192 ビン) からセグメント 0 の 432 キャリアを取り出し、
 * SP から推定したチャンネルで等化する。 */
int isdbt_oneseg_equalize(const struct isdbt_oneseg_cplx *fft_out, u32 symbol_index,
			  struct isdbt_oneseg_cplx *seg_out);

/* 204 ビットの TMCC (B0..B203) を読む。同期語が合わなければ -EAGAIN。 */
int isdbt_oneseg_tmcc_parse(const u8 *bits, struct isdbt_oneseg_tmcc *tmcc);

/*
 * データ経路の残り (この段階では未実装で、-ENOSYS を返す)。
 * Viterbi は拘束長 7、母符号化率 1/2 (層 A は 2/3 へパンクチャ)。
 * RS は (204,188) で、204 バイトから 188 バイトの TS を取り出す。
 */
int isdbt_oneseg_viterbi_decode(const u8 *bits, u32 nbits, u8 *out, u32 *out_len);
int isdbt_oneseg_rs_correct(const u8 *packet204, u8 *packet188);

#ifdef __cplusplus
}
#endif

#endif /* __ISDBT_ONESEG_H__ */
