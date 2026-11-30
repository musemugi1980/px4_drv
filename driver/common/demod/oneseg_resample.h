// SPDX-License-Identifier: GPL-2.0-only
/*
 * ISDB-T ワンセグ用の標本レート変換 (oneseg_resample.h)
 *
 * RTL-SDR の 2.4 MS/s から、復調器の OFDM レート (512/63 MHz =
 * 8.126984 MHz) へ、ホスト側でアップサンプルする。復調器の前段に置く
 * 信号処理のため、復調器と同じく driver/common/demod/ に置く。
 * signal/ はカーネルモジュールと共用する整数演算の層のため、浮動小数点
 * を使うこの部品の置き場にはならない。
 *
 * 変換は 640/189 のポリフェーズ FIR (scipy.signal.resample_poly と
 * 同じ設計で、オフライン試験の再標本化と一致させる):
 *   - 係数は Kaiser 窓 (β=5.0) の窓付き sinc、12801 タップ
 *     (half_len = 10 x 640)。遮断は入力のナイキスト 1.2 MHz。
 *   - 通過域は 1.0 MHz まで平坦で、1.2 MHz で -7.6 dB、2 MHz 以上で
 *     通過域から約 -83 dB。1seg のセグメント幅 429 kHz は通過域の
 *     内側に十分収まる。8 ビット入力の信号対雑音比 (~48 dB) に対し、
 *     折り返しとイメージの抑圧は余裕がある。
 *   - 係数は中心対称で正味の遅延は 0。scipy の出力とのアライメントは、
 *     インパルス試験で一致を確認してある (入力 100 番目のインパルス
 *     が出力 339 番目 = round(100 x 640/189) に現れる)。
 *   - 出力 1 標本あたり 20〜21 タップの積和で、5 秒分の入力
 *     (12,000,000 ペア -> 40,634,921 ペア) で約 1.7 GMAC。
 *
 * 入出力は float の I/Q 交互 (I が先、-1.0..1.0) で、復調器の
 * feed() が受ける 8 ビット I/Q と同じ換算
 * ((値 - 127.5) / 127.5) を使う。呼び出し側で 8 ビットと float の
 * 往復をし、復調器の入力の契約 (OFDM レートの 8 ビット I/Q) は変えない。
 *
 * ストリーミング API: process() は渡された入力から出せる分だけ出し、
 * flush() は列の末尾をゼロで埋めて残りを出す。出力の総数は
 * ceil(入力ペア数 x 640/189) になる。入力列の先頭と末尾の外側は
 * ゼロとみなす (scipy の padtype='constant' と同じ)。
 *
 * この層は浮動小数点を使うため、カーネルモジュールへ組み込めない。
 * driver/Kbuild へ追加しないこと。oneseg_resample.c の先頭にも同じ
 * 趣旨の #error を置いてある。
 */

#ifndef __ONESEG_RESAMPLE_H__
#define __ONESEG_RESAMPLE_H__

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

#ifdef __cplusplus
extern "C" {
#endif

/* 入力の標本レート (RTL-SDR の 2.4 MS/s)。 */
#define ONESEG_RESAMPLE_IN_RATE_HZ 2400000.0
/* 出力の標本レート (OFDM レート 512/63 MHz)。2.4 MHz x 640/189。 */
#define ONESEG_RESAMPLE_OUT_RATE_HZ (2400000.0 * 640.0 / 189.0)
/* 変換比。 */
#define ONESEG_RESAMPLE_UP 640
#define ONESEG_RESAMPLE_DOWN 189
/* FIR の片側の長さ (入力標本で 10 標本分) とタップ数。 */
#define ONESEG_RESAMPLE_HALF_LEN (10 * ONESEG_RESAMPLE_UP)
#define ONESEG_RESAMPLE_TAPS (2 * ONESEG_RESAMPLE_HALF_LEN + 1)
/* 1 回の process() で出す出力の上限の目安。呼び出し側はこの数の
 * float ペア (x 2) が入る出力バッファを用意する。 */
#define ONESEG_RESAMPLE_MAX_OUT_PER_CALL 131072

struct oneseg_resample;

/* 変換器を作る。係数を生成するため、失敗時は -ENOMEM を返す。 */
int oneseg_resample_create(struct oneseg_resample **out);
void oneseg_resample_destroy(struct oneseg_resample *r);
/* 状態を初期状態へ戻す。係数は作り直さない。 */
void oneseg_resample_reset(struct oneseg_resample *r);

/* float の I/Q 交互 (I が先) を nin ペア入れ、出た分を out へ書く。
 * out_cap は out に入るペア数。*n_out に出したペア数を返す。
 * 出力は、中心の入力標本が入り済みのものだけ出すため、入力の末尾
 * 10 ペア分にあたる出力は次回以降へ遅れる。out_cap には、今回の入力
 * から出る最大で ceil(nin x 640/189) + 1 ペアが入る大きさが必要で、
 * 足りなければ -ENOSPC を返して入力を一切消費しない (履歴が 128
 * ペアしかなく、出し残した出力を後の入力では作れないため)。
 * 引数が不正なときは -EINVAL。
 * 処理した入力は内部で保持しないため、呼び出し側は in を使い回してよい。
 */
int oneseg_resample_process(struct oneseg_resample *r, const float *in,
			    u32 nin, float *out, u32 out_cap, u32 *n_out);

/* 入力の終わりを告げ、残りの出力を出す。総出力は
 * ceil(入れたペア数 x 640/189) になる。入力列の末尾の外側はゼロと
 * みなす。*n_out に出したペア数を返す。すべて出し切ったら、次回の
 * flush() は *n_out = 0 を返す。 */
int oneseg_resample_flush(struct oneseg_resample *r, float *out,
			  u32 out_cap, u32 *n_out);

/* 入れた入力ペア数と出した出力ペア数を返す。 */
void oneseg_resample_counts(const struct oneseg_resample *r,
			    u64 *in_total, u64 *out_total);

#ifdef __cplusplus
}
#endif

#endif /* __ONESEG_RESAMPLE_H__ */
