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
 *   DC 除去は、この段階では未実装である。周波数オフセットの補正は
 *   feed() の内部で行う (下の「周波数オフセットの補正」を参照)。
 *
 * ロックの状態:
 *   UNLOCKED -> TMCC_SYNC (TMCC の同期語が一致し、層 A の伝送パラメータ
 *   を読めた) -> LOCKED (TS が流れ始めた)。
 *   TMCC 復号のみの状態は TMCC_SYNC、最初の TS パケットを出力した時点
 *   で LOCKED になる。ロックはあくまで受信機内部の状態で、実信号での
 *   成立は記録 IQ による確認が必要。
 *
 * シンボルタイミングの追従:
 *   標本レートの誤差 (実測 -16.7 ppm) で真のシンボル周期が 9216 より
 *   短いため、固定の周期では FFT 窓が少しずつ遅れ、SP の補間で誤差が
 *   増える。feed() はシンボル毎に SP の位相傾きからタイミング誤差を
 *   推定し、シンボル周期と次のシンボルへの進みを 2 次のループで追従
 *   する。推定が信用できない (SP の位相が違う試行中など) ときは、固定の
 *   周期のまま進む。
 *
 * 周波数オフセットの補正:
 *   搬送波の周波数オフセット (実測 +9402 Hz、チューナーの水晶誤差に
 *   由来し、標本レートの誤差と同じ水晶のずれ) は、FFT のビンを
 *   9.5 ビンほどずらし、TMCC の DBPSK を読めなくする。feed() は、
 *   入力標本を NCO (数値制御発振器) で回転させて補正する。取得時は
 *   CP 相関の位相から搬送波間隔の端数 (1 ビン未満) を求め、1 シンボル
 *   の FFT に対する SP の差分相関で整数ビン分 (最大 32 ビン) と SP 位相
 *   を決める。整数ビン分の候補は確からしさの順に数個残し、TMCC が
 *   読めなければ次の候補へ進む。取得後はシンボル毎に CP 相関の位相
 *   から残留オフセットを測り、1 次のループで追従する (ドリフトは
 *   実測 +13 Hz/s と遅い)。タイミングの追従とは独立で、CP 相関の
 *   位相はタイミング誤差に依らず、SP の位相傾きは共通の位相回転を
 *   差で消す。DC 除去は未実装のため、DC 成分は CP 相関の平均引きで
 *   除いてから位相を測る。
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
 *
 * 標準の記述から確認したこと (STD-B31 v1.6-E2 の公開英文):
 *   - 同期変調のモード 3 は 1 セグメントあたりデータ 384、SP 36、TMCC 4、
 *     AC1 8、AC2 0 (Table 3-1)。1 フレームは 204 シンボルで、層 A の
 *     1 フレームは 64 個の RS パケット (13,056 バイト) になる。
 *   - セグメント 0 の AC1 は {7, 89, 206, 209, 226, 244, 377, 407}
 *     (Table 3-14(c))。TMCC {101, 131, 286, 349} と一致する位置関係
 *     から、表の列の読み方を確認した。
 *   - QPSK は b1 側に 120 ビットの遅延を入れるビットインタリーブ
 *     (3.9.3.2)。受信側は b0 側を 120 ビット遅らせる。
 *   - エネルギー拡散は PRBS g(x) = x^15 + x^14 + 1、初期値
 *     100101010000000 を OFDM フレーム毎に初期化し、同期バイトは
 *     XOR せずにシフトだけ通す (3.5)。送信は RS -> 拡散 -> バイト
 *     インタリーブのため、受信はバイトデインタリーブ -> 拡散解除
 *     -> RS 訂正の順になる。
 *   - バイトインタリーブは (12,17) の Forney 型で、同期バイトは遅延
 *     なしの経路 0 を通る (3.7)。送受信の合計遅延は 11 TSP。
 *   - 周波数インタリーブのうち、セグメント内キャリア回転はセグメント 0
 *     で 0 (恒等写像)、キャリアランダマイジングは Table 3-13(c) の
 *     384 項目の表 (3.11.2)。
 *   - 時間インタリーブは、送信側がデータキャリア i の QPSK シンボルを
 *     I*((5*i) mod 96) シンボル遅らせる (3.11.1)。受信側はその補数
 *     I*(95 - ((5*i) mod 96)) で戻し、送受信の合計は 95*I シンボルで
 *     全キャリアで同じになる。i は周波数デインタリーブ後のデータ番号
 *     (0..383) で、遅延の単位は OFDM シンボルである。I は TMCC の層 A
 *     から読む。パケット列が 95*I シンボル遅れるため、フレーム境界の
 *     確定も同じだけ遅らせる。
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

/* セグメント 0 の AC1 キャリア (セグメント内位置、STD-B31 Table 3-14(c))。 */
extern const u16 isdbt_oneseg_ac1_carriers[8];

/* セグメント内キャリアランダマイジング (STD-B31 Table 3-13(c)、モード 3)。
 * 回転後のデータ i は、データスロット isdbt_oneseg_freq_rand[i] へ置かれる。
 * 受信側は data[i] = slot[table[i]] で取り出す。セグメント 0 の回転は 0。 */
extern const u16 isdbt_oneseg_freq_rand[384];

/* 1 OFDM フレーム (204 シンボル) の層 A の量。 */
#define ISDBT_ONESEG_SYMBOLS_PER_FRAME 204
#define ISDBT_ONESEG_DATA_CARRIERS 384 /* 432 - SP 36 - TMCC 4 - AC1 8 */
#define ISDBT_ONESEG_CODED_BITS_PER_SYMBOL (ISDBT_ONESEG_DATA_CARRIERS * 2)
#define ISDBT_ONESEG_CODED_BITS_PER_FRAME \
	(ISDBT_ONESEG_CODED_BITS_PER_SYMBOL * ISDBT_ONESEG_SYMBOLS_PER_FRAME)
#define ISDBT_ONESEG_FRAME_BYTES 13056 /* 64 TSP x 204 バイト */
#define ISDBT_ONESEG_TS_PER_FRAME 64
/* フレーム同期の自動取得。cfg->frame_off にこの値を入れると、復調器は
 * 最初のフレームの Viterbi 出力から 0x47 のグリッドと RS 検査で
 * frame_off を求める。手動の指定値は試験用の上書きとして残す。 */
#define ISDBT_ONESEG_FRAME_OFF_AUTO ((u32)0xffffffff)
/* Viterbi のフレーム間テール (前フレーム末尾の符号化ビット数)。畳み込み
 * 符号器はフレームを跨いで連続するため、復号の前進計算を収束させる。 */
#define ISDBT_ONESEG_VIT_TAIL_BITS 192
/* TS パケットのキュー (drain_ts が取り出すまでの保持数)。 */
#define ISDBT_ONESEG_TS_QUEUE_PACKETS 256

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

/* 段階 1 の完了条件 (同期喪失 / TEI / CC = 0) を数えるための計数。
 * sync_loss は RS で訂正できず捨てたブロックと、同期が見つからず
 * 捨てた区間を数える。tei は、復調器は誤りパケットを出さずに捨てる
 * ため 0 のままになる。sync_loss の内訳は下の 5 計数の合計と一致
 * する。cfo_switches は全取り直し (frame_off の取り直しも行う
 * oneseg_reset_sync) の回数で、sync_loss には含まない。flywheel_holds は
 * TMCC が 816 シンボル読めずに取り直さず乗り越えて再読できた回数、
 * flywheel_soft_reacq は frame_off を残して取り直した回数で、どちらも
 * sync_loss には含まない。 */
struct isdbt_oneseg_stats {
	u32 symbols; /* FFT して処理した OFDM シンボル数 */
	u32 tmcc_frames; /* 同期語が一致して読めた TMCC フレーム数 */
	u32 ts_packets; /* 出した TS パケット数 */
	u32 sync_loss;
	u32 sync_rs_fail; /* RS で訂正できず捨てたブロック */
	u32 sync_ts_miss; /* 期待位置に 0x47 がなく、同期を取り直したもの */
	u32 sync_rs_bad; /* RS の誤訂正で同期バイトが壊れたもの */
	u32 sync_queue_drop; /* TS キューがあふれ、最古のパケットを捨てたもの */
	u32 sync_frame_drop; /* Viterbi の内部誤りでフレームごと捨てたもの (パケット数で数える) */
	u32 cfo_switches; /* TMCC が読めず全取り直しした回数 */
	u32 flywheel_holds; /* TMCC が 816 シンボル読めず、取り直さずに乗り越えて再読できた回数 */
	u32 flywheel_soft_reacq; /* TMCC が読めず、frame_off を残して取り直した回数 */
	u32 tei;
	u32 cc_errors;
	/* タイミング追従の診断 (計数ではなく、最後の状態)。 */
	float timing_err; /* 最後に推定したタイミング誤差 (標本数)。推定できていないときは 0。 */
	float sym_period; /* 推定したシンボル周期 (標本数)。追従していなければ 9216。 */
	/* 周波数オフセットの診断 (最後の状態)。 */
	float cfo_hz; /* 推定した周波数オフセット (Hz)。まだ取得していなければ 0。 */
};

struct isdbt_oneseg_config {
	float sample_rate; /* Hz。ISDBT_ONESEG_OFDM_RATE_HZ だけを受け付ける。 */
	/* 入力列の先頭のフレーム内位置 (情報バイト数、0..13055)。
	 * ISDBT_ONESEG_FRAME_OFF_AUTO は自動取得で、既定は自動。
	 * 手動の指定値は、試験用の上書きとして残す。
	 *
	 * 473 の由来 (ch27 の記録 IQ、2026-11-30 に測定):
	 * 入力列の先頭バイトはフレーム内位置 473 にあり、バイト
	 * デインタリーブの分岐は (473-1) mod 12 = 4、PRBS の位相は
	 * r = (pos - 2244 + 473) mod 13056 で決まる。473 は 65 + 204*2
	 * と分解でき、65 は 0x47 グリッドの位相 (最初の同期ブロックが
	 * デインタリーブ出力の 2383 バイト目にあり、慣らし 2244 バイト
	 * との差 139 から決まる) から、2 は RS 検査 (ランダムな内容は
	 * 16/16 のシンドロームが 0 にならない) から決まる。符号化
	 * ビットに直すと 473*12 = 5676 ビットで、パンクチャ周期 3 の
	 * 倍数のため、Viterbi の復号は揃ったまま情報バイトだけが
	 * ずれる。2 本の記録 (ch27_5s_2 と ch27_5s_3) と SP 位相の
	 * 試行回数が違う場合でも同じ 473 になり、破棄を 1 シンボル
	 * 減らすと 473-64 (64 = 96*2/3) になるため、破棄が入力列を
	 * 位置づける仕組みで、残りの 5676 ビットは TMCC 境界の確定と
	 * 破棄の計算と実際のフレーム先頭との間の測定済みの固定の
	 * ずれである。自動取得は、このずれをデータから測る。 */
	u32 frame_off;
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
 * パケットが無ければ 0 を返す。 */
int isdbt_oneseg_drain_ts(struct isdbt_oneseg *d, u8 *out, u32 max_packets);
int isdbt_oneseg_stats(struct isdbt_oneseg *d, struct isdbt_oneseg_stats *stats);
/* 統計の数えを 0 に戻す。同期の状態には触れない。選局ごとに統計を
 * 取り直すために、ホストが切り替えのタイミングで呼ぶ。取得の基準
 * (cfo_acq_tmcc_frames) も TMCC 読取数と一緒に 0 へ戻す。 */
void isdbt_oneseg_reset_stats(struct isdbt_oneseg *d);

/*
 * チャンネル切り替え用の同期の取り直し。内部の取り直しと同じ状態
 * (タイミング、直流除去、TMCC、ロック、データ経路) を取り直すが、
 * 取得済みの frame_off は残す。frame_off はパイプライン遅延の定数で、
 * 切り替えの前後で変わらないことが実信号での確認で分かっているため、
 * 切り替えのたびに取り直さない。切り替えは新しいチャンネルでの
 * 取得のし直しであるため、取得の基準 (採用したときの TMCC 読取数)
 * は今の読取数へ進め、フライホイールの連続失敗の数えも 0 に戻す。
 * 進めないと、前のチャンネルの TMCC 読取数が基準より多いまま残り、
 * 新しいチャンネルで読む前の試行へ進めなくなる。TMCC を見失った
 * 場合のフライホイール内部のソフトな取り直しは、基準を残す必要が
 * あるため、こちらではなく内部の処理を直接使う。
 */
void isdbt_oneseg_reset_sync_keep_frame(struct isdbt_oneseg *d);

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

/* セグメント内キャリアが、そのシンボルのデータキャリアか。
 * SP でも TMCC でも AC1 でもないキャリアがデータで、1 シンボルに
 * 384 個ある。 */
bool isdbt_oneseg_is_data_carrier(u32 seg_carrier, u32 symbol_index);

/* SP の PRBS (g(x) = x^11 + x^9 + 1) を 1 段進め、出力ビットを返す。
 * state は 11 ビットの状態 (初期値は全ビット 1 = 0x7ff)。 */
u8 isdbt_oneseg_prbs_step(u16 *state);

/* FFT 出力 (8192 ビン) からセグメント 0 の 432 キャリアを取り出し、
 * SP から推定したチャンネルで等化する。 */
int isdbt_oneseg_equalize(const struct isdbt_oneseg_cplx *fft_out, u32 symbol_index,
			  struct isdbt_oneseg_cplx *seg_out);

/* SP の位相傾きから FFT 窓のタイミング誤差を推定する。
 * fft_out は 8192 ビンの FFT 出力、symbol_index は SP 位相の基準に
 * するシンボル番号 (isdbt_oneseg_equalize と同じ実効番号)。
 * 戻り値が 0 のとき、*timing_err へ誤差 τ = 真のシンボル境界 - FFT 窓の
 * 開始 (標本数) を書く。τ < 0 は窓が境界より遅い (窓の先頭が境界の後ろ
 * にある) ことを示す。隣接 SP 間の位相差は -2π*12*τ/8192 であるため、
 * τ = -arg(S)*8192/(2π*12) で求める (S は隣接 SP の複素積の和)。
 * 隣接 SP 間の位相差は 682.67 標本で折り返すため、|τ| が 341 標本を
 * 超えると符号が反転する。取得直後の誤差はその範囲内であることを
 * 前提とする。SP の位相が合わず推定が信用できないときは -EAGAIN。 */
int isdbt_oneseg_timing_error(const struct isdbt_oneseg_cplx *fft_out, u32 symbol_index,
			      float *timing_err);

/* CP 相関の位相から周波数オフセットを推定する。x の offset の位置の
 * CP (1024 標本) と、その 8192 標本後の複製との位相差は、オフセットが
 * f Hz のとき 2π*f*8192/標本レートになる。DC 成分は、offset から
 * 9216 標本の平均を引いて除く。戻り値が 0 のとき、*freq_hz へ
 * オフセット (Hz、搬送波間隔の半分 = ±496 Hz の範囲で折り返す) を、
 * *coherence へ相関の揃い具合 (0..1、1 が完全) を書く。相関が弱い
 * (coherence が 0.5 未満の) ときは -EAGAIN。信号が無く、相関の絶対的な
 * 大きさが ONESEG_CFO_CP_MIN_POWER 未満のときも -EAGAIN (coherence は
 * 正規化した比のため、無信号の過渡でも 0.5 を超えることがある)。
 * len < offset + 9216 のときは -EINVAL。タイミング誤差には依らない
 * (位相差は 8192 標本の間隔だけで決まる)。 */
int isdbt_oneseg_cp_freq(const struct isdbt_oneseg_cplx *x, u32 len, u32 offset,
			 float *freq_hz, float *coherence);

/* 204 ビットの TMCC (B0..B203) を読む。同期語が合わなければ -EAGAIN。 */
int isdbt_oneseg_tmcc_parse(const u8 *bits, struct isdbt_oneseg_tmcc *tmcc);

/* 時間デインタリーブの受信側の遅れ (シンボル数)。データ番号 carrier
 * (0..383) と時間インタリーブ長 I から、STD-B31 3.11.1 の
 * I*(95 - ((5*carrier) mod 96)) を返す。I が 0 以下、または carrier が
 * 384 以上のときは 0 を返す。 */
u32 isdbt_oneseg_time_deint_delay(u32 carrier, int interleave);

/*
 * データ経路の純粋関数。どちらも自前実装で、外部の FEC ライブラリや
 * gr-isdbt のコードは使わない。
 *
 * Viterbi は拘束長 7、生成多項式 171/133 (8 進)、母符号化率 1/2。
 * bits は硬判定の符号化ビット (0/1) を MSB から詰めたもので、nbits 個、
 * パンクチャ後の列 (レート 2/3 は X1,Y1,Y2 を残し X2 を落としたもの)
 * として受け取る。out へは情報ビットを MSB から詰めて書き、*out_len は
 * 書いたバイト数。復号は、符号器の初期状態を 0 とする一括処理である。フレームを跨ぐ
 * 連続復号は復調器の内部で行い、この関数は呼ばない。
 * nbits が 12 の倍数でなければ -EINVAL (パンクチャ周期 4 と、出力の
 * バイト境界の両方を満たすため)、out が小さければ -ENOSPC。
 */
int isdbt_oneseg_viterbi_decode(const u8 *bits, u32 nbits, u8 *out, u32 *out_len);

/* RS(204,188) の訂正。GF(256) は原始多項式 0x11d、生成多項式の最初の
 * 連続根は 0、パリティは 16 バイト (DVB-T/ISDB-T と同じ)。訂正できた
 * (誤りが無い場合を含む) ときは 0 を返し、packet188 へ 188 バイトの
 * TS を書く。訂正できない誤りがあったときは -EBADMSG を返す。 */
int isdbt_oneseg_rs_correct(const u8 *packet204, u8 *packet188);

#ifdef __cplusplus
}
#endif

#endif /* __ISDBT_ONESEG_H__ */
