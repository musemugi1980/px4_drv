// SPDX-License-Identifier: GPL-2.0-only
/*
 * isdbt_oneseg の記録 IQ によるオフライン確認 (試験専用)。
 *
 * 使い方:
 *   isdbt_oneseg_iq <OFDM レートへ再標本化した 8 ビット I/Q> [処理する秒数] [TS 出力先] [frame-off] [切替ファイル] [切替える秒数] [切替先の開始秒数]
 *   isdbt_oneseg_iq --raw24 <2.4 MS/s の 8 ビット I/Q> [処理する秒数] [TS 出力先] [frame-off]
 *
 * 切替ファイルを指定すると、指定した秒数まで最初のファイルを入れた後、
 * 同じ復調器へ切替ファイルの指定した秒数から先を続けて入れる (チャンネル
 * 切り替えの模擬)。切り替えの前後で TS の数を数え、切り替え後に TS が
 * 出続けるかどうかで再取得を確認する。frame-off を省略すると自動取得する。
 *
 * 入力は、2.4 MS/s の記録をオフラインで OFDM レート (512/63 MHz) へ
 * 再標本化し、8 ビット符号なし I/Q 交互 (I が先) へ戻したファイルと
 * する。再標本化はこのファイルの外で行い、復調器の入力の契約
 * (OFDM レートの 8 ビット I/Q) は変えない。
 * --raw24 を付けると、生の 2.4 MS/s の 8 ビット I/Q を読み、
 * oneseg_resample で OFDM レートへ上げてから復調器へ入れる。
 * こちらが本番の受信経路 (RTL-SDR 2.4 MS/s -> ホストでアップ
 * サンプル -> 復調器) と同じつなぎ方になる。--raw24 ではチャンネル
 * 切り替えの模擬は使えない。
 *
 * 復調器へ渡しながらロックの遷移を記録し、出た TS パケットを
 * 188 バイト境界、同期バイト 0x47、transport error indicator、
 * PID ごとの continuity counter で検査する。復調器の内部の計数
 * (isdbt_oneseg_stats) とは別に、ここで数えた値も出す。
 * 段階 1 の完了条件は、同期喪失 / TEI / CC = 0 の TS が出ることで
 * あり、このプログラムの終了コードはその判定には使わない。
 * 結果の読み方は、出力の最後の要約と TMCC の表示で判断する。
 */

#include <errno.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "isdbt_oneseg.h"
#include "oneseg_resample.h"

/* 復調器の標本バッファは 4 シンボル分しかないため、1 回の feed() は
 * 1 シンボル (9216 ペア) とする。大きく渡すと、feed() の先頭で同期が
 * 捨てられて取り直しになり、連続したシンボルが処理できない。
 * (9216 ペアずつ渡すのは、USB のバルク転送の 1 回分を模した量でもある。) */
#define CHUNK_PAIRS (9216u)
#define DRAIN_MAX 256
#define TS_LEN 188
/* --raw24 で 1 回に読む 2.4 MS/s の入力 (10 ms 分)。出力は最大で
 * ceil(24000 x 640/189) + 1 = 81271 ペアで、ONESEG_RESAMPLE_MAX_OUT_PER_CALL
 * (131072 ペア) に収まる。 */
#define RAW24_CHUNK_PAIRS (24000u)

static int last_cc[8192];

/* 8 ビット I/Q と、リサンプラの float I/Q の往復。換算は復調器の
 * feed() と同じ ((値 - 127.5) / 127.5)。 */
static void raw24_u8_to_float(const u8 *in, float *out, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		out[2 * i] = ((float)in[2 * i] - 127.5f) / 127.5f;
		out[2 * i + 1] = ((float)in[2 * i + 1] - 127.5f) / 127.5f;
	}
}

static void raw24_float_to_u8(const float *in, u8 *out, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		int v0 = (int)lrintf((in[2 * i] + 1.0f) * 127.5f);
		int v1 = (int)lrintf((in[2 * i + 1] + 1.0f) * 127.5f);

		if (v0 < 0)
			v0 = 0;
		else if (v0 > 255)
			v0 = 255;
		if (v1 < 0)
			v1 = 0;
		else if (v1 > 255)
			v1 = 255;
		out[2 * i] = (u8)v0;
		out[2 * i + 1] = (u8)v1;
	}
}

static const char *lock_name(enum isdbt_oneseg_lock s)
{
	switch (s) {
	case ISDBT_ONESEG_UNLOCKED:
		return "UNLOCKED";
	case ISDBT_ONESEG_TMCC_SYNC:
		return "TMCC_SYNC";
	case ISDBT_ONESEG_LOCKED:
		return "LOCKED";
	default:
		return "?";
	}
}

static void print_layer(const char *name, const struct isdbt_oneseg_layer *l)
{
	printf("  %s: mod=%d rate=%d/%d interleave=%d segments=%d\n",
	       name, l->modulation, l->code_rate_num, l->code_rate_den,
	       l->interleave, l->segments);
}

int main(int argc, char **argv)
{
	struct isdbt_oneseg *d = NULL;
	struct isdbt_oneseg_config cfg;
	struct isdbt_oneseg_stats st;
	struct isdbt_oneseg_tmcc tmcc;
	enum isdbt_oneseg_lock lock = ISDBT_ONESEG_UNLOCKED;
	enum isdbt_oneseg_lock prev = ISDBT_ONESEG_UNLOCKED;
	FILE *in, *ts_out = NULL;
	u8 *chunk, *tsbuf;
	/* --raw24 用。生の 2.4 MS/s を読み、リサンプラで OFDM レートへ
	 * 上げ、8 ビットへ戻して stage へため、1 シンボルずつ復調器へ
	 * 渡す。stage には最大で 9215 (残り) + 81271 (1 回の出力) ペア
	 * が入るため、ONESEG_RESAMPLE_MAX_OUT_PER_CALL 分を取る。 */
	struct oneseg_resample *rs = NULL;
	u8 *rawbuf = NULL, *stagebuf = NULL;
	float *f_in = NULL, *f_out = NULL;
	u32 stage_len = 0, stage_pos = 0;
	bool raw24 = false, rs_eof = false;
	int argi = 1;
	double max_sec = -1.0;
	u32 fed_pairs = 0, ts_count = 0, ts_sync_err = 0, ts_tei = 0, ts_cc_err = 0;
	u32 next_progress;
	bool tmcc_printed = false;
	/* チャンネル切り替えの模擬。第 6 引数から切替ファイル、切替える秒数、
	 * 切替先の開始秒数 (いずれも省略可)。 */
	const char *switch_path = NULL;
	u32 switch_at_pairs = 0, switch_seek_pairs = 0;
	bool switched = false;
	u32 ts_count_at_switch = 0;
	int rc, i;

	if (argc < 2) {
		fprintf(stderr, "usage: %s <resampled-iq-u8> [seconds] [ts-out] [frame-off] [switch-file] [switch-at-sec] [switch-seek-sec]\n"
				"       %s --raw24 <raw-2.4MSps-iq-u8> [seconds] [ts-out] [frame-off]\n"
				"       frame-off を省略すると自動取得する。\n", argv[0], argv[0]);
		return 2;
	}
	if (strcmp(argv[1], "--raw24") == 0) {
		raw24 = true;
		argi = 2;
		if (argc < 3) {
			fprintf(stderr, "usage: %s --raw24 <raw-2.4MSps-iq-u8> [seconds] [ts-out] [frame-off]\n",
				argv[0]);
			return 2;
		}
	}
	if (argc >= argi + 2)
		max_sec = atof(argv[argi + 1]);
	in = fopen(argv[argi], "rb");
	if (!in) {
		perror(argv[argi]);
		return 2;
	}
	if (argc >= argi + 3) {
		ts_out = fopen(argv[argi + 2], "wb");
		if (!ts_out) {
			perror(argv[argi + 2]);
			fclose(in);
			return 2;
		}
	}
	if (!raw24 && argc >= argi + 5) {
		switch_path = argv[argi + 4];
		switch_at_pairs = (u32)(ISDBT_ONESEG_OFDM_RATE_HZ * (float)atof(argv[argi + 5]));
		if (argc >= argi + 7)
			switch_seek_pairs = (u32)(ISDBT_ONESEG_OFDM_RATE_HZ * (float)atof(argv[argi + 6]));
	}
	for (i = 0; i < 8192; i++)
		last_cc[i] = -1;

	cfg.sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ;
	/* 入力列の先頭のフレーム内位置。既定は自動取得で、第 4 引数で
	 * 手動の指定値に上書きできる。 */
	cfg.frame_off = ISDBT_ONESEG_FRAME_OFF_AUTO;
	if (argc >= argi + 4 && strcmp(argv[argi + 3], "auto") != 0)
		cfg.frame_off = (u32)atoi(argv[argi + 3]);
	rc = isdbt_oneseg_create(&d, &cfg);
	if (rc != 0) {
		fprintf(stderr, "create: %s\n", strerror(-rc));
		fclose(in);
		return 1;
	}
	chunk = malloc(CHUNK_PAIRS * 2);
	tsbuf = malloc(DRAIN_MAX * TS_LEN);
	if (!chunk || !tsbuf) {
		fprintf(stderr, "out of memory\n");
		return 1;
	}
	if (raw24) {
		rc = oneseg_resample_create(&rs);
		if (rc != 0) {
			fprintf(stderr, "resample create: %s\n", strerror(-rc));
			return 1;
		}
		rawbuf = malloc(RAW24_CHUNK_PAIRS * 2);
		f_in = malloc(sizeof(float) * 2 * RAW24_CHUNK_PAIRS);
		f_out = malloc(sizeof(float) * 2 * ONESEG_RESAMPLE_MAX_OUT_PER_CALL);
		stagebuf = malloc(ONESEG_RESAMPLE_MAX_OUT_PER_CALL * 2);
		if (!rawbuf || !f_in || !f_out || !stagebuf) {
			fprintf(stderr, "out of memory\n");
			return 1;
		}
	}

	next_progress = (u32)(ISDBT_ONESEG_OFDM_RATE_HZ * 0.5f);
	while (1) {
		size_t got;
		u32 pairs;

		if (raw24) {
			/* stage に 1 シンボル分たまるまで、生の入力を読み、
			 * リサンプルしてためる。入力の終わりでは flush で
			 * 残りを出す。 */
			while (stage_len - stage_pos < CHUNK_PAIRS && !rs_eof) {
				u32 n = 0;

				/* 消費済みの分を前に詰める。詰めないと、書き込み
				 * 位置 (stage_len) だけが伸びて stage をあふれる。
				 * 詰めた後の stage には最大で 9215 (残り) + 81271
				 * (1 回の出力) ペアが入る。 */
				if (stage_pos > 0) {
					memmove(stagebuf, stagebuf + 2 * stage_pos,
						2 * (stage_len - stage_pos));
					stage_len -= stage_pos;
					stage_pos = 0;
				}
				got = fread(rawbuf, 1, RAW24_CHUNK_PAIRS * 2, in);
				if (got == 0) {
					rc = oneseg_resample_flush(rs, f_out,
						ONESEG_RESAMPLE_MAX_OUT_PER_CALL, &n);
					if (rc != 0) {
						fprintf(stderr, "resample flush: %s\n",
							strerror(-rc));
						break;
					}
					raw24_float_to_u8(f_out, stagebuf + 2 * stage_len, n);
					stage_len += n;
					rs_eof = true;
					break;
				}
				raw24_u8_to_float(rawbuf, f_in, (u32)(got / 2));
				rc = oneseg_resample_process(rs, f_in, (u32)(got / 2),
					f_out, ONESEG_RESAMPLE_MAX_OUT_PER_CALL, &n);
				if (rc != 0) {
					fprintf(stderr, "resample process: %s\n",
						strerror(-rc));
					break;
				}
				raw24_float_to_u8(f_out, stagebuf + 2 * stage_len, n);
				stage_len += n;
			}
			if (stage_len - stage_pos == 0)
				break;
			pairs = stage_len - stage_pos;
			if (pairs > CHUNK_PAIRS)
				pairs = CHUNK_PAIRS;
			memcpy(chunk, stagebuf + 2 * stage_pos, pairs * 2);
			stage_pos += pairs;
			if (stage_pos == stage_len) {
				stage_pos = 0;
				stage_len = 0;
			}
		} else {
			/* チャンネル切り替え: 指定した秒数まで入れたら、同じ復調器へ
			 * 切替ファイルの指定した秒数から先を続けて入れる。CC の連続性は
			 * チャンネルが変わると途切れるため、検査の基準を取り直す。 */
			if (switch_path && !switched && fed_pairs >= switch_at_pairs) {
				printf("[%.3fs] switching to %s at %.3fs\n",
				       fed_pairs / ISDBT_ONESEG_OFDM_RATE_HZ, switch_path,
				       switch_seek_pairs / ISDBT_ONESEG_OFDM_RATE_HZ);
				fflush(stdout);
				ts_count_at_switch = ts_count;
				fclose(in);
				in = fopen(switch_path, "rb");
				if (!in) {
					perror(switch_path);
					break;
				}
				if (switch_seek_pairs > 0 &&
				    fseek(in, (long)(switch_seek_pairs * 2u), SEEK_SET) != 0) {
					perror("switch seek");
					break;
				}
				for (i = 0; i < 8192; i++)
					last_cc[i] = -1;
				tmcc_printed = false;
				switched = true;
			}
			got = fread(chunk, 1, CHUNK_PAIRS * 2, in);
			pairs = (u32)(got / 2);

			if (pairs == 0)
				break;
		}
		if (max_sec > 0.0 && fed_pairs >= (u32)(ISDBT_ONESEG_OFDM_RATE_HZ * (float)max_sec))
			break;
		rc = isdbt_oneseg_feed(d, chunk, pairs);
		if (rc != 0) {
			fprintf(stderr, "feed at %u pairs: %s\n", fed_pairs, strerror(-rc));
			break;
		}
		fed_pairs += pairs;

		rc = isdbt_oneseg_lock_state(d, &lock);
		if (rc == 0 && lock != prev) {
			printf("[%.3fs] lock %s -> %s\n",
			       fed_pairs / ISDBT_ONESEG_OFDM_RATE_HZ,
			       lock_name(prev), lock_name(lock));
			fflush(stdout);
			prev = lock;
		}
		/* TMCC は同期が切れると消えるため、読めた時点で一度だけ表示する。 */
		if (!tmcc_printed && isdbt_oneseg_tmcc(d, &tmcc) == 0) {
			printf("[%.3fs] TMCC: sync=0x%04x segment_type=%u system_id=%u switching=%u ews=%d partial_cur=%d partial_next=%d parity_checked=%d\n",
			       fed_pairs / ISDBT_ONESEG_OFDM_RATE_HZ,
			       tmcc.sync_word, tmcc.segment_type, tmcc.system_id,
			       tmcc.switching_indicator, tmcc.ews_flag, tmcc.partial_current,
			       tmcc.partial_next, tmcc.parity_checked);
			print_layer("layer A", &tmcc.layer_a);
			print_layer("layer B", &tmcc.layer_b);
			print_layer("layer C", &tmcc.layer_c);
			fflush(stdout);
			tmcc_printed = true;
		}

		for (;;) {
			int n = isdbt_oneseg_drain_ts(d, tsbuf, DRAIN_MAX);
			int k;

			if (n <= 0)
				break;
			for (k = 0; k < n; k++) {
				u8 *p = tsbuf + k * TS_LEN;
				int pid = ((p[1] & 0x1f) << 8) | p[2];
				int afc = (p[3] >> 4) & 0x3;
				int cc = p[3] & 0x0f;

				ts_count++;
				if (p[0] != 0x47)
					ts_sync_err++;
				if (p[1] & 0x80)
					ts_tei++;
				if (afc == 1 || afc == 3) {
					if (last_cc[pid] >= 0 && cc != last_cc[pid] &&
					    cc != ((last_cc[pid] + 1) & 0x0f))
						ts_cc_err++;
					last_cc[pid] = cc;
				}
			}
			if (ts_out)
				fwrite(tsbuf, TS_LEN, n, ts_out);
		}

		if (fed_pairs >= next_progress) {
			if (isdbt_oneseg_stats(d, &st) == 0) {
				printf("[%.3fs] lock=%s symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tau=%.1f period=%.3f cfo=%.1f\n",
				       fed_pairs / ISDBT_ONESEG_OFDM_RATE_HZ,
				       lock_name(lock), st.symbols, st.tmcc_frames,
				       st.ts_packets, st.sync_loss, st.timing_err, st.sym_period,
				       st.cfo_hz);
				fflush(stdout);
			}
			next_progress += (u32)(ISDBT_ONESEG_OFDM_RATE_HZ * 0.5f);
		}
	}

	printf("--- final: fed %.3fs (%u pairs) ---\n",
	       fed_pairs / ISDBT_ONESEG_OFDM_RATE_HZ, fed_pairs);
	if (isdbt_oneseg_stats(d, &st) == 0) {
		printf("demod stats: lock=%s symbols=%u tmcc_frames=%u ts_packets=%u sync_loss=%u tei=%u cc_errors=%u tau=%.1f period=%.3f cfo=%.1f\n",
		       lock_name(lock), st.symbols, st.tmcc_frames, st.ts_packets,
		       st.sync_loss, st.tei, st.cc_errors, st.timing_err, st.sym_period,
		       st.cfo_hz);
	}
	printf("harness TS check: packets=%u sync_err=%u tei=%u cc_err=%u\n",
	       ts_count, ts_sync_err, ts_tei, ts_cc_err);
	if (switched)
		printf("switch: packets before=%u after=%u\n",
		       ts_count_at_switch, ts_count - ts_count_at_switch);
	rc = isdbt_oneseg_tmcc(d, &tmcc);
	if (rc == 0) {
		printf("TMCC: sync=0x%04x segment_type=%u system_id=%u switching=%u ews=%d partial_cur=%d partial_next=%d parity_checked=%d\n",
		       tmcc.sync_word, tmcc.segment_type, tmcc.system_id,
		       tmcc.switching_indicator, tmcc.ews_flag, tmcc.partial_current,
		       tmcc.partial_next, tmcc.parity_checked);
		print_layer("layer A", &tmcc.layer_a);
		print_layer("layer B", &tmcc.layer_b);
		print_layer("layer C", &tmcc.layer_c);
	} else {
		printf("TMCC: not read (%s)\n", strerror(-rc));
	}

	free(tsbuf);
	free(chunk);
	free(rawbuf);
	free(stagebuf);
	free(f_in);
	free(f_out);
	oneseg_resample_destroy(rs);
	isdbt_oneseg_destroy(d);
	if (ts_out)
		fclose(ts_out);
	fclose(in);
	return 0;
}
