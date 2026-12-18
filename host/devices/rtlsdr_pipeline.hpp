// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTL-SDR の IQ から TS を出す信号処理のパイプライン (rtlsdr_pipeline.h)
 *
 * RtlsdrDevice が使う、USB に依存しない部分だけを切り出した層。2.4 MS/s
 * の 8 ビット I/Q を受け、アップサンプラ (640/189) で OFDM レート
 * (8.126984 MHz) へ変換し、ソフトウェア復調器へ渡して 188 バイトの TS
 * を出す。USB の I/O は含まず、記録した IQ からの単体試験ができる形に
 * する。8 ビットと float の往復の換算は、復調器の feed() と同じ
 * ((値 - 127.5) / 127.5) を使う。float から 8 ビットへの戻しは飽和させ、
 * クリップのピークで折り返さない (符号なしバイトへの単純なキャストは、
 * 127 を -128 へ折り返すため使わない)。
 *
 * チャンネル切り替えの取り直しは ResetForRetune() で行う。リサンプラの
 * 状態と復調器の同期状態 (タイミング、直流除去、TMCC、ロック、データ
 * 経路) を取り直すが、取得済みの frame_off は残す。frame_off は
 * パイプライン遅延の定数で、切り替えの前後で変わらないことが実信号での
 * 確認で分かっているため、切り替えのたびに取り直さない。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "isdbt_oneseg.h"
#include "oneseg_resample.h"

namespace px4 {

class RtlsdrPipeline final {
public:
	RtlsdrPipeline();
	~RtlsdrPipeline();

	// cannot copy
	RtlsdrPipeline(const RtlsdrPipeline &) = delete;
	RtlsdrPipeline& operator=(const RtlsdrPipeline &) = delete;

	/* リサンプラと復調器を作る。失敗時は負の errno を返す。 */
	int Init();
	void Term();
	bool IsReady() const noexcept { return ready_; }

	/* 2.4 MS/s の 8 ビット I/Q (I が先、交互) を入れる。bytes は偶数で
	 * なければ -EINVAL。内部で 10 ms 分 (24000 ペア) ずつに分けて処理
	 * する。復調器へは 1 シンボル (9216 ペア) ずつ渡す。復調器の標本
	 * バッファは 4 シンボル分しかなく、大きく渡すと feed() の先頭で
	 * 同期が捨てられて取り直しになり、連続したシンボルが処理できない。
	 * リサンプラの出力をためる段 (stage_) で 1 シンボル分を揃えてから
	 * 渡し、端数は次の FeedIq() へ持ち越す。復調器の入力が OFDM レート
	 * の 8 ビット I/Q である契約は、この層の内側で守る。 */
	int FeedIq(const std::uint8_t *iq, std::size_t bytes);
	/* 188 バイトの TS を最大 max_packets 個出す。戻り値は出した
	 * パケット数。パケットが無ければ 0 を返す。 */
	int DrainTs(std::uint8_t *out, std::uint32_t max_packets);
	/* 復調器が LOCKED か。まだロックしていなければ false。 */
	bool IsLocked();
	/* チャンネル切り替え用の取り直し (frame_off は残す)。 */
	void ResetForRetune();
	/* 統計の数えだけを 0 へ戻す。同期の取り直しとは別で、ホストが
	 * 選局のたびに呼ぶ。 */
	void ResetStats();
	/* 復調器の計数と、リサンプラの入出力ペア数を返す。 */
	int GetDemodStats(struct isdbt_oneseg_stats *stats);
	void GetResampleCounts(std::uint64_t *in_total, std::uint64_t *out_total) const noexcept;
	std::uint64_t FedPairs() const noexcept { return fed_pairs_; }
	std::uint64_t TsPackets() const noexcept { return ts_packets_; }

	/* 1 回に処理する 2.4 MS/s の入力 (10 ms 分)。
	 * バイト数 (48128) はエンドポイントの最大パケット (512 バイト) の
	 * 倍数にすること。倍数でないと macOS の libusb が
	 * LIBUSB_ERROR_OVERFLOW (-EOVERFLOW) を返して読み出しが失敗する。
	 * 10 ms 分 (24000 ペア) に最も近い倍数を選んである。 */
	static constexpr std::size_t kIqChunkPairs = 24064;
	/* 復調器へ 1 回に渡す OFDM レートの入力 (1 シンボル分)。 */
	static constexpr std::size_t kDemodFeedPairs = 9216;

private:
	static void U8ToFloat(const std::uint8_t *in, float *out, std::size_t pairs) noexcept;
	static void FloatToU8(const float *in, std::uint8_t *out, std::size_t pairs) noexcept;

	struct oneseg_resample *resample_ = nullptr;
	struct isdbt_oneseg *demod_ = nullptr;
	std::vector<float> float_in_;
	std::vector<float> float_out_;
	std::vector<std::uint8_t> u8_out_;
	/* リサンプラの出力をため、1 シンボル分ずつ復調器へ渡す段。
	 * stage_len_ はためたペア数、stage_pos_ は渡し済みのペア数。 */
	std::vector<std::uint8_t> stage_;
	std::size_t stage_len_ = 0;
	std::size_t stage_pos_ = 0;
	std::uint64_t fed_pairs_ = 0;
	std::uint64_t ts_packets_ = 0;
	bool ready_ = false;
};

} // namespace px4
