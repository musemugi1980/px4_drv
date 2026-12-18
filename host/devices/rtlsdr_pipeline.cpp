// RtlsdrPipeline - RTL-SDR の IQ から TS を出す信号処理のパイプライン

#include "rtlsdr_pipeline.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>

namespace px4 {

RtlsdrPipeline::RtlsdrPipeline() = default;

RtlsdrPipeline::~RtlsdrPipeline()
{
	Term();
}

int RtlsdrPipeline::Init()
{
	if (ready_)
		return -EALREADY;
	struct isdbt_oneseg_config cfg = {};
	cfg.sample_rate = ISDBT_ONESEG_OFDM_RATE_HZ;
	cfg.frame_off = ISDBT_ONESEG_FRAME_OFF_AUTO;
	int ret = oneseg_resample_create(&resample_);
	if (ret)
		return ret;
	ret = isdbt_oneseg_create(&demod_, &cfg);
	if (ret) {
		oneseg_resample_destroy(resample_);
		resample_ = nullptr;
		return ret;
	}
	try {
		float_in_.resize(kIqChunkPairs * 2);
		float_out_.resize(ONESEG_RESAMPLE_MAX_OUT_PER_CALL * 2);
		u8_out_.resize(ONESEG_RESAMPLE_MAX_OUT_PER_CALL * 2);
		/* 1 回の追記は最大で 81270 ペア弱 (24000 ペアの入力から) に
		 * 持ち越し 9216 ペア未満を足した量で、ONESEG_RESAMPLE_MAX_OUT_PER_CALL
		 * (131072 ペア) に収まる。 */
		stage_.resize(ONESEG_RESAMPLE_MAX_OUT_PER_CALL * 2);
	} catch (const std::bad_alloc &) {
		isdbt_oneseg_destroy(demod_);
		demod_ = nullptr;
		oneseg_resample_destroy(resample_);
		resample_ = nullptr;
		return -ENOMEM;
	}
	fed_pairs_ = 0;
	ts_packets_ = 0;
	stage_len_ = 0;
	stage_pos_ = 0;
	ready_ = true;
	return 0;
}

void RtlsdrPipeline::Term()
{
	if (demod_) {
		isdbt_oneseg_destroy(demod_);
		demod_ = nullptr;
	}
	if (resample_) {
		oneseg_resample_destroy(resample_);
		resample_ = nullptr;
	}
	float_in_.clear();
	float_in_.shrink_to_fit();
	float_out_.clear();
	float_out_.shrink_to_fit();
	u8_out_.clear();
	u8_out_.shrink_to_fit();
	stage_.clear();
	stage_.shrink_to_fit();
	stage_len_ = 0;
	stage_pos_ = 0;
	fed_pairs_ = 0;
	ts_packets_ = 0;
	ready_ = false;
}

void RtlsdrPipeline::U8ToFloat(const std::uint8_t *in, float *out, std::size_t pairs) noexcept
{
	for (std::size_t i = 0; i < pairs * 2; ++i)
		out[i] = (static_cast<float>(in[i]) - 127.5f) / 127.5f;
}

void RtlsdrPipeline::FloatToU8(const float *in, std::uint8_t *out, std::size_t pairs) noexcept
{
	for (std::size_t i = 0; i < pairs * 2; ++i) {
		/* lrintf の結果を 0..255 へ飽和させる。単純なキャストは、
		 * クリップのピークで 127 を -128 へ折り返す。 */
		int v = static_cast<int>(lrintf((in[i] + 1.0f) * 127.5f));
		if (v < 0)
			v = 0;
		else if (v > 255)
			v = 255;
		out[i] = static_cast<std::uint8_t>(v);
	}
}

int RtlsdrPipeline::FeedIq(const std::uint8_t *iq, std::size_t bytes)
{
	if (!ready_)
		return -ENODEV;
	if (!iq || bytes % 2)
		return -EINVAL;
	std::size_t pairs_total = bytes / 2;
	std::size_t offset_pairs = 0;
	while (offset_pairs < pairs_total) {
		const std::size_t pairs = pairs_total - offset_pairs < kIqChunkPairs
			? pairs_total - offset_pairs : kIqChunkPairs;
		U8ToFloat(iq + offset_pairs * 2, float_in_.data(), pairs);
		std::uint32_t n_out = 0;
		int ret = oneseg_resample_process(resample_, float_in_.data(),
			static_cast<std::uint32_t>(pairs), float_out_.data(),
			ONESEG_RESAMPLE_MAX_OUT_PER_CALL, &n_out);
		if (ret)
			return ret;
		FloatToU8(float_out_.data(), u8_out_.data(), n_out);
		/* リサンプラの出力を段へため、1 シンボル分ずつ復調器へ渡す。
		 * 渡し済みの分を前に詰めてから追記する。追記後の段には最大で
		 * 持ち越し 9215 ペア + 1 回の出力 81270 ペア弱が入る。 */
		if (stage_pos_ > 0) {
			const std::size_t remain = stage_len_ - stage_pos_;
			if (remain > 0)
				std::memmove(stage_.data(), stage_.data() + stage_pos_ * 2,
					     remain * 2);
			stage_len_ = remain;
			stage_pos_ = 0;
		}
		std::memcpy(stage_.data() + stage_len_ * 2, u8_out_.data(), n_out * 2);
		stage_len_ += n_out;
		while (stage_len_ - stage_pos_ >= kDemodFeedPairs) {
			ret = isdbt_oneseg_feed(demod_, stage_.data() + stage_pos_ * 2,
						static_cast<std::uint32_t>(kDemodFeedPairs));
			if (ret)
				return ret;
			stage_pos_ += kDemodFeedPairs;
		}
		if (stage_pos_ == stage_len_) {
			stage_pos_ = 0;
			stage_len_ = 0;
		}
		offset_pairs += pairs;
		fed_pairs_ += pairs;
	}
	return 0;
}

int RtlsdrPipeline::DrainTs(std::uint8_t *out, std::uint32_t max_packets)
{
	if (!ready_)
		return -ENODEV;
	if (!out || !max_packets)
		return -EINVAL;
	const int ret = isdbt_oneseg_drain_ts(demod_, out, max_packets);
	if (ret > 0)
		ts_packets_ += static_cast<std::uint64_t>(ret);
	return ret;
}

bool RtlsdrPipeline::IsLocked()
{
	if (!ready_)
		return false;
	enum isdbt_oneseg_lock state = ISDBT_ONESEG_UNLOCKED;
	if (isdbt_oneseg_lock_state(demod_, &state))
		return false;
	return state == ISDBT_ONESEG_LOCKED;
}

void RtlsdrPipeline::ResetForRetune()
{
	if (!ready_)
		return;
	oneseg_resample_reset(resample_);
	isdbt_oneseg_reset_sync_keep_frame(demod_);
	/* 段に残っている前チャンネルの出力も捨てる。 */
	stage_len_ = 0;
	stage_pos_ = 0;
}

void RtlsdrPipeline::ResetStats()
{
	if (!ready_)
		return;
	isdbt_oneseg_reset_stats(demod_);
	/* パイプライン側の数えも選局ごとに取り直す。残すと、復調器の
	 * 数えだけが 0 から始まって食い違う。 */
	fed_pairs_ = 0;
	ts_packets_ = 0;
}

int RtlsdrPipeline::GetDemodStats(struct isdbt_oneseg_stats *stats)
{
	if (!ready_)
		return -ENODEV;
	if (!stats)
		return -EINVAL;
	return isdbt_oneseg_stats(demod_, stats);
}

void RtlsdrPipeline::GetResampleCounts(std::uint64_t *in_total, std::uint64_t *out_total) const noexcept
{
	if (!ready_ || !in_total || !out_total) {
		if (in_total)
			*in_total = 0;
		if (out_total)
			*out_total = 0;
		return;
	}
	oneseg_resample_counts(resample_, in_total, out_total);
}

} // namespace px4
