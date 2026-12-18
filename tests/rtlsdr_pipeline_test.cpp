// rtlsdr_pipeline_test.cpp - RtlsdrPipeline の単体試験 (USB を使わない)。
//
// 引数なし: 自己完結の確認だけ (初期化/終了、奇数バイトの拒否、
// 切り替え用取り直しの安全な呼び出し)。
// 引数あり: rtlsdr_pipeline_test <2.4 MS/s の 8 ビット I/Q> [2 本目の IQ]
//   記録した ch27 の IQ を入れて、ロックと TS のパケット数、同期/TEI/CC の
//   きれいさを確認する。2 本目があるときは ResetForRetune() で切り替えて
//   再ロックを確認する。
//
// 期待パケット数は --raw24 ハーネスでの実測。パイプラインは EOF で
// リサンプラを flush しないため、末尾の数パケットはハーネスより少ない
// (生の受信では EOF がないため、flush の有無は受信結果に影響しない)。

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "rtlsdr_pipeline.hpp"

namespace {

int failures = 0;

#define CHECK(cond)                                                            \
	do {                                                                   \
		if (!(cond)) {                                                 \
			std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__,      \
				     __LINE__, #cond);                             \
			failures++;                                            \
		}                                                              \
	} while (0)

/* 記録した IQ での期待パケット数。 */
const std::uint32_t kExpectedFile1 = 1140;
const std::uint32_t kExpectedFile2 = 884;

/* TS の検査。同期バイト、TEI、PID ごとの continuity counter を見る。
 * 復調器の計数と同じく、ヌル PID (0x1fff) と adaptation-only
 * (afc == 2) は CC の検査から外す。 */
struct TsChecker {
	std::int32_t last_cc[8192];
	std::uint32_t total = 0;
	std::uint32_t sync_bad = 0;
	std::uint32_t tei = 0;
	std::uint32_t cc_errors = 0;

	TsChecker()
	{
		for (int i = 0; i < 8192; i++)
			last_cc[i] = -1;
	}

	void CheckPacket(const std::uint8_t *p)
	{
		total++;
		if (p[0] != 0x47) {
			sync_bad++;
			return;
		}
		if (p[1] & 0x80) {
			tei++;
			return;
		}
		const unsigned pid = ((p[1] & 0x1f) << 8) | p[2];
		const unsigned afc = (p[3] >> 4) & 0x3;
		const unsigned cc = p[3] & 0x0f;
		if (pid == 0x1fff || afc == 2)
			return;
		if (last_cc[pid] >= 0) {
			const unsigned expected = (unsigned)(last_cc[pid] + 1) & 0x0f;
			if (cc != expected)
				cc_errors++;
		}
		last_cc[pid] = (std::int32_t)cc;
	}

	void Check(const std::uint8_t *buf, std::uint32_t packets)
	{
		for (std::uint32_t i = 0; i < packets; i++)
			CheckPacket(buf + (std::size_t)i * 188);
	}
};

/* IQ ファイルをパイプラインへ入れ、TS を取り出して検査する。 */
int FeedFile(px4::RtlsdrPipeline &pipeline, const char *path, TsChecker &checker)
{
	static const std::size_t kChunkBytes = px4::RtlsdrPipeline::kIqChunkPairs * 2;
	std::vector<std::uint8_t> iq(kChunkBytes);
	std::vector<std::uint8_t> ts(256 * 188);
	std::FILE *in = std::fopen(path, "rb");
	std::uint32_t packets = 0;
	int ret = 0;

	if (!in) {
		std::fprintf(stderr, "cannot open %s\n", path);
		return -1;
	}
	while (true) {
		const std::size_t got = std::fread(iq.data(), 1, kChunkBytes, in);
		if (got == 0)
			break;
		ret = pipeline.FeedIq(iq.data(), got);
		if (ret != 0) {
			std::fprintf(stderr, "FeedIq: %d\n", ret);
			std::fclose(in);
			return -1;
		}
		const int n = pipeline.DrainTs(ts.data(), 256);
		if (n < 0) {
			std::fprintf(stderr, "DrainTs: %d\n", n);
			std::fclose(in);
			return -1;
		}
		checker.Check(ts.data(), (std::uint32_t)n);
		packets += (std::uint32_t)n;
		if (got < kChunkBytes)
			break;
	}
	/* 復調器に残っている TS を出し切る。 */
	while (true) {
		const int n = pipeline.DrainTs(ts.data(), 256);
		if (n <= 0)
			break;
		checker.Check(ts.data(), (std::uint32_t)n);
		packets += (std::uint32_t)n;
	}
	std::fclose(in);
	return (int)packets;
}

void TestSelfContained()
{
	px4::RtlsdrPipeline pipeline;
	struct isdbt_oneseg_stats stats = {};
	std::uint8_t odd[3] = { 0, 0, 0 };
	std::uint8_t two[2] = { 0, 0 };
	std::uint8_t out[188];
	std::uint64_t resample_in = 0, resample_out = 0;

	CHECK(pipeline.Init() == 0);
	CHECK(pipeline.IsReady());
	/* 奇数バイトは -EINVAL で拒否し、内部状態を壊さない。 */
	CHECK(pipeline.FeedIq(odd, sizeof(odd)) == -EINVAL);
	/* 空の入力は無害。 */
	CHECK(pipeline.FeedIq(two, 0) == 0);
	/* 入力が無ければ TS は出ない。 */
	CHECK(pipeline.DrainTs(out, 1) == 0);
	CHECK(!pipeline.IsLocked());
	CHECK(pipeline.GetDemodStats(&stats) == 0);
	CHECK(stats.ts_packets == 0);
	pipeline.GetResampleCounts(&resample_in, &resample_out);
	CHECK(resample_in == 0);
	CHECK(resample_out == 0);
	/* 切り替え用の取り直しは、入力が無くても安全に呼べる。 */
	pipeline.ResetForRetune();
	CHECK(!pipeline.IsLocked());
	/* 統計のリセットはパイプライン側の数えも 0 へ戻す。 */
	CHECK(pipeline.FeedIq(two, sizeof(two)) == 0);
	CHECK(pipeline.FedPairs() == 1);
	pipeline.ResetStats();
	CHECK(pipeline.FedPairs() == 0);
	CHECK(pipeline.TsPackets() == 0);
	CHECK(pipeline.GetDemodStats(&stats) == 0);
	CHECK(stats.symbols == 0);
	CHECK(stats.ts_packets == 0);
	pipeline.Term();
	CHECK(!pipeline.IsReady());
	/* 終了後の再初期化もできる。 */
	CHECK(pipeline.Init() == 0);
	pipeline.Term();
	std::printf("self-contained checks passed\n");
}

} // namespace

int main(int argc, char **argv)
{
	TestSelfContained();
	if (argc < 2) {
		if (failures) {
			std::fprintf(stderr, "rtlsdr_pipeline_test: %d failure(s)\n", failures);
			return 1;
		}
		std::printf("rtlsdr_pipeline_test: all checks passed\n");
		return 0;
	}

	px4::RtlsdrPipeline pipeline;
	struct isdbt_oneseg_stats stats = {};
	TsChecker checker1, checker2;
	int packets1 = 0, packets2 = 0;

	CHECK(pipeline.Init() == 0);
	packets1 = FeedFile(pipeline, argv[1], checker1);
	CHECK(packets1 >= 0);
	CHECK(pipeline.IsLocked());
	std::printf("file1: packets=%d locked=%d sync_bad=%u tei=%u cc_errors=%u\n",
		    packets1, (int)pipeline.IsLocked(), checker1.sync_bad,
		    checker1.tei, checker1.cc_errors);
	CHECK((std::uint32_t)packets1 == kExpectedFile1);
	CHECK(checker1.sync_bad == 0);
	CHECK(checker1.tei == 0);
	CHECK(checker1.cc_errors == 0);
	CHECK(pipeline.GetDemodStats(&stats) == 0);
	std::printf("file1: demod ts_packets=%u sync_loss=%u tei=%u cc_errors=%u cfo=%.1f\n",
		    stats.ts_packets, stats.sync_loss, stats.tei, stats.cc_errors,
		    stats.cfo_hz);
	CHECK(stats.ts_packets == (std::uint32_t)packets1);
	CHECK(stats.sync_loss == 0);
	CHECK(stats.tei == 0);
	CHECK(stats.cc_errors == 0);

	if (argc >= 3) {
		/* チャンネル切り替え: frame_off を保ったまま取り直し、2 本目で再ロックする。 */
		pipeline.ResetForRetune();
		CHECK(!pipeline.IsLocked());
		packets2 = FeedFile(pipeline, argv[2], checker2);
		CHECK(packets2 >= 0);
		CHECK(pipeline.IsLocked());
		std::printf("file2: packets=%d locked=%d sync_bad=%u tei=%u cc_errors=%u\n",
			    packets2, (int)pipeline.IsLocked(), checker2.sync_bad,
			    checker2.tei, checker2.cc_errors);
		CHECK((std::uint32_t)packets2 == kExpectedFile2);
		CHECK(checker2.sync_bad == 0);
		CHECK(checker2.tei == 0);
		CHECK(checker2.cc_errors == 0);
		CHECK(pipeline.GetDemodStats(&stats) == 0);
		std::printf("file2: demod ts_packets=%u sync_loss=%u tei=%u cc_errors=%u cfo=%.1f\n",
			    stats.ts_packets, stats.sync_loss, stats.tei, stats.cc_errors,
			    stats.cfo_hz);
		CHECK(stats.ts_packets == (std::uint32_t)packets1 + (std::uint32_t)packets2);
		CHECK(stats.sync_loss == 0);
		CHECK(stats.tei == 0);
		CHECK(stats.cc_errors == 0);
	}
	pipeline.Term();

	if (failures) {
		std::fprintf(stderr, "rtlsdr_pipeline_test: %d failure(s)\n", failures);
		return 1;
	}
	std::printf("rtlsdr_pipeline_test: all checks passed\n");
	return 0;
}
