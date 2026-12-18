// eit_test.cpp - EIT / SDT / TOT 読み取りと ARIB STD-B24 復号の単体試験。
//
// 引数なし: 自己完結の確認 (セクションの組み立て、CRC の拒否、MJD の
// 換算、BCD の読み取り、B24 の固定バイト列の復号)。
// 引数あり: eit_test <TS ファイル>
//   2026-11-29 の ch27 録画から復調した TS を入れて、検証済みの Python
//   デコーダ (oneseg-tools/arib_decode.py) と同じサービス名、TOT、
//   番組名と時刻が得られることを確認する。

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "arib_b24.hpp"
#include "eit.hpp"

namespace {

int failures = 0;

#define CHECK(cond)                                                            \
	do {                                                                   \
		if (!(cond)) {                                                 \
			std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__,      \
				     __LINE__, #cond);                         \
			failures++;                                            \
		}                                                              \
	} while (0)

#define CHECK_STR(actual, expected)                                            \
	do {                                                                   \
		const std::string a_ = (actual);                               \
		const std::string e_ = (expected);                             \
		if (a_ != e_) {                                                \
			std::fprintf(stderr,                                   \
				     "FAIL %s:%d: got [%s], expected [%s]\n",  \
				     __FILE__, __LINE__, a_.c_str(),           \
				     e_.c_str());                              \
			failures++;                                            \
		}                                                              \
	} while (0)

/* セクションの末尾へ MPEG CRC-32 を付け足す。 */
void AppendCrc(std::vector<std::uint8_t> &section)
{
	const std::uint32_t crc = px4::EitCrc32Mpeg(section.data(), section.size());
	section.push_back((std::uint8_t)(crc >> 24));
	section.push_back((std::uint8_t)(crc >> 16));
	section.push_back((std::uint8_t)(crc >> 8));
	section.push_back((std::uint8_t)crc);
}

/* 1 イベントだけを持つ EIT セクション (CRC 付き) を作る。
 * 番組名は 2026-11-29 の実イベント (さんでーすぽーつ) のバイト列。 */
std::vector<std::uint8_t> MakeEitSection()
{
	static const std::uint8_t kName[] = {
		0x1b, 0x7c, 0xb5, 0xf3, 0xc7, 0x21, 0x3c, 0xb9, 0xdd,
		0x21, 0x3c, 0xc4, 0x1b, 0x24, 0x3b, 0x0f, 0x7a, 0x56,
	};
	std::vector<std::uint8_t> s;
	s.push_back(0x4e); // table_id
	s.push_back(0);    // section_length は後で入れる
	s.push_back(0);
	s.push_back(0x05); // service_id 0x0580
	s.push_back(0x80);
	s.push_back(0x01); // version / current_next
	s.push_back(0x00); // section_number
	s.push_back(0x00); // last_section_number
	s.push_back(0x7f); // transport_stream_id
	s.push_back(0xe0);
	s.push_back(0x00); // original_network_id
	s.push_back(0x01);
	s.push_back(0x00); // segment_last_section_number
	s.push_back(0x4e); // last_table_id
	/* イベント: 2026-11-29 21:50 から 50 分。 */
	s.push_back(0x12); // event_id 0x1234
	s.push_back(0x34);
	s.push_back(0xef); // MJD 61373
	s.push_back(0xbd);
	s.push_back(0x21); // 21:50:00 (BCD)
	s.push_back(0x50);
	s.push_back(0x00);
	s.push_back(0x00); // duration 00:50:00 (BCD)
	s.push_back(0x50);
	s.push_back(0x00);
	const std::size_t desc_len = 3 + 1 + sizeof(kName) + 1 + 0;
	s.push_back(0x80); // running_status / descriptors_loop_length
	/* ループ長は記述子のタグと長さの 2 バイトも含む。 */
	s.push_back((std::uint8_t)(desc_len + 2));
	s.push_back(0x4d); // short_event_descriptor
	s.push_back((std::uint8_t)desc_len);
	s.push_back('J'); // ISO_639_language_code
	s.push_back('P');
	s.push_back('N');
	s.push_back((std::uint8_t)sizeof(kName));
	s.insert(s.end(), kName, kName + sizeof(kName));
	s.push_back(0); // text_length
	const std::size_t section_length = s.size() - 3 + 4;
	s[1] = (std::uint8_t)(0xb0 | ((section_length >> 8) & 0x0f));
	s[2] = (std::uint8_t)section_length;
	AppendCrc(s);
	return s;
}

/* TOT セクション (CRC 付き)。2026-11-29 22:19:28。 */
std::vector<std::uint8_t> MakeTotSection()
{
	std::vector<std::uint8_t> s = {
		0x73, 0xb0, 0x0b, // table_id, section_length 11
		0xef, 0xbd,	  // MJD 61373
		0x22, 0x19, 0x28, // 22:19:28 (BCD)
		0xf0, 0x00,	  // descriptors_loop_length 0
	};
	AppendCrc(s);
	return s;
}

/* 188 バイトパケットを作る。payload は 184 バイト未満でもよく、
 * adaptation field で埋める。 */
void MakePacket(std::uint8_t *packet, std::uint16_t pid, bool pusi,
		const std::uint8_t *payload, std::size_t payload_len)
{
	std::memset(packet, 0xff, 188);
	packet[0] = 0x47;
	packet[1] = (std::uint8_t)((pusi ? 0x40 : 0x00) | ((pid >> 8) & 0x1f));
	packet[2] = (std::uint8_t)pid;
	if (payload_len >= 184) {
		packet[3] = 0x10;
		std::memcpy(packet + 4, payload, 184);
		return;
	}
	packet[3] = 0x30;
	packet[4] = (std::uint8_t)(183 - payload_len);
	std::memset(packet + 5, 0x00, packet[4]);
	std::memcpy(packet + 5 + packet[4], payload, payload_len);
}

void FeedBytes(px4::EitReader &reader, std::uint16_t pid,
	       const std::vector<std::uint8_t> &payload, bool first_pusi)
{
	std::uint8_t packet[188];
	std::size_t off = 0;
	bool pusi = first_pusi;
	while (off < payload.size()) {
		std::size_t n = payload.size() - off;
		if (n > 184)
			n = 184;
		MakePacket(packet, pid, pusi, payload.data() + off, n);
		reader.FeedPacket(packet);
		off += n;
		pusi = false;
	}
}

void TestMjd()
{
	const px4::EitDateTime a = px4::EitMjdToDate(61373);
	CHECK(a.year == 2026 && a.month == 11 && a.day == 29);
	const px4::EitDateTime b = px4::EitMjdToDate(51544);
	CHECK(b.year == 2000 && b.month == 1 && b.day == 1);
}

void TestB24()
{
	/* SDT のサービス名 (0x0580) の実バイト列。 */
	static const std::uint8_t kSdtName[] = {
		0x1b, 0x7e, 0xce, 0xc8, 0xcb, 0x37, 0x48, 0x42,
		0x53, 0xc7, 0x21, 0x26, 0x45, 0x6c, 0x35, 0x7e,
	};
	CHECK_STR(px4::AribB24Decode(kSdtName, sizeof(kSdtName)),
		  "NHK携帯G・東京");
	/* GR のかな列。末尾の符号は対応付けがなく U+FFFD になる。 */
	static const std::uint8_t kKana[] = {
		0x1b, 0x7c, 0xb5, 0xf3, 0xc7, 0x21, 0x3c, 0xb9, 0xdd,
		0x21, 0x3c, 0xc4, 0x1b, 0x24, 0x3b, 0x0f, 0x7a, 0x56,
	};
	CHECK_STR(px4::AribB24Decode(kKana, sizeof(kKana)),
		  "さんでーすぽーつ\xef\xbf\xbd");
}

void TestSectionReassembly()
{
	const std::vector<std::uint8_t> section = MakeEitSection();
	CHECK(px4::EitCrc32Mpeg(section.data(), section.size()) == 0);

	/* pointer_field (5 バイトの前セクション残り) を付け、セクションを
	 * 2 パケットへ分けて渡す。 */
	std::vector<std::uint8_t> first;
	first.push_back(5);
	for (int i = 0; i < 5; i++)
		first.push_back(0xff);
	first.insert(first.end(), section.begin(), section.begin() + 20);
	std::vector<std::uint8_t> second(section.begin() + 20, section.end());

	px4::EitReader reader;
	FeedBytes(reader, 0x27, first, true);
	CHECK(reader.Events().empty());
	FeedBytes(reader, 0x27, second, false);
	CHECK(reader.Events().size() == 1);
	if (reader.Events().size() == 1) {
		const px4::EitEvent &e = reader.Events()[0];
		CHECK(e.service_id == 0x0580);
		CHECK(e.event_id == 0x1234);
		CHECK(e.start.year == 2026 && e.start.month == 11 &&
		      e.start.day == 29);
		CHECK(e.start.hour == 21 && e.start.minute == 50 &&
		      e.start.second == 0);
		CHECK(e.duration_seconds == 3000);
		CHECK(e.end.hour == 22 && e.end.minute == 40);
		CHECK_STR(e.name, "さんでーすぽーつ\xef\xbf\xbd");
		CHECK(e.text.empty());
	}
	/* 同じセクションをもう一度渡しても、重複は増えない。 */
	FeedBytes(reader, 0x27, first, true);
	FeedBytes(reader, 0x27, second, false);
	CHECK(reader.Events().size() == 1);

	/* CRC を壊したセクションは捨てる。 */
	std::vector<std::uint8_t> broken = section;
	broken[20] ^= 0x01;
	std::vector<std::uint8_t> broken_first;
	broken_first.push_back(0);
	broken_first.insert(broken_first.end(), broken.begin(),
			     broken.begin() + 20);
	std::vector<std::uint8_t> broken_second(broken.begin() + 20,
						broken.end());
	px4::EitReader reader2;
	FeedBytes(reader2, 0x27, broken_first, true);
	FeedBytes(reader2, 0x27, broken_second, false);
	CHECK(reader2.Events().empty());
}

void TestTot()
{
	const std::vector<std::uint8_t> section = MakeTotSection();
	CHECK(px4::EitCrc32Mpeg(section.data(), section.size()) == 0);
	std::vector<std::uint8_t> payload;
	payload.push_back(0);
	payload.insert(payload.end(), section.begin(), section.end());
	px4::EitReader reader;
	FeedBytes(reader, 0x14, payload, true);
	px4::EitDateTime tot;
	CHECK(reader.Tot(&tot));
	CHECK(tot.year == 2026 && tot.month == 11 && tot.day == 29);
	CHECK(tot.hour == 22 && tot.minute == 19 && tot.second == 28);
}

const px4::EitEvent *FindEvent(const std::vector<px4::EitEvent> &events,
			       int hour, int minute,
			       std::uint32_t duration_seconds)
{
	for (const px4::EitEvent &e : events) {
		if (e.start.hour == hour && e.start.minute == minute &&
		    e.duration_seconds == duration_seconds)
			return &e;
	}
	return nullptr;
}

void TestGoldenFile(const char *path)
{
	std::FILE *in = std::fopen(path, "rb");
	if (!in) {
		std::fprintf(stderr, "cannot open %s\n", path);
		failures++;
		return;
	}
	px4::EitReader reader;
	std::uint8_t packet[188];
	while (std::fread(packet, 1, sizeof(packet), in) == sizeof(packet))
		reader.FeedPacket(packet);
	std::fclose(in);

	std::string service_name;
	CHECK(reader.ServiceName(0x0580, &service_name));
	CHECK_STR(service_name, "NHK携帯G・東京");

	px4::EitDateTime tot;
	CHECK(reader.Tot(&tot));
	CHECK(tot.year == 2026 && tot.month == 11 && tot.day == 29);
	CHECK(tot.hour == 22 && tot.minute == 19 && tot.second == 28);

	const std::vector<px4::EitEvent> events = reader.SortedEvents();
	CHECK(events.size() == 10);
	std::printf("golden: %zu events\n", events.size());
	for (std::size_t i = 1; i < events.size(); i++) {
		CHECK(events[i - 1].start.hour * 60 + events[i - 1].start.minute <=
		      events[i].start.hour * 60 + events[i].start.minute);
	}

	const px4::EitEvent *e;
	e = FindEvent(events, 21, 50, 3000);
	CHECK(e != nullptr);
	if (e) {
		CHECK_STR(e->name, "さんでーすぽーつ\xef\xbf\xbd");
		CHECK(e->end.hour == 22 && e->end.minute == 40);
		CHECK(!e->text.empty());
	}
	e = FindEvent(events, 22, 50, 600);
	CHECK(e != nullptr);
	if (e)
		CHECK_STR(e->name, "１０分で巡るふるさとの鉄道東北前編");
	e = FindEvent(events, 23, 0, 2940);
	CHECK(e != nullptr);
	if (e)
		CHECK_STR(e->name,
			  "刑事ふぉいる（８）○れーだー基地●（後編）"
			  "\xef\xbf\xbd\xef\xbf\xbd");
	e = FindEvent(events, 23, 51, 60);
	CHECK(e != nullptr);
	if (e)
		CHECK_STR(e->name,
			  "世界で日本の歌が愛されている理由を求めて旅する"
			  "○世界うた旅●いんどねしあ");
}

} // namespace

int main(int argc, char **argv)
{
	TestMjd();
	TestB24();
	TestSectionReassembly();
	TestTot();
	if (argc >= 2)
		TestGoldenFile(argv[1]);
	else
		std::printf("self-contained checks done (no TS file given)\n");

	if (failures) {
		std::fprintf(stderr, "eit_test: %d failure(s)\n", failures);
		return 1;
	}
	std::printf("eit_test: all checks passed\n");
	return 0;
}
