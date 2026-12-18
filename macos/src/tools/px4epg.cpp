// px4epg.cpp - TS ファイルから EIT の番組表を表示する。
//
// Usage:
//   px4epg <ts-file>
//
// ロックした TS (188 バイトパケットの列) を読み、SDT のサービス名、
// TOT の現在日時、EIT (p/f) のイベントを開始時刻順に表示する。
// 段階 3 の確認用であり、受信機本体とは独立した下流の道具として置く。

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <vector>

#include "eit.hpp"

namespace {

void PrintDateTime(const px4::EitDateTime &t, bool with_seconds)
{
	if (with_seconds)
		std::printf("%04d-%02d-%02d %02d:%02d:%02d", t.year, t.month,
			    t.day, t.hour, t.minute, t.second);
	else
		std::printf("%04d-%02d-%02d %02d:%02d", t.year, t.month, t.day,
			    t.hour, t.minute);
}

} // namespace

int main(int argc, char **argv)
{
	if (argc != 2) {
		std::fprintf(stderr, "usage: px4epg <ts-file>\n");
		return 2;
	}
	std::FILE *in = std::fopen(argv[1], "rb");
	if (!in) {
		std::fprintf(stderr, "px4epg: cannot open %s\n", argv[1]);
		return 1;
	}

	px4::EitReader reader;
	std::uint8_t packet[188];
	while (std::fread(packet, 1, sizeof(packet), in) == sizeof(packet))
		reader.FeedPacket(packet);
	std::fclose(in);

	const std::vector<px4::EitEvent> events = reader.SortedEvents();

	/* イベントのあるサービスの名前だけを出す。SDT には同じ TS 内の
	 * 他サービスも載るため、番組表の対象を EIT が来たサービスに絞る。 */
	std::set<std::uint16_t> service_ids;
	for (const px4::EitEvent &event : events)
		service_ids.insert(event.service_id);
	for (const std::uint16_t service_id : service_ids) {
		std::string name;
		if (reader.ServiceName(service_id, &name))
			std::printf("%s\n", name.c_str());
	}

	px4::EitDateTime tot;
	if (reader.Tot(&tot)) {
		std::printf("TOT: ");
		PrintDateTime(tot, true);
		std::printf("\n");
	}

	for (const px4::EitEvent &event : events) {
		std::printf("[");
		PrintDateTime(event.start, false);
		std::printf(" - %02d:%02d] %s\n", event.end.hour,
			    event.end.minute, event.name.c_str());
		if (!event.text.empty())
			std::printf("    %s\n", event.text.c_str());
	}
	return 0;
}
