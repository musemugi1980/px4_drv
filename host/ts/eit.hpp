// eit.hpp - TS から EIT / SDT / TOT を読む (ホスト専用)。
//
// 復調した TS の下流処理であり、受信機本体には含めない
// (docs/20261129_rtlsdr_oneseg_design.md の段階 3 の確認項目)。
// 188 バイトの TS パケットを 1 つずつ渡すと、対象 PID のセクションを
// 組み立て、MPEG CRC-32 で検証できたものだけを解析する。
// 時刻は放送が送る JST のまま保持する (UTC への変換はしない)。

#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace px4 {

/* JST の年月日時分秒。 */
struct EitDateTime {
	int year = 0;
	int month = 0;
	int day = 0;
	int hour = 0;
	int minute = 0;
	int second = 0;
};

/* EIT のイベント 1 件。end は start + duration で、深夜をまたぐ場合は
 * 翌日の日付になる。 */
struct EitEvent {
	std::uint16_t service_id = 0;
	std::uint16_t event_id = 0;
	EitDateTime start;
	EitDateTime end;
	std::uint32_t duration_seconds = 0;
	std::string name; // short_event_descriptor の番組名 (UTF-8)
	std::string text; // short_event_descriptor の説明文 (UTF-8)
};

/* Modified Julian Date を年月日へ変換する。 */
EitDateTime EitMjdToDate(std::uint16_t mjd);

/* MPEG CRC-32 (多項式 0x04C11DB7、初期値 0xFFFFFFFF、反射なし) の
 * レジスタ値を返す。検証済みセクション全体へ適用すると 0 になる。 */
std::uint32_t EitCrc32Mpeg(const std::uint8_t *data, std::size_t len);

class EitReader {
public:
	/* 188 バイトの TS パケットを 1 つ取り込む。同期バイトが違う、
	 * 対象外 PID のパケットは無視する。 */
	void FeedPacket(const std::uint8_t *packet);

	/* 重複を除いたイベント (取り込み順)。 */
	const std::vector<EitEvent> &Events() const { return events_; }

	/* 開始時刻順に並べたイベント。 */
	std::vector<EitEvent> SortedEvents() const;

	/* SDT の service_descriptor から得たサービス名。無ければ false。 */
	bool ServiceName(std::uint16_t service_id, std::string *name) const;

	/* TOT の現在日時。受け取っていなければ false。 */
	bool Tot(EitDateTime *tot) const;

private:
	struct PidState {
		std::vector<std::uint8_t> buf; // 組み立て中のセクション
	};

	void FeedPayload(std::uint16_t pid, bool pusi, const std::uint8_t *payload,
			 std::size_t len);
	void DrainSections(std::uint16_t pid, PidState &state);
	void ParseSection(std::uint16_t pid, const std::uint8_t *section,
			  std::size_t len);
	void ParseEit(const std::uint8_t *section, std::size_t len);
	void ParseSdt(const std::uint8_t *section, std::size_t len);
	void ParseTot(const std::uint8_t *section, std::size_t len);

	std::map<std::uint16_t, PidState> states_;
	std::vector<EitEvent> events_;
	std::map<std::pair<std::uint16_t, std::uint16_t>, bool> seen_events_;
	std::map<std::uint16_t, std::string> service_names_;
	bool has_tot_ = false;
	EitDateTime tot_;
};

} // namespace px4
