// eit.cpp - EIT / SDT / TOT の読み取り。
//
// セクションの組み立ては PID ごとに持ち、PUSI の pointer_field が指す
// 前セクションの残りを受けてから新しいセクションを始める。
// CRC が合わないセクションは黙って捨てる。壊れたセクションを成功扱い
// すると、存在しない番組名や時刻が下流へ残るためである。
// EIT はワンセグの L-EIT (PID 0x27) と通常の EIT (PID 0x12) の双方を
// 対象にし、テーブル ID 0x4E-0x6F を読む。イベントは
// (service_id, event_id) で重複を除く。同じイベントが複数セクションへ
// 繰り返し現れるためである。

#include "eit.hpp"

#include <algorithm>

#include "arib_b24.hpp"

namespace px4 {
namespace {

constexpr std::uint16_t kPidSdt = 0x11;
constexpr std::uint16_t kPidEit = 0x12;
constexpr std::uint16_t kPidTot = 0x14;
constexpr std::uint16_t kPidLEit = 0x27;

bool IsTargetPid(std::uint16_t pid)
{
	return pid == kPidSdt || pid == kPidEit || pid == kPidTot ||
	       pid == kPidLEit;
}

int Bcd(std::uint8_t b)
{
	return (b >> 4) * 10 + (b & 0x0f);
}

/* BCD の時分秒を秒へ直す。 */
std::uint32_t BcdTimeToSeconds(const std::uint8_t *p)
{
	return (std::uint32_t)Bcd(p[0]) * 3600 + (std::uint32_t)Bcd(p[1]) * 60 +
	       (std::uint32_t)Bcd(p[2]);
}

/* 日付と秒数から比較用のキーを作る。 */
std::uint64_t SortKey(const EitDateTime &t)
{
	std::uint64_t key = (std::uint64_t)t.year;
	key = key * 16 + (std::uint64_t)t.month;
	key = key * 32 + (std::uint64_t)t.day;
	key = key * 32 + (std::uint64_t)t.hour;
	key = key * 64 + (std::uint64_t)t.minute;
	key = key * 64 + (std::uint64_t)t.second;
	return key;
}

/* MJD と 1 日の秒数から日時を作る。秒数が 1 日を超える場合は日付を進める。 */
EitDateTime MakeDateTime(std::uint16_t mjd, std::uint32_t seconds_of_day)
{
	const std::uint32_t days = seconds_of_day / 86400;
	seconds_of_day %= 86400;
	EitDateTime t = EitMjdToDate((std::uint16_t)(mjd + days));
	t.hour = (int)(seconds_of_day / 3600);
	t.minute = (int)((seconds_of_day % 3600) / 60);
	t.second = (int)(seconds_of_day % 60);
	return t;
}

/* 記述子列から short_event_descriptor (0x4D) の番組名と説明文を取る。 */
void ParseShortEvent(const std::uint8_t *d, std::size_t len, EitEvent &event)
{
	std::size_t i = 0;
	while (i + 2 <= len) {
		const std::uint8_t tag = d[i];
		const std::size_t dlen = d[i + 1];
		if (i + 2 + dlen > len)
			break;
		if (tag == 0x4d && dlen >= 5) {
			const std::uint8_t *body = d + i + 2;
			const std::size_t name_len = body[3];
			if (4 + name_len + 1 <= dlen) {
				event.name = AribB24Decode(body + 4, name_len);
				const std::size_t text_len = body[4 + name_len];
				if (4 + name_len + 1 + text_len <= dlen)
					event.text = AribB24Decode(
						body + 5 + name_len, text_len);
			}
		}
		i += 2 + dlen;
	}
}

} // namespace

EitDateTime EitMjdToDate(std::uint16_t mjd)
{
	/* EN 300 468 の換算式。Python 側の検証でも同じ式を使った。 */
	const int y = (int)((mjd - 15078.2) / 365.25);
	const int m = (int)((mjd - 14956.1 - (int)(y * 365.25)) / 30.6001);
	const int d = mjd - 14956 - (int)(y * 365.25) - (int)(m * 30.6001);
	const int k = (m == 14 || m == 15) ? 1 : 0;

	EitDateTime t;
	t.year = 1900 + y + k;
	t.month = m - 1 - 12 * k;
	t.day = d;
	return t;
}

std::uint32_t EitCrc32Mpeg(const std::uint8_t *data, std::size_t len)
{
	std::uint32_t crc = 0xffffffff;
	for (std::size_t i = 0; i < len; i++) {
		crc ^= (std::uint32_t)data[i] << 24;
		for (int bit = 0; bit < 8; bit++)
			crc = (crc & 0x80000000) ? (crc << 1) ^ 0x04c11db7
						 : crc << 1;
	}
	return crc;
}

void EitReader::FeedPacket(const std::uint8_t *packet)
{
	if (packet[0] != 0x47)
		return;
	const std::uint16_t pid =
		(std::uint16_t)(((packet[1] & 0x1f) << 8) | packet[2]);
	if (!IsTargetPid(pid))
		return;
	const bool pusi = (packet[1] & 0x40) != 0;
	const unsigned afc = (packet[3] >> 4) & 0x3;
	if (afc != 1 && afc != 3)
		return;
	std::size_t off = 4;
	if (afc == 3) {
		off += 1 + (std::size_t)packet[4];
		if (off >= 188)
			return;
	}
	FeedPayload(pid, pusi, packet + off, 188 - off);
}

void EitReader::FeedPayload(std::uint16_t pid, bool pusi,
			    const std::uint8_t *payload, std::size_t len)
{
	PidState &state = states_[pid];
	if (pusi) {
		if (len == 0)
			return;
		const std::size_t ptr = payload[0];
		if (ptr > len - 1)
			return;
		/* pointer_field の分は前セクションの続きであり、先に受ける。 */
		if (ptr > 0 && !state.buf.empty()) {
			state.buf.insert(state.buf.end(), payload + 1,
					 payload + 1 + ptr);
			DrainSections(pid, state);
		}
		state.buf.clear();
		payload += 1 + ptr;
		len -= 1 + ptr;
	}
	if (len == 0)
		return;
	state.buf.insert(state.buf.end(), payload, payload + len);
	DrainSections(pid, state);
}

void EitReader::DrainSections(std::uint16_t pid, PidState &state)
{
	while (state.buf.size() >= 3) {
		/* セクションの直後は 0xFF の詰め物が続くことがある。 */
		if (state.buf[0] == 0xff) {
			state.buf.clear();
			return;
		}
		const std::size_t total =
			3 + (((state.buf[1] & 0x0f) << 8) | state.buf[2]);
		if (state.buf.size() < total)
			return;
		if (total >= 4 && EitCrc32Mpeg(state.buf.data(), total) == 0)
			ParseSection(pid, state.buf.data(), total);
		state.buf.erase(state.buf.begin(), state.buf.begin() + total);
	}
}

void EitReader::ParseSection(std::uint16_t pid, const std::uint8_t *section,
			     std::size_t len)
{
	const std::uint8_t table_id = section[0];
	if (pid == kPidEit || pid == kPidLEit) {
		if (0x4e <= table_id && table_id <= 0x6f)
			ParseEit(section, len);
	} else if (pid == kPidSdt) {
		if (table_id == 0x42 || table_id == 0x46)
			ParseSdt(section, len);
	} else if (pid == kPidTot) {
		if (table_id == 0x73)
			ParseTot(section, len);
	}
}

void EitReader::ParseEit(const std::uint8_t *s, std::size_t len)
{
	if (len < 18)
		return;
	const std::uint16_t service_id = (std::uint16_t)((s[3] << 8) | s[4]);
	std::size_t pos = 14;
	while (pos + 12 <= len - 4) {
		EitEvent event;
		event.service_id = service_id;
		event.event_id = (std::uint16_t)((s[pos] << 8) | s[pos + 1]);
		const std::uint16_t mjd =
			(std::uint16_t)((s[pos + 2] << 8) | s[pos + 3]);
		const std::uint32_t start_sec = BcdTimeToSeconds(s + pos + 4);
		event.duration_seconds = BcdTimeToSeconds(s + pos + 7);
		event.start = MakeDateTime(mjd, start_sec);
		event.end = MakeDateTime(mjd, start_sec + event.duration_seconds);
		const std::size_t dlen =
			((s[pos + 10] & 0x0f) << 8) | s[pos + 11];
		if (pos + 12 + dlen > len - 4)
			break;
		ParseShortEvent(s + pos + 12, dlen, event);
		const auto key = std::make_pair(service_id, event.event_id);
		if (!seen_events_.count(key)) {
			seen_events_[key] = true;
			events_.push_back(event);
		}
		pos += 12 + dlen;
	}
}

void EitReader::ParseSdt(const std::uint8_t *s, std::size_t len)
{
	if (len < 15)
		return;
	std::size_t pos = 11;
	while (pos + 5 <= len - 4) {
		const std::uint16_t service_id =
			(std::uint16_t)((s[pos] << 8) | s[pos + 1]);
		const std::size_t dlen =
			((s[pos + 3] & 0x0f) << 8) | s[pos + 4];
		if (pos + 5 + dlen > len - 4)
			break;
		const std::uint8_t *d = s + pos + 5;
		std::size_t i = 0;
		while (i + 2 <= dlen) {
			const std::uint8_t tag = d[i];
			const std::size_t n = d[i + 1];
			if (i + 2 + n > dlen)
				break;
			if (tag == 0x48 && n >= 3) {
				const std::uint8_t *body = d + i + 2;
				const std::size_t prov_len = body[1];
				if (2 + prov_len + 1 <= n) {
					const std::size_t name_len =
						body[2 + prov_len];
					if (2 + prov_len + 1 + name_len <= n &&
					    !service_names_.count(service_id))
						service_names_[service_id] =
							AribB24Decode(
								body + 3 + prov_len,
								name_len);
				}
			}
			i += 2 + n;
		}
		pos += 5 + dlen;
	}
}

void EitReader::ParseTot(const std::uint8_t *s, std::size_t len)
{
	if (len < 12)
		return;
	const std::uint16_t mjd = (std::uint16_t)((s[3] << 8) | s[4]);
	tot_ = MakeDateTime(mjd, BcdTimeToSeconds(s + 5));
	has_tot_ = true;
}

std::vector<EitEvent> EitReader::SortedEvents() const
{
	std::vector<EitEvent> sorted = events_;
	std::sort(sorted.begin(), sorted.end(),
		  [](const EitEvent &a, const EitEvent &b) {
			  const std::uint64_t ka = SortKey(a.start);
			  const std::uint64_t kb = SortKey(b.start);
			  if (ka != kb)
				  return ka < kb;
			  return a.event_id < b.event_id;
		  });
	return sorted;
}

bool EitReader::ServiceName(std::uint16_t service_id, std::string *name) const
{
	const auto it = service_names_.find(service_id);
	if (it == service_names_.end())
		return false;
	*name = it->second;
	return true;
}

bool EitReader::Tot(EitDateTime *tot) const
{
	if (!has_tot_)
		return false;
	*tot = tot_;
	return true;
}

} // namespace px4
