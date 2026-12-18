// arib_b24.cpp - ARIB STD-B24 の文字列の復号。
//
// oneseg-tools/arib_decode.py (検証済み) の規則をそのまま移したもの。
// - GL 側 (0x21-0x7E) は常に JIS X 0208 の 2 バイト符号として読む。
//   後続バイトが範囲外なら、その 1 バイトを ASCII として出す。
// - GR 側 (0xA1-0xFE) は 1 バイト単位で読む。ESC 0x7E の後は ASCII
//   (バイト - 0x80)、それ以外は JIS X 0208 のかな (区 0x24、
//   対応がなければ区 0x21 へ落とす) になる。ひらがなとカタカナは
//   下位バイトが同じで区別できないため、基準はひらがな側に置く
//   (カタカナの外来語はひらがな形で出る)。
// - ESC 0x7C / 0x7D はかな側へ戻す指定、ESC $ や ESC ( で始まる
//   指定列は読み飛ばす。0x0E / 0x0F も読み飛ばす。

#include "arib_b24.hpp"

#include "jis0208_table.hpp"

namespace px4 {
namespace {

void AppendUtf8(std::string &out, std::uint32_t cp)
{
	if (cp < 0x80) {
		out += (char)cp;
	} else if (cp < 0x800) {
		out += (char)(0xc0 | (cp >> 6));
		out += (char)(0x80 | (cp & 0x3f));
	} else {
		out += (char)(0xe0 | (cp >> 12));
		out += (char)(0x80 | ((cp >> 6) & 0x3f));
		out += (char)(0x80 | (cp & 0x3f));
	}
}

std::uint16_t Jis0208(std::uint8_t a, std::uint8_t b)
{
	return detail::kJis0208ToUnicode[(a - 0x21) * 94 + (b - 0x21)];
}

} // namespace

std::string AribB24Decode(const std::uint8_t *data, std::size_t len)
{
	enum class GrMode { kKana, kAscii };
	GrMode mode = GrMode::kKana;
	std::string out;
	std::size_t i = 0;

	while (i < len) {
		const std::uint8_t c = data[i];
		if (c == 0x1b) {
			if (i + 1 < len && data[i + 1] == 0x7e) {
				mode = GrMode::kAscii;
				i += 2;
				continue;
			}
			if (i + 1 < len && (data[i + 1] == 0x7c || data[i + 1] == 0x7d)) {
				mode = GrMode::kKana;
				i += 2;
				continue;
			}
			if (i + 2 < len && data[i + 1] == 0x24) {
				i += (data[i + 2] == 0x28) ? 4 : 3;
				continue;
			}
			if (i + 2 < len && data[i + 1] == 0x28) {
				i += 3;
				continue;
			}
			i += 2;
			continue;
		}
		if (c == 0x0e || c == 0x0f) {
			i += 1;
			continue;
		}
		if (0xa1 <= c && c <= 0xfe) {
			if (mode == GrMode::kAscii) {
				AppendUtf8(out, (std::uint32_t)(c - 0x80));
			} else {
				const std::uint8_t low = (std::uint8_t)(c - 0x80);
				std::uint16_t ch = Jis0208(0x24, low);
				if (ch == 0xfffd)
					ch = Jis0208(0x21, low);
				AppendUtf8(out, ch);
			}
			i += 1;
			continue;
		}
		if (0x21 <= c && c <= 0x7e) {
			if (i + 1 < len && 0x21 <= data[i + 1] && data[i + 1] <= 0x7e) {
				AppendUtf8(out, Jis0208(c, data[i + 1]));
				i += 2;
				continue;
			}
			AppendUtf8(out, c);
			i += 1;
			continue;
		}
		i += 1;
	}
	return out;
}

} // namespace px4
