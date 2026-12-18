// arib_b24.hpp - ARIB STD-B24 の文字列を UTF-8 へ復号する (ホスト専用)。
//
// 規則は、2026-11-29 の ch27 録画で検証した oneseg-tools/arib_decode.py
// と同じである。実測で確かめた範囲に絞った実装であり、LS0/LS1 の
// 状態機械は持たない。そのため、GL 側に現れた素の ASCII 語は JIS の
// 2 バイト符号として読まれて化ける (検証済みデコーダでも同じ化け方を
// する既知の性質で、番組名は MSB 側の形式で来るため実用上の支障は
// 確認されていない)。

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace px4 {

/* ARIB STD-B24 のバイト列 (番組名、説明文、サービス名) を UTF-8 へ復号する。
 * 対応付けのない符号は U+FFFD になる。 */
std::string AribB24Decode(const std::uint8_t *data, std::size_t len);

} // namespace px4
