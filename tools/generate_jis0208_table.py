#!/usr/bin/env python3
"""host/ts/jis0208_table.hpp を生成する。

JIS X 0208 の 2 バイト符号から Unicode への対応は、Python の iso2022_jp
コーデックを正とする。oneseg-tools/arib_decode.py の検証済みデコーダが
同じコーデックで引いているため、表をここから作ることで C++ 側の
arib_b24.cpp が検証済みの振る舞いと一致する。

使い方:
    python3 tools/generate_jis0208_table.py
出力先はこのスクリプトの位置から見た ../host/ts/jis0208_table.hpp。
"""

import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   '..', 'host', 'ts', 'jis0208_table.hpp')


def jis(a, b):
    """iso2022_jp で 1 文字に復号できる場合だけ、そのコードポイントを返す。"""
    try:
        s = (b'\x1b$B' + bytes([a, b])).decode('iso2022_jp')
    except Exception:
        return 0xFFFD
    if len(s) != 1:
        return 0xFFFD
    return ord(s)


def main():
    table = []
    for a in range(0x21, 0x7F):
        for b in range(0x21, 0x7F):
            cp = jis(a, b)
            if cp > 0xFFFF:
                raise SystemExit(f'non-BMP mapping at {a:02x} {b:02x}: {cp:x}')
            table.append(cp)

    lines = []
    lines.append('// jis0208_table.hpp - JIS X 0208 から Unicode への変換表 (生成物)。')
    lines.append('//')
    lines.append('// このファイルは tools/generate_jis0208_table.py が生成した。')
    lines.append('// 対応の正は Python の iso2022_jp コーデックであり、検証済みの')
    lines.append('// oneseg-tools/arib_decode.py が同じコーデックで引いている。')
    lines.append('// 再生成は `python3 tools/generate_jis0208_table.py` で行う。')
    lines.append('// 添字は (第 1 バイト - 0x21) * 94 + (第 2 バイト - 0x21)。')
    lines.append('// 対応付けのない符号は U+FFFD (0xFFFD) を入れてある。')
    lines.append('// arib_b24.cpp だけが include する前提の表であり、他の翻訳単位へ')
    lines.append('// 広げない (静的配列を複製しないため)。')
    lines.append('')
    lines.append('#pragma once')
    lines.append('')
    lines.append('#include <cstdint>')
    lines.append('')
    lines.append('namespace px4 {')
    lines.append('namespace detail {')
    lines.append('')
    lines.append('static const std::uint16_t kJis0208ToUnicode[94 * 94] = {')
    for i in range(0, len(table), 8):
        chunk = ', '.join(f'0x{v:04x}' for v in table[i:i + 8])
        lines.append(f'\t{chunk},')
    lines.append('};')
    lines.append('')
    lines.append('} // namespace detail')
    lines.append('} // namespace px4')
    lines.append('')

    with open(OUT, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join(lines))
    mapped = sum(1 for v in table if v != 0xFFFD)
    print(f'wrote {OUT}: {len(table)} entries, {mapped} mapped')


if __name__ == '__main__':
    main()
