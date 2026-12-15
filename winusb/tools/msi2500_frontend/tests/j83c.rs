//! j83c のループバック試験。送信側は isdbt-dsp の rs::encode、ByteInterleaver、
//! EnergyPrbs で組み立て、受信側 (J83cDecoder) の逆変換で元の TS に戻ることを確かめる。
//! ループバックは送信側と受信側で同じ誤読を共有しうるため、実放送の裏取りにはならない。

use isdbt_dsp::rs;
use isdbt_dsp::ts::{ByteInterleaver, EnergyPrbs, SYNC, TSP};
use msi2500_frontend::j83c::J83cDecoder;

const PACKET: usize = 188;
/// インターリーバとデインターリーバの遅延 (合計 2244 バイト = 11 フレーム) で
/// 末尾のパケットが受信側から出てくるよう、後ろへ足すダミーの null パケット数。
const DUMMY: usize = 16;

fn null_packet() -> Vec<u8> {
    let mut p = vec![0xffu8; PACKET];
    p[0] = SYNC;
    p[1] = 0x1f;
    p[2] = 0xff;
    p[3] = 0x10;
    p
}

/// 中身が互いに異なる TS パケットを n 個作る。
fn make_packets(n: usize) -> Vec<Vec<u8>> {
    (0..n)
        .map(|i| {
            let mut p = vec![0u8; PACKET];
            p[0] = SYNC;
            let pid = 0x100 + i as u16;
            p[1] = 0x40 | ((pid >> 8) as u8 & 0x1f);
            p[2] = (pid & 0xff) as u8;
            p[3] = 0x10 | (i as u8 & 0x0f);
            for (j, b) in p[4..].iter_mut().enumerate() {
                *b = (i * 31 + j * 7 + 3) as u8;
            }
            p
        })
        .collect()
}

/// 送信側: RS 符号化 → バイトインターリーブ → エネルギー拡散 (同期バイトは対象外、
/// 8 パケットごとに PRBS を初期値へ戻し、周期先頭の同期バイトを反転する)。
/// 末尾にはダミーの null パケットを DUMMY 個足してから符号化する。
/// corrupt に (フレーム番号, バイト位置, XOR 値) を渡すと、インターリーブ前の
/// フレームへ誤りを注入できる (デインターリーブ後に同じフレームへ戻る)。
fn build_stream(packets: &[Vec<u8>], corrupt: &[(usize, usize, u8)]) -> Vec<u8> {
    let mut all = packets.to_vec();
    all.extend((0..DUMMY).map(|_| null_packet()));
    let mut frames: Vec<Vec<u8>> = all.iter().map(|p| rs::encode(p)).collect();
    for &(f, at, xor) in corrupt {
        frames[f][at] ^= xor;
    }
    let mut interleaver = ByteInterleaver::new();
    let mut stream = Vec::with_capacity(frames.len() * TSP);
    for f in &frames {
        for &b in f {
            stream.push(interleaver.push(b));
        }
    }
    let mut prbs = EnergyPrbs::with_init(0xa9);
    for (blk, chunk) in stream.chunks_mut(TSP).enumerate() {
        if blk % 8 == 0 {
            prbs.reset_to(0xa9);
            chunk[0] ^= 0xff; // 同期バイトの反転 (0x47 -> 0xB8)
        }
        for b in &mut chunk[1..] {
            *b ^= prbs.clock(8) as u8;
        }
        prbs.clock(8);
    }
    stream
}

fn decode_in_chunks(stream: &[u8], chunk_len: usize) -> (Vec<u8>, J83cDecoder) {
    let mut dec = J83cDecoder::new();
    let mut out = Vec::new();
    for c in stream.chunks(chunk_len) {
        dec.push(c, &mut out);
    }
    (out, dec)
}

#[test]
fn loopback_without_errors() {
    let packets = make_packets(40);
    let stream = build_stream(&packets, &[]);
    let (out, dec) = decode_in_chunks(&stream, 100);
    let want: Vec<u8> = packets.concat();
    assert!(dec.stats.acquired);
    assert_eq!(dec.stats.uncorrectable, 0);
    assert_eq!(dec.stats.corrected, 0);
    assert!(
        out.len() >= want.len(),
        "出力が不足: {} < {}",
        out.len(),
        want.len()
    );
    assert_eq!(&out[..want.len()], &want[..]);
    assert_eq!(dec.stats.packets as usize, out.len() / PACKET);
}

#[test]
fn corrects_eight_byte_errors() {
    let packets = make_packets(40);
    // フレーム 5 の連続 8 バイトを壊す (RS(204,188) の訂正範囲の上限)
    let corrupt: Vec<(usize, usize, u8)> = (10..18).map(|at| (5, at, 0xa5)).collect();
    let stream = build_stream(&packets, &corrupt);
    let (out, dec) = decode_in_chunks(&stream, 61);
    let want: Vec<u8> = packets.concat();
    assert_eq!(dec.stats.uncorrectable, 0);
    assert!(dec.stats.corrected >= 1, "訂正が数えられていない: {:?}", dec.stats);
    assert!(dec.stats.corrected_bytes >= 1);
    assert_eq!(&out[..want.len()], &want[..]);
}

#[test]
fn sync_acquired_from_mid_stream_with_inverted_sync() {
    let packets = make_packets(48);
    let stream = build_stream(&packets, &[]);
    // 先頭の 37 バイトを落として途中から始め、細かく刻んで投入する。
    // 同期バイト反転 (8 パケットごと) を含む列で捕捉できることを確かめる。
    // 捕捉直後はデランダム化の周期が合わず先頭側のパケットが落ちるため、
    // 出力は元の列の部分列 (順序どおり) で、最終パケットを含むことを見る
    let (out, dec) = decode_in_chunks(&stream[37..], 53);
    assert!(dec.stats.acquired);
    assert_eq!(out.len() % PACKET, 0);
    let npk = out.len() / PACKET;
    assert!(npk >= 24, "出力パケットが少なすぎる: {npk}");
    let mut idx = 0usize;
    for i in 0..npk {
        let pkt = &out[i * PACKET..(i + 1) * PACKET];
        if pkt == null_packet().as_slice() {
            continue; // 末尾のダミーは対象外
        }
        while idx < packets.len() && packets[idx] != pkt {
            idx += 1;
        }
        assert!(idx < packets.len(), "出力パケット {i} が元の列に無い");
        idx += 1;
    }
    // 最終パケットが出力に含まれる
    assert!(
        out.chunks(PACKET).any(|p| p == packets[packets.len() - 1].as_slice()),
        "最終パケットが出力に無い"
    );
}

#[test]
fn uncorrectable_frame_is_dropped_and_counted() {
    let packets = make_packets(40);
    // フレーム 7 の連続 20 バイトを壊す (訂正範囲 8 バイトを超える)
    let corrupt: Vec<(usize, usize, u8)> = (20..40).map(|at| (7, at, 0xff)).collect();
    let stream = build_stream(&packets, &corrupt);
    let (out, dec) = decode_in_chunks(&stream, 128);
    assert!(
        dec.stats.uncorrectable >= 1,
        "訂正不能が数えられていない: {:?}",
        dec.stats
    );
    // 壊れたパケットは出力されず、前後のパケットが順に並ぶ
    let mut want_packets = packets.clone();
    want_packets.remove(7);
    let want: Vec<u8> = want_packets.concat();
    assert!(
        out.len() >= want.len(),
        "出力が不足: {} < {}",
        out.len(),
        want.len()
    );
    assert_eq!(&out[..want.len()], &want[..]);
}
