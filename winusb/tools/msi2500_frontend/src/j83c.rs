//! ITU-T J.83 Annex C (ISDB-C) のバイト列側の誤り訂正。
//!
//! 入力は復調後のバイト列で、204 バイトの RS フレームが連続し、エネルギー拡散され、
//! 畳み込みインターリーブ済み、同期バイトは 8 パケットごとに反転 (0xB8) している前提です。
//! 処理の順序は、同期位相の捕捉 → デランダム化 → バイトデインターリーブ → RS(204,188) 復号です。
//! デランダム化は isdbt-dsp の `EnergyPrbs` (初期値 0xa9) を使い、同期バイトは対象外で
//! PRBS も進めず、8 パケットごとに初期値へ戻します。マスクの作り方は fecstream.rs の
//! PostStage と同じで、1 ブロックあたり同期バイト分を含めて 204 回クロックします。
//! 0xB8 の同期バイトが現れたブロックを 8 パケット周期の先頭として扱い、捕捉直後や
//! 周期の途中から始まった列でも、次の周期の先頭からデランダム化が合うようにしています。
//!
//! 64QAM の差動復号やシンボル側の処理はここへ入れていません。シンボル列からバイト列への
//! 変換 (復調、差動復号) は解釈が未確定のため、別の段に分離します。
//!
//! 試験は送信側を isdbt-dsp の `rs::encode`、`ByteInterleaver`、`EnergyPrbs` で組み立てる
//! ループバックです。送信側と受信側で同じ誤読 (段の順序や PRBS の進め方など) を共有すると
//! ループバックは通ってしまうため、この試験は実放送での裏取りにはなりません。
//! 実放送の IQ 収録に対する復号は未検証です。

use isdbt_dsp::rs;
use isdbt_dsp::ts::{best_sync_phase, ByteDeinterleaver, EnergyPrbs, BI_I, BI_M, SYNC, SYNC_INV, TSP};

/// RS フレーム長 (188 バイトの TS + 16 バイトのパリティ)。
pub const FRAME: usize = TSP;
/// TS パケット長。
pub const PACKET: usize = 188;
/// エネルギー拡散の PRBS を初期値へ戻す間隔 (パケット数)。
pub const PRBS_RESET_PACKETS: usize = 8;
/// PRBS の初期値。fecstream.rs の PostStage と同じ値です。
const PRBS_INIT: u16 = 0xa9;
/// バイトデインターリーバの遅延 (バイト)。isdbt-dsp の stream.rs と同じ式です。
const BYTE_LATENCY: usize = BI_M * BI_I * (BI_I - 1);
/// 同期の捕捉に必要な最小の蓄積量。デインターリーバの遅延分に、位相の判定へ使う
/// 16 フレーム分を足した長さで、PostStage の捕捉条件に倣った値です。
const ACQUIRE_MIN: usize = BYTE_LATENCY + TSP * 16;
/// 同期と判定できる同期バイトの一致割合の下限。PostStage と同じ 0.5 です。
const ACQUIRE_SCORE_MIN: f32 = 0.5;
/// 捕捉できないまま蓄積できる上限。これを超えたら古いバイトを捨てて捕捉し直します。
const ACQUIRE_MAX: usize = BYTE_LATENCY + TSP * 400;

#[derive(Debug, Clone, Default)]
pub struct J83cStats {
    /// 同期捕捉が済んでいるか
    pub acquired: bool,
    /// RS 復号へ渡したフレーム数
    pub blocks: u64,
    /// 誤りが無かったフレーム数
    pub clean: u64,
    /// RS で訂正できたフレーム数
    pub corrected: u64,
    /// RS で訂正したバイト数の合計
    pub corrected_bytes: u64,
    /// RS で訂正できなかったフレーム数 (そのパケットは出力しません)
    pub uncorrectable: u64,
    /// 出力した TS パケット数
    pub packets: u64,
}

enum Stage {
    /// 同期位相を探すためバイトを貯めている状態
    Acquire(Vec<u8>),
    Run {
        /// 現在のブロックのデランダム化マスク
        mask: [u8; TSP],
        /// ブロック内の位置 (0..204)
        pos: usize,
        /// 8 パケット周期の中のブロック番号
        block_in_group: usize,
        prbs: EnergyPrbs,
        deinterleaver: ByteDeinterleaver,
        /// デインターリーバの遅延分として読み飛ばす残りバイト数
        skip: usize,
        /// 復号待ちのフレーム
        block: Vec<u8>,
    },
}

/// Annex C の誤り訂正をバイト列のストリームとして処理する復号器。
pub struct J83cDecoder {
    pub stats: J83cStats,
    stage: Stage,
    checker: rs::Checker,
}

impl Default for J83cDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl J83cDecoder {
    pub fn new() -> Self {
        Self {
            stats: J83cStats::default(),
            stage: Stage::Acquire(Vec::new()),
            checker: rs::Checker::new(),
        }
    }

    /// 状態をすべて捨て、作り直します。同期を失った列を引き継がないための入口です。
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// 復調後のバイト列を投入し、得られた TS パケット (188 バイト単位) を out へ追加します。
    pub fn push(&mut self, bytes: &[u8], out: &mut Vec<u8>) {
        if let Stage::Acquire(buf) = &mut self.stage {
            buf.extend_from_slice(bytes);
            if buf.len() < ACQUIRE_MIN {
                return;
            }
            let buf = std::mem::take(buf);
            match Self::acquire(&buf) {
                Some(ph) => {
                    self.stats.acquired = true;
                    self.stage = Stage::Run {
                        mask: [0; TSP],
                        pos: 0,
                        block_in_group: 0,
                        prbs: EnergyPrbs::with_init(PRBS_INIT),
                        deinterleaver: ByteDeinterleaver::new(),
                        skip: BYTE_LATENCY,
                        block: Vec::with_capacity(TSP),
                    };
                    let rest = buf[ph..].to_vec();
                    self.run_bytes(&rest, out);
                }
                None => {
                    // 捕捉できなかった場合は古いバイトを捨て、新しいバイトで取り直します
                    let keep = if buf.len() > ACQUIRE_MAX {
                        buf[buf.len() - ACQUIRE_MIN..].to_vec()
                    } else {
                        buf
                    };
                    self.stage = Stage::Acquire(keep);
                }
            }
            return;
        }
        self.run_bytes(bytes, out);
    }

    /// 同期バイトが 204 バイト周期で最もよく揃う位相を返します。
    fn acquire(bytes: &[u8]) -> Option<usize> {
        let (ph, score) = best_sync_phase(bytes);
        (score >= ACQUIRE_SCORE_MIN).then_some(ph)
    }

    /// ブロック先頭で使うデランダム化マスクを作ります。同期バイトは対象外 (マスク 0) で、
    /// PRBS は同期バイト分も含めて 1 ブロックあたり 204 回進めます (PostStage と同じ進め方)。
    fn make_mask(prbs: &mut EnergyPrbs) -> [u8; TSP] {
        let mut mask = [0u8; TSP];
        for b in &mut mask[1..] {
            *b = prbs.clock(8) as u8;
        }
        prbs.clock(8);
        mask
    }

    fn run_bytes(&mut self, bytes: &[u8], out: &mut Vec<u8>) {
        // 完成したフレームは段の借用を離れてから復号するため、まず集める
        let mut frames: Vec<[u8; TSP]> = Vec::new();
        {
            let Stage::Run {
                mask,
                pos,
                block_in_group,
                prbs,
                deinterleaver,
                skip,
                block,
            } = &mut self.stage
            else {
                return;
            };
            Self::run_bytes_inner(bytes, mask, pos, block_in_group, prbs, deinterleaver, skip, block, &mut frames);
        }
        for frame in &frames {
            self.decode_frame(frame, out);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn run_bytes_inner(
        bytes: &[u8],
        mask: &mut [u8; TSP],
        pos: &mut usize,
        block_in_group: &mut usize,
        prbs: &mut EnergyPrbs,
        deinterleaver: &mut ByteDeinterleaver,
        skip: &mut usize,
        block: &mut Vec<u8>,
        frames: &mut Vec<[u8; TSP]>,
    ) {
        for &b in bytes {
            if *pos == 0 {
                // 0xB8 のブロックが 8 パケット周期の先頭です。周期の途中から捕捉した
                // 場合でも、ここで PRBS を初期値へ戻して次のブロックから合わせます
                if b == SYNC_INV {
                    *block_in_group = 0;
                }
                if *block_in_group == 0 {
                    prbs.reset_to(PRBS_INIT);
                }
                *mask = Self::make_mask(prbs);
                *block_in_group = (*block_in_group + 1) % PRBS_RESET_PACKETS;
            }
            let plain = b ^ mask[*pos];
            *pos = (*pos + 1) % TSP;
            let o = deinterleaver.push(plain);
            if *skip > 0 {
                *skip -= 1;
                continue;
            }
            block.push(o);
            if block.len() < TSP {
                continue;
            }
            let done = std::mem::take(block);
            block.reserve(TSP);
            let mut frame = [0u8; TSP];
            frame.copy_from_slice(&done);
            frames.push(frame);
        }
    }

    fn decode_frame(&mut self, frame: &[u8], out: &mut Vec<u8>) {
        debug_assert_eq!(frame.len(), TSP);
        let mut p = [0u8; TSP];
        p.copy_from_slice(frame);
        // 同期バイトの反転は送信側の決まった変換のため、RS 復号の前に戻します
        if p[0] == SYNC_INV {
            p[0] = SYNC;
        }
        self.stats.blocks += 1;
        if self.checker.is_codeword(&p) {
            self.stats.clean += 1;
        } else if let Some(cw) = rs::decode(&p) {
            self.stats.corrected += 1;
            self.stats.corrected_bytes +=
                cw.iter().zip(p.iter()).filter(|(x, y)| x != y).count() as u64;
            p.copy_from_slice(&cw[..TSP]);
        } else {
            // 訂正できないフレームは壊れたパケットとして数え、出力へは出しません
            self.stats.uncorrectable += 1;
            return;
        }
        self.stats.packets += 1;
        out.extend_from_slice(&p[..PACKET]);
    }
}
