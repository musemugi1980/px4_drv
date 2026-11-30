// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTL-SDR ドングル (RTL2832U + FC0012/FC0013) のホスト側受信機
 * (rtlsdr_device.h)
 *
 * Windows の DriverHost_PX4 (WinUSB) と macOS の DriverHost_PX4
 * (libusb) で同じソースを使う。OS ごとの USB の差は、既存の
 * itedtv_bus_winusb.c / itedtv_bus_libusb.c の層に任せ、このクラスに
 * OS の条件分岐を置かない。ブリッジ (rtlsdr_usb) への USB の I/O は、
 * itedtv_bus の操作 (ベンダー制御転送と同期バルク読み出し) だけを
 * 経由する。
 *
 * 受信の経路:
 *   USB スレッド: rtlsdr_usb_read_iq() の同期読み出しを繰り返し、
 *   8 ビット I/Q をホスト所有のリングバッファ (iq_ring_) へ入れる。
 *   ブリッジは 1 回の読み出しだけを持ち、リングバッファは持たない。
 *   DSP スレッド: リングから IQ を取り、RtlsdrPipeline (アップ
 *   サンプラ 640/189 -> ソフトウェア復調器) へ渡し、出た 188 バイト
 *   の TS を配信バッファーへ書く。USB の読み出しと信号処理を分ける
 *   ことで、復調の重い区間が次の USB 読み出しを遅らせない。
 *
 * ドングルの区別: 2 台のドングルは USB シリアルが同じ
 * (77771111153705700) ため、シリアルによる区別はできない。列挙で
 * 渡されるパス (Windows はデバイスインターフェースのパス、macOS は
 * バス:アドレス) が 1 台ごとの識別になり、ブリッジの open() で I2C
 * の CHIP_ID から読んだチューナー種別 (FC0012/FC0013) をログへ残す。
 * .ini の Tuner に種別を指定すると、そのチューナーのドングルだけを
 * 使う。DeviceManager へ渡される index は全機器を通した通し番号で、
 * 同じ USB ID の何台目かを示さないため、区別には使わない。
 */
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>

#include "device_base.hpp"
#include "ringbuffer.hpp"
#include "rtlsdr_pipeline.hpp"
#include "itedtv_bus.h"
#include "rtlsdr_usb.h"

namespace px4 {

class RtlsdrDevice final : public DeviceBase {
public:
	RtlsdrDevice(const std::wstring &path, const DeviceDefinition &definition,
		std::uintptr_t index, ReceiverManager &receiver_manager);
	~RtlsdrDevice() override;

	int Init() override;
	void Term() override;
	void SetAvailability(bool available) override;
	ReceiverBase *GetReceiver(int id) const override;

private:
	class Receiver;

	/* ブリッジ (rtlsdr_usb) への USB の I/O。itedtv_bus の操作だけを呼ぶ。 */
	static int CtrlTransfer(void *context, rtlsdr_u8 bm_request_type, rtlsdr_u8 b_request,
				rtlsdr_u16 w_value, rtlsdr_u16 w_index, rtlsdr_u8 *data,
				rtlsdr_u16 length, rtlsdr_u32 timeout_ms);
	static int BulkTransfer(void *context, rtlsdr_u8 endpoint, rtlsdr_u8 *data, std::size_t size,
				std::size_t *actual, rtlsdr_u32 timeout_ms);
	static rtlsdr_u64 NowMs(void *context);
	unsigned int ControlTimeout() const;
	int StartStreaming();
	int StopStreaming();
	void UsbThreadMain();
	void DspThreadMain();
	void LogStreamStats(std::uint64_t now_ms, bool force) noexcept;

	/* 復調器とリサンプラへのアクセスを守る。DSP スレッドは塊ごとに
	 * このロックを取り、制御側は取り直しのときだけ取る。スレッドの
	 * 終了待ち (join) の間はこのロックを持たないため、待ちと取り合い
	 * にならない。 */
	std::mutex pipeline_mutex_;
	std::recursive_mutex mutex_;
	std::unique_ptr<Receiver> receiver_;
	std::shared_ptr<ReceiverBase::StreamBuffer> buffer_;
	struct itedtv_bus stream_bus_ = {};
	struct rtlsdr_usb usb_{};
	std::unique_ptr<RtlsdrPipeline> pipeline_;
	px4::RingBuffer iq_ring_;
	std::thread usb_thread_;
	std::thread dsp_thread_;
	std::chrono::steady_clock::time_point deadline_ = (std::chrono::steady_clock::time_point::max)();
	/* 手動利得 (0.1 dB 単位)。ブリッジがチューナーの表へ写すため、
	 * 既定は FC0013 の表の最大値 (197 = 19.7 dB)。記録した IQ の
	 * -g 400 も同じ値へ写る。AGC は持たない。 */
	int gain_tenth_db_ = 197;
	unsigned int iq_ring_chunks_ = 32;
	unsigned int receiver_packets_ = 16384;
	enum rtlsdr_tuner tuner_pin_ = RTLSDR_TUNER_UNKNOWN;
	std::uint64_t stats_report_ms_ = 0;
	std::uint64_t iq_dropped_chunks_ = 0;
	std::uint64_t iq_dropped_bytes_ = 0;
	std::uint64_t ts_written_packets_ = 0;
	std::uint64_t ts_dropped_packets_ = 0;
	bool receiver_open_ = false;
	bool bus_initialized_ = false;
	std::atomic_bool streaming_{false};
	/* クライアントの SET_CAPTURE(true) で配信バッファーを開始済みか。 */
	std::atomic_bool capture_started_{false};
	std::atomic_bool stop_threads_{false};
	std::atomic_bool stream_failed_{false};
	std::atomic_bool available_{true};
	std::atomic_bool initialized_{false};
};

} // namespace px4
