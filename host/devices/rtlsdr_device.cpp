// RtlsdrDevice - RTL-SDR ドングル (RTL2832U + FC0012/FC0013) のホスト側受信機

#include "rtlsdr_device.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cwchar>
#include <string>
#include <thread>
#include <vector>

#include "msg.h"
#include "util.hpp"

namespace px4 {
namespace {
/* 1 回の IQ 読み出し (10 ms 分)。リサンプラの入力の塊と同じ大きさ。 */
constexpr std::size_t kIqChunkPairs = RtlsdrPipeline::kIqChunkPairs;
constexpr std::size_t kIqChunkBytes = kIqChunkPairs * 2;
/* 1 回のバルク読み出しの待ち時間。USB スレッドの停止は、この時間だけ遅れる。 */
constexpr std::uint32_t kIqReadTimeoutMs = 1000;
/* 1 回の TS 取り出しのパケット数。 */
constexpr std::uint32_t kTsDrainPackets = 64;
/* DSP スレッドがリングの空読みで待つ時間。 */
constexpr unsigned int kDspIdleWaitMs = 1;
}

class RtlsdrDevice::Receiver final : public ReceiverBase {
public:
	explicit Receiver(RtlsdrDevice &parent);
	~Receiver() override;
	int Open() override;
	void Close() override;
	int SetLnbVoltage(std::int32_t voltage) override;
	int SetCapture(bool capture) override;
	int CheckLock(bool &locked) override;
	int ReadStat(command::StatType type, std::int32_t &value) override;

protected:
	bool TuneOverride(std::uint32_t timeout, bool &result) override;
	int PrepareTune() override;
	int SetFrequency() override;
	int SetStreamId() override;

private:
	int StartUsbStream();
	int StopUsbStream();

	RtlsdrDevice &parent_;
	std::condition_variable_any close_cond_;
};

/* 設定の受信機数が機器の構成と異なる場合は登録前に拒否する。 */
RtlsdrDevice::RtlsdrDevice(const std::wstring &path, const DeviceDefinition &definition,
	std::uintptr_t index, ReceiverManager &receiver_manager)
	: DeviceBase(path, definition, index, receiver_manager)
{
	if (definition.receivers.size() != 1 || definition.receivers[0].index != 0)
		throw DeviceError("RTLSDR requires exactly one receiver.");
}

/* 登録済みの受信機と転送を USB ハンドルより先に解放する。 */
RtlsdrDevice::~RtlsdrDevice()
{
	Term();
}

/* 個々の USB 待機も選局操作の残り時間を超えないようにする。 */
unsigned int RtlsdrDevice::ControlTimeout() const
{
	if (deadline_ == (std::chrono::steady_clock::time_point::max)())
		return 2000;
	auto remaining = deadline_ - std::chrono::steady_clock::now();
	if (remaining <= std::chrono::steady_clock::duration::zero())
		return 0;
	auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(remaining).count();
	return static_cast<unsigned int>(std::min<std::int64_t>(2000, (std::max<std::int64_t>)(1, ms)));
}

/* ブリッジのベンダー制御転送を itedtv_bus の操作へ渡す。 */
int RtlsdrDevice::CtrlTransfer(void *context, rtlsdr_u8 bm_request_type, rtlsdr_u8 b_request,
			       rtlsdr_u16 w_value, rtlsdr_u16 w_index, rtlsdr_u8 *data,
			       rtlsdr_u16 length, rtlsdr_u32 timeout_ms)
{
	auto &device = *static_cast<RtlsdrDevice *>(context);
	if (!data && length)
		return -EINVAL;
	return itedtv_bus_ctrl_transfer(&device.stream_bus_, bm_request_type, b_request,
					w_value, w_index, data, length, timeout_ms);
}

/* ブリッジの同期バルク読み出しを itedtv_bus の操作へ渡す。IQ の
 * エンドポイント (0x81) 以外は受け付けない。 */
int RtlsdrDevice::BulkTransfer(void *context, rtlsdr_u8 endpoint, rtlsdr_u8 *data, std::size_t size,
			       std::size_t *actual, rtlsdr_u32 timeout_ms)
{
	auto &device = *static_cast<RtlsdrDevice *>(context);
	if (!actual || !timeout_ms)
		return -ETIMEDOUT;
	*actual = 0;
	if (endpoint != RTLSDR_USB_IQ_ENDPOINT)
		return -EINVAL;
	if (!data || !size || size > INT32_MAX)
		return -EINVAL;
	int len = static_cast<int>(size);
	const int ret = itedtv_bus_stream_rx(&device.stream_bus_, data, &len,
					     static_cast<int>(timeout_ms));
	if (len > 0)
		*actual = static_cast<std::size_t>(len);
	return ret;
}

/* ブリッジの期限計算に使う現在時刻 (steady_clock の ms)。 */
rtlsdr_u64 RtlsdrDevice::NowMs(void *context)
{
	(void)context;
	return static_cast<rtlsdr_u64>(std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::steady_clock::now().time_since_epoch()).count());
}

int RtlsdrDevice::Init()
{
	std::lock_guard<std::recursive_mutex> lock(mutex_);
	if (initialized_)
		return -EALREADY;
	const auto &config = device_def_.configs;
	gain_tenth_db_ = static_cast<int>(std::wcstol(config.Get(L"GainTenthDb", L"197").c_str(), nullptr, 10));
	iq_ring_chunks_ = util::wtoui(config.Get(L"IqRingChunks", L"32"));
	receiver_packets_ = util::wtoui(config.Get(L"ReceiverMaxPackets", L"16384"));
	const std::wstring tuner_name = config.Get(L"Tuner", L"");
	if (tuner_name.empty())
		tuner_pin_ = RTLSDR_TUNER_UNKNOWN;
	else if (tuner_name == L"FC0012")
		tuner_pin_ = RTLSDR_TUNER_FC0012;
	else if (tuner_name == L"FC0013")
		tuner_pin_ = RTLSDR_TUNER_FC0013;
	else
		throw DeviceError("RTLSDR: invalid Tuner configuration (expected empty, FC0012 or FC0013).");
	if (!iq_ring_chunks_ || iq_ring_chunks_ > 256 || !receiver_packets_ ||
	    receiver_packets_ > UINT32_MAX / 188)
		throw DeviceError("RTLSDR: invalid stream buffer configuration.");

	/* 転送層を先に初期化する。ブリッジの制御転送は、この層の操作を呼ぶ。 */
	stream_bus_.dev = &dev_;
	stream_bus_.type = ITEDTV_BUS_USB;
	stream_bus_.usb.dev = &usb_dev_;
	stream_bus_.usb.ctrl_timeout = 2000;
	stream_bus_.usb.streaming.endpoint = RTLSDR_USB_IQ_ENDPOINT;
	stream_bus_.usb.streaming.align_stream_buffer_to_packet_size = false;
	stream_bus_.usb.streaming.fail_on_error = true;
	stream_bus_.usb.streaming.no_raw_io = false;
	int ret = itedtv_bus_init(&stream_bus_);
	if (ret)
		return ret;
	bus_initialized_ = true;

	static const struct rtlsdr_usb_ops usb_ops = {
		CtrlTransfer,
		BulkTransfer,
		NowMs,
	};
	ret = rtlsdr_usb_init(&usb_, &usb_ops, this, 2000);
	if (ret)
		throw DeviceError("RTLSDR USB initialization failed (ret=" + std::to_string(ret) + ").");
	/* ベースバンドの初期化とチューナーの検出。ここで I2C の CHIP_ID から
	 * FC0012/FC0013 を読み、usb_.tuner へ残す。 */
	ret = rtlsdr_usb_open(&usb_);
	if (ret)
		throw DeviceError("RTLSDR USB open failed (ret=" + std::to_string(ret) + ").");
	if (tuner_pin_ != RTLSDR_TUNER_UNKNOWN && usb_.tuner != tuner_pin_) {
		throw DeviceError(std::string("RTLSDR tuner mismatch: expected ") +
			(tuner_pin_ == RTLSDR_TUNER_FC0013 ? "FC0013" : "FC0012") +
			", detected " +
			(usb_.tuner == RTLSDR_TUNER_FC0013 ? "FC0013" :
			 usb_.tuner == RTLSDR_TUNER_FC0012 ? "FC0012" : "unknown") + ".");
	}
	/* サンプルレートは 2.4 MS/s で固定し、選局では変えない。 */
	std::uint32_t actual_rate = 0;
	ret = rtlsdr_usb_set_sample_rate(&usb_, RTLSDR_USB_DEFAULT_SAMPLE_RATE_HZ, &actual_rate);
	if (ret)
		throw DeviceError("RTLSDR sample rate setup failed (ret=" + std::to_string(ret) + ").");
	if (!iq_ring_.Alloc(iq_ring_chunks_ * kIqChunkBytes))
		throw DeviceError("RTLSDR: unable to allocate IQ ring buffer.");
	pipeline_.reset(new RtlsdrPipeline());
	ret = pipeline_->Init();
	if (ret)
		throw DeviceError("RTLSDR demodulator initialization failed (ret=" + std::to_string(ret) + ").");

	receiver_.reset(new Receiver(*this));
	buffer_ = receiver_->GetStreamBuffer();
	const auto &definition = device_def_.receivers.front();
	command::ReceiverInfo info = {};
	wcscpy_s(info.device_name, device_def_.name.c_str());
	info.device_guid = device_def_.guid;
	wcscpy_s(info.receiver_name, definition.name.c_str());
	info.receiver_guid = definition.guid;
	info.systems = definition.systems;
	info.index = definition.index;
	receiver_manager_.Register(info, receiver_.get());
	initialized_ = true;
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_DEVICE,
		   "RTLSDR device ready: host_index=%s usb_serial=%ls tuner=%s sample_rate=%u gain_tenth_db=%d\n",
		   dev_.device_name, usb_serial_number_.c_str(),
		   usb_.tuner == RTLSDR_TUNER_FC0013 ? "FC0013" :
		   usb_.tuner == RTLSDR_TUNER_FC0012 ? "FC0012" : "unknown",
		   static_cast<unsigned int>(actual_rate), gain_tenth_db_);
	return 0;
}

/* 受付停止後、転送と接続を回収してから USB 状態を解放する。
 * スレッドの終了待ちは mutex_ を持たずに行う。DSP スレッドは
 * pipeline_mutex_ だけを取るため、終了待ちと取り合わない。 */
void RtlsdrDevice::Term()
{
	if (initialized_)
		receiver_manager_.Unregister(receiver_.get());
	SetAvailability(false);
	if (streaming_)
		StopStreaming();
	LogStreamStats(msg_now_ms(), true);
	receiver_.reset();
	if (bus_initialized_) {
		/* ブリッジの終了処理も制御転送を使うため、転送層より先に閉じる。 */
		(void)rtlsdr_usb_close(&usb_);
		itedtv_bus_term(&stream_bus_);
		bus_initialized_ = false;
	}
	buffer_.reset();
	pipeline_.reset();
	initialized_ = false;
}

/* デバイス一覧のロック下では通知だけ行い、転送の回収は Term で待つ。 */
void RtlsdrDevice::SetAvailability(bool available)
{
	available_ = available;
	if (!available && buffer_)
		buffer_->NotifyStreamFailure();
}

/* この機種が公開する受信機は 0 番だけ。 */
ReceiverBase *RtlsdrDevice::GetReceiver(int id) const
{
	if (id != 0)
		throw std::out_of_range("receiver id out of range");
	return receiver_.get();
}

void RtlsdrDevice::LogStreamStats(std::uint64_t now_ms, bool force) noexcept
{
	const std::uint32_t interval_ms = msg_log_get_stats_interval_ms();
	/* interval_ms == 0 は定期出力だけを止める。終了時 (force) の出力まで
	 * 止めてしまうと統計が一切出なくなるため、force のときは通す。 */
	if ((!force && !interval_ms) || !px4_log_enabled(PX4_LOG_INFO, PX4_LOG_CAT_TS) ||
	    (!force && now_ms >= stats_report_ms_ &&
			     now_ms - stats_report_ms_ < interval_ms))
		return;
	stats_report_ms_ = now_ms;
	struct isdbt_oneseg_stats demod_stats = {};
	std::uint64_t resample_in = 0;
	std::uint64_t resample_out = 0;
	{
		std::lock_guard<std::mutex> lock(pipeline_mutex_);
		if (pipeline_) {
			(void)pipeline_->GetDemodStats(&demod_stats);
			pipeline_->GetResampleCounts(&resample_in, &resample_out);
		}
	}
	msg_log_at(PX4_LOG_INFO, PX4_LOG_CAT_TS,
		   "RTLSDR stream stats: host_index=%s iq_reads=%u iq_bytes=%llu iq_errors=%u iq_timeouts=%u iq_short_reads=%u iq_dropped_chunks=%llu iq_dropped_bytes=%llu ts_written=%llu ts_dropped=%llu demod_symbols=%u demod_tmcc=%u demod_ts=%u demod_sync_loss=%u(rs=%u,miss=%u,bad=%u,q=%u,frm=%u) demod_tei=%u demod_cc=%u demod_cfo=%.1f demod_cfo_sw=%u demod_fw_holds=%u demod_fw_soft=%u\n",
		   dev_.device_name,
		   static_cast<unsigned int>(usb_.iq_reads),
		   static_cast<unsigned long long>(usb_.iq_bytes),
		   static_cast<unsigned int>(usb_.iq_errors),
		   static_cast<unsigned int>(usb_.iq_timeouts),
		   static_cast<unsigned int>(usb_.iq_short_reads),
		   static_cast<unsigned long long>(iq_dropped_chunks_),
		   static_cast<unsigned long long>(iq_dropped_bytes_),
		   static_cast<unsigned long long>(ts_written_packets_),
		   static_cast<unsigned long long>(ts_dropped_packets_),
		   static_cast<unsigned int>(demod_stats.symbols),
		   static_cast<unsigned int>(demod_stats.tmcc_frames),
		   static_cast<unsigned int>(demod_stats.ts_packets),
		   static_cast<unsigned int>(demod_stats.sync_loss),
		   static_cast<unsigned int>(demod_stats.sync_rs_fail),
		   static_cast<unsigned int>(demod_stats.sync_ts_miss),
		   static_cast<unsigned int>(demod_stats.sync_rs_bad),
		   static_cast<unsigned int>(demod_stats.sync_queue_drop),
		   static_cast<unsigned int>(demod_stats.sync_frame_drop),
		   static_cast<unsigned int>(demod_stats.tei),
		   static_cast<unsigned int>(demod_stats.cc_errors),
		   static_cast<double>(demod_stats.cfo_hz),
		   static_cast<unsigned int>(demod_stats.cfo_switches),
		   static_cast<unsigned int>(demod_stats.flywheel_holds),
		   static_cast<unsigned int>(demod_stats.flywheel_soft_reacq));
}

/* USB スレッド: 同期バルク読み出しを繰り返し、IQ をリングへ入れる。 */
void RtlsdrDevice::UsbThreadMain()
{
	std::vector<std::uint8_t> chunk(kIqChunkBytes + 1);
	std::uint8_t carry_byte = 0;
	bool has_carry = false;
	while (!stop_threads_) {
		/* 1 バイトの持ち越しがあるときは、先頭へ置いてから読む。
		 * バルク転送は 512 バイト単位のことが多いが、奇数バイトの
		 * 読み出しを仮定しない。I/Q のペア境界はここで守る。 */
		const std::size_t head = has_carry ? 1 : 0;
		if (has_carry)
			chunk[0] = carry_byte;
		std::size_t actual = 0;
		const int ret = rtlsdr_usb_read_iq(&usb_, chunk.data() + head,
						   kIqChunkBytes, &actual, kIqReadTimeoutMs);
		if (ret == -ETIMEDOUT) {
			/* 途切れはブリッジが数える。読み出しを続ける。 */
			continue;
		}
		if (ret) {
			msg_err("RTLSDR IQ read failed: host_index=%s ret=%d\n",
				dev_.device_name, ret);
			stream_failed_ = true;
			if (buffer_)
				buffer_->NotifyStreamFailure();
			break;
		}
		std::size_t total = head + actual;
		if (total == 0)
			continue;
		if (total % 2) {
			/* 最後の 1 バイトは次の塊の先頭へ回す。 */
			carry_byte = chunk[total - 1];
			has_carry = true;
			--total;
		} else {
			has_carry = false;
		}
		if (!total)
			continue;
		std::size_t written = total;
		if (!iq_ring_.Write(chunk.data(), written)) {
			/* リングが一杯のときは、入らなかった分を捨てて数える。
			 * 捨てた区間は IQ の欠落になり、復調器が同期を取り直す。 */
			iq_dropped_chunks_++;
			iq_dropped_bytes_ += total - written;
		}
	}
}

/* DSP スレッド: リングから IQ を取り、復調して TS を配信バッファーへ書く。 */
void RtlsdrDevice::DspThreadMain()
{
	std::vector<std::uint8_t> iq(kIqChunkBytes);
	std::vector<std::uint8_t> ts(kTsDrainPackets * 188);
	while (!stop_threads_) {
		std::size_t size = iq.size();
		if (!iq_ring_.Read(iq.data(), size)) {
			/* リングが止まったときは、停止要求で抜ける。 */
			break;
		}
		if (size == 0) {
			std::this_thread::sleep_for(std::chrono::milliseconds(kDspIdleWaitMs));
			continue;
		}
		int ret = 0;
		{
			std::lock_guard<std::mutex> lock(pipeline_mutex_);
			ret = pipeline_->FeedIq(iq.data(), size);
		}
		if (ret) {
			msg_err("RTLSDR demodulator feed failed: host_index=%s ret=%d\n",
				dev_.device_name, ret);
			stream_failed_ = true;
			if (buffer_)
				buffer_->NotifyStreamFailure();
			break;
		}
		int packets = 0;
		{
			std::lock_guard<std::mutex> lock(pipeline_mutex_);
			packets = pipeline_->DrainTs(ts.data(), kTsDrainPackets);
		}
		if (packets < 0) {
			msg_err("RTLSDR demodulator drain failed: host_index=%s ret=%d\n",
				dev_.device_name, packets);
			stream_failed_ = true;
			if (buffer_)
				buffer_->NotifyStreamFailure();
			break;
		}
		for (int i = 0; i < packets; ++i) {
			/* 選局中で配信が始まっていないときは、TS を捨てる。
			 * 捨てても復調器の TS キューは詰まらない。 */
			if (!capture_started_) {
				++ts_dropped_packets_;
				continue;
			}
			std::size_t length = 188;
			if (buffer_->Write(ts.data() + static_cast<std::size_t>(i) * 188, length))
				++ts_written_packets_;
			else
				++ts_dropped_packets_;
		}
		if (packets > 0 && capture_started_)
			buffer_->NotifyWrite();
	}
	/* 終了時に残りの TS を出し切る。 */
	if (pipeline_) {
		int packets = 0;
		{
			std::lock_guard<std::mutex> lock(pipeline_mutex_);
			packets = pipeline_->DrainTs(ts.data(), kTsDrainPackets);
		}
		for (int i = 0; packets > 0 && i < packets; ++i) {
			if (!capture_started_)
				break;
			std::size_t length = 188;
			if (buffer_->Write(ts.data() + static_cast<std::size_t>(i) * 188, length))
				++ts_written_packets_;
			else
				++ts_dropped_packets_;
		}
		if (packets > 0 && capture_started_)
			buffer_->NotifyWrite();
	}
	LogStreamStats(msg_now_ms(), true);
}

/* 2 本のスレッドを起こす。呼び出し側は mutex_ を持たないこと
 * (スレッドの終了待ちと取り合わないため)。 */
int RtlsdrDevice::StartStreaming()
{
	if (streaming_)
		return stream_failed_ ? -EIO : 0;
	iq_ring_.Start();
	stop_threads_ = false;
	stream_failed_ = false;
	/* 読み出しの直前に USB の FIFO を流し直す。呼ばないと復調器が
	 * サンプルを送り出さず、バルク読み出しがタイムアウトし続ける。 */
	{
		const int reset_ret = rtlsdr_usb_reset_buffer(&usb_);
		if (reset_ret) {
			iq_ring_.Stop();
			return reset_ret;
		}
	}
	try {
		usb_thread_ = std::thread(&RtlsdrDevice::UsbThreadMain, this);
		dsp_thread_ = std::thread(&RtlsdrDevice::DspThreadMain, this);
	} catch (...) {
		stop_threads_ = true;
		if (usb_thread_.joinable())
			usb_thread_.join();
		if (dsp_thread_.joinable())
			dsp_thread_.join();
		iq_ring_.Stop();
		return -ENOMEM;
	}
	streaming_ = true;
	return 0;
}

/* 2 本のスレッドを止めて回収する。呼び出し側は mutex_ を持たないこと。 */
int RtlsdrDevice::StopStreaming()
{
	if (!streaming_)
		return 0;
	stop_threads_ = true;
	if (usb_thread_.joinable())
		usb_thread_.join();
	if (dsp_thread_.joinable())
		dsp_thread_.join();
	iq_ring_.Stop();
	streaming_ = false;
	return stream_failed_ ? -EIO : 0;
}

/* 受信機はデバイスと同じ寿命を持ち、開閉を単一ロックで管理する。 */
RtlsdrDevice::Receiver::Receiver(RtlsdrDevice &parent)
	: ReceiverBase(0), parent_(parent)
{
}

/* 利用中の接続が Close するまで参照先の解放を待つ。 */
RtlsdrDevice::Receiver::~Receiver()
{
	std::unique_lock<std::recursive_mutex> lock(parent_.mutex_);
	close_cond_.wait(lock, [this] { return !parent_.receiver_open_; });
}

/* 1 基の受信機を複数接続から同時に開かない。 */
int RtlsdrDevice::Receiver::Open()
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.available_ || !parent_.initialized_)
		return -ENODEV;
	if (parent_.receiver_open_)
		return -EALREADY;
	parent_.receiver_open_ = true;
	return 0;
}

/* 配信を止めてから開放を通知し、終了処理との寿命をそろえる。 */
void RtlsdrDevice::Receiver::Close()
{
	std::unique_lock<std::recursive_mutex> lock(parent_.mutex_);
	if (!parent_.receiver_open_)
		return;
	SetCapture(false);
	parent_.receiver_open_ = false;
	lock.unlock();
	close_cond_.notify_all();
}

/* RTL-SDR に LNB 給電機能はなく、OFF のみ受け付ける。 */
int RtlsdrDevice::Receiver::SetLnbVoltage(std::int32_t voltage)
{
	return voltage == 0 ? 0 : -ENOSYS;
}

/* ISDB-T にストリーム ID の指定はない。 */
int RtlsdrDevice::Receiver::SetStreamId()
{
	return -ENOSYS;
}

/* 要求の開始からチューナーの設定、ロック確認まで同じ期限を使う。 */
bool RtlsdrDevice::Receiver::TuneOverride(std::uint32_t timeout, bool &result)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	const auto started = std::chrono::steady_clock::now();
	parent_.deadline_ = started + std::chrono::milliseconds(timeout);
	result = false;
	/* 失敗した段階・戻り値・経過時間を記録し、ロック待ちの期限切れと
	 * 制御エラーを実機ログで区別できるようにする。 */
	const char *stage = "prepare";
	int ret = PrepareTune();
	bool locked = false;
	if (!ret) {
		stage = "set_frequency";
		ret = SetFrequency();
	}
	if (!ret) {
		stage = "lock";
		while (std::chrono::steady_clock::now() < parent_.deadline_) {
			ret = CheckLock(locked);
			if (ret || locked)
				break;
			auto remaining = parent_.deadline_ - std::chrono::steady_clock::now();
			if (remaining > std::chrono::steady_clock::duration::zero())
				std::this_thread::sleep_for((std::min)(remaining, std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::milliseconds(20))));
		}
		if (!ret)
			ret = locked ? 0 : -ETIMEDOUT;
		result = ret == 0;
	}
	const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::steady_clock::now() - started).count();
	if (result)
		msg_info("RTLSDR tune: freq=%u kHz locked in %lld ms\n", params_.freq, static_cast<long long>(elapsed_ms));
	else
		msg_err("RTLSDR tune: freq=%u kHz failed at %s (ret=%d, locked=%d) after %lld ms\n",
			params_.freq, stage, ret, locked ? 1 : 0, static_cast<long long>(elapsed_ms));
	if (!result) {
		/* 期限切れ後も USB 転送と復調の状態を回収する。 */
		parent_.deadline_ = (std::chrono::steady_clock::time_point::max)();
		StopUsbStream();
	}
	parent_.deadline_ = (std::chrono::steady_clock::time_point::max)();
	return true;
}

/* ISDB-T 以外の系統と、6 MHz 以外の帯域は受け付けない。 */
int RtlsdrDevice::Receiver::PrepareTune()
{
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (params_.system != SystemType::ISDB_T)
		return -ENOSYS;
	if (params_.bandwidth && params_.bandwidth != 6)
		return -EINVAL;
	return 0;
}

/* チャンネル切り替えの順序:
 *   1. USB と DSP のスレッドを止める (古いチャンネルの IQ が残らない)。
 *   2. 配信バッファーと IQ リングを破棄する (前のチャンネルの TS と
 *      IQ の端数を引き継がない)。
 *   3. 復調器とリサンプラの状態を取り直す。取得済みの frame_off は
 *      パイプライン遅延の定数で、切り替えの前後で変わらないことが
 *      実信号での確認で分かっているため、取り直さない。
 *   4. チューナーを新しい周波数へ合わせ、利得を手動で設定する。
 *      利得は .ini の GainTenthDb で決め、AGC は使わない。
 *   5. IQ の受信と復調を再開する。ロックの確認は CheckLock が行う。
 *      復調器は TS が出てから LOCKED になるため、ロック前に届く
 *      TS はなく、配信が始まる前に捨てるものはない。 */
int RtlsdrDevice::Receiver::SetFrequency()
{
	int ret = StopUsbStream();
	if (ret)
		return ret;
	if (!stream_buf_->Purge(parent_.deadline_))
		return -EIO;
	{
		std::lock_guard<std::mutex> lock(parent_.pipeline_mutex_);
		if (!parent_.iq_ring_.Purge())
			return -EIO;
		parent_.pipeline_->ResetForRetune();
		/* 統計は選局ごとに取り直す。前のチャンネルの数えが残ると、
		 * 終了時の統計行が選局をまたいだ累積になる。受信スレッドは
		 * StopUsbStream で回収済みのため、ここで戻して競合しない。 */
		parent_.pipeline_->ResetStats();
		rtlsdr_usb_reset_stats(&parent_.usb_);
		parent_.iq_dropped_chunks_ = 0;
		parent_.iq_dropped_bytes_ = 0;
		parent_.ts_written_packets_ = 0;
		parent_.ts_dropped_packets_ = 0;
	}
	/* ブリッジの期限を、選局操作の残り時間に合わせる。 */
	rtlsdr_u64 deadline_ms = ~(rtlsdr_u64)0;
	if (parent_.deadline_ != (std::chrono::steady_clock::time_point::max)()) {
		deadline_ms = static_cast<rtlsdr_u64>(std::chrono::duration_cast<std::chrono::milliseconds>(
			parent_.deadline_.time_since_epoch()).count());
	}
	rtlsdr_usb_set_deadline(&parent_.usb_, deadline_ms);
	const std::uint32_t freq_hz = params_.freq * 1000;
	ret = rtlsdr_usb_tune(&parent_.usb_, freq_hz, parent_.gain_tenth_db_);
	/* 選局コマンドは再送しても同じ状態になるため、TUNE の残り時間内で
	 * 1 回だけ送り直す (T230C の初回選局の再送と同じ扱い)。 */
	if (ret == -ETIMEDOUT && std::chrono::steady_clock::now() < parent_.deadline_) {
		msg_info("RTLSDR tune: freq=%u kHz command timed out; retrying once\n", params_.freq);
		ret = rtlsdr_usb_tune(&parent_.usb_, freq_hz, parent_.gain_tenth_db_);
	}
	rtlsdr_usb_set_deadline(&parent_.usb_, ~(rtlsdr_u64)0);
	if (ret)
		return ret;
	return StartUsbStream();
}

/* 復調器のロック状態をそのまま返す。TS が流れ始めた時点が LOCKED。 */
int RtlsdrDevice::Receiver::CheckLock(bool &locked)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	locked = false;
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (parent_.stream_failed_)
		return -EIO;
	{
		std::lock_guard<std::mutex> pipeline_lock(parent_.pipeline_mutex_);
		locked = parent_.pipeline_->IsLocked();
	}
	return 0;
}

/* C/N は復調器が出さないため、未対応として返す。設計メモのとおり、
 * C/N の表示値はパイロットからの暫定値とする予定で、受信の合否判定に
 * は使わない。合否は TS の検査結果で判断する。 */
int RtlsdrDevice::Receiver::ReadStat(command::StatType type, std::int32_t &value)
{
	(void)type;
	(void)value;
	return -ENOSYS;
}

/* IQ の受信と復調だけを止める。配信バッファーは止めない。
 * StreamBuffer::Stop() は DriverHost の配信接続を終わらせ、同じ接続では
 * 再開できないため、選局の途中で呼ぶと以後の TS がクライアントへ
 * 届かなくなる (T230C で 2026-10 に実機で確認)。 */
int RtlsdrDevice::Receiver::StopUsbStream()
{
	return parent_.StopStreaming();
}

/* IQ の受信と復調を始める。ロック前から始める。復調器は IQ がないと
 * ロックできないため、T230C のようにロック後の開始にはできない。
 * 復調器は TS が出てから LOCKED になるため、ロック前に配信へ出る
 * TS はない。 */
int RtlsdrDevice::Receiver::StartUsbStream()
{
	return parent_.StartStreaming();
}

/* 配信バッファーの開始・停止はクライアントの SET_CAPTURE だけで行う。 */
int RtlsdrDevice::Receiver::SetCapture(bool capture)
{
	std::lock_guard<std::recursive_mutex> lock(parent_.mutex_);
	if (!capture) {
		int ret = StopUsbStream();
		stream_buf_->Stop();
		parent_.capture_started_ = false;
		return ret;
	}
	if (!parent_.available_ || !parent_.receiver_open_)
		return -ENODEV;
	if (!parent_.capture_started_) {
		if (!stream_buf_->Alloc(static_cast<std::size_t>(188) * parent_.receiver_packets_))
			return -ENOMEM;
		stream_buf_->Start();
		parent_.capture_started_ = true;
	}
	int ret = StartUsbStream();
	if (ret) {
		stream_buf_->Stop();
		parent_.capture_started_ = false;
	}
	return ret;
}

} // namespace px4
