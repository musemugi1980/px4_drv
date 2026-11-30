# Linux 版 DriverHost_PX4 (RTL-SDR ワンセグ受信)

Linux のユーザーランドホストは、`macos/` のツリーから作る。`macos/CMakeLists.txt`
にはもともと Linux 分岐があり (libusb は pkg-config 経由、PC/SC は pcsc-lite)、
ホスト層のソースは POSIX のみで書かれているため、Linux 用のコード置き場を別に
作っていない。機種定義は macOS 版の `DriverHost_PX4.ini` をそのまま使う
([DeviceDefinition29] の RTLSDR 定義を含む)。カーネルモジュールは使わない。

## 必要なもの

Debian 12 の場合:

```
sudo apt install cmake build-essential pkg-config libusb-1.0-0-dev libpcsclite-dev
```

## ビルド

```
git clone -b feature/rtlsdr-oneseg https://github.com/musemugi1980/px4_drv.git
cd px4_drv
cmake -S macos -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target DriverHost_PX4 px4rec -j
```

`build/DriverHost_PX4.ini` は POST_BUILD で `macos/DriverHost_PX4.ini` から
写される。利得は `[DeviceDefinition29.Config]` の `GainTenthDb` (既定 197 = 19.7 dB)。

## ドングルを使う前の準備

Linux のカーネルには同じ USB ID を登録する DVB-T 用ドライバー
(`dvb_usb_rtl28xxu` 系) がある。ドングルをホストが開く前に、bind を解除する:

```
lsusb | grep 0bda:2832
lsmod | grep dvb_usb_rtl28xxu
sudo modprobe -r dvb_usb_rtl28xxu
```

`modprobe -r` が効かない場合は、sysfs から解除する
(`1-2` は `lsusb` の Bus/Device から読み替える):

```
echo -n '1-2' | sudo tee /sys/bus/usb/drivers/dvb_usb_rtl28xxu/unbind
```

ドングルを挿し直すと再度 bind されるため、その都度解除する。
Proxmox の VM で使う場合は、ドングルを VM へパススルーする
(例: `qm set <vmid> -usb0 host=0bda:2832`)。

USB デバイスを開く権限がない場合は、udev ルールを置くか、root で実行する:

```
# /etc/udev/rules.d/20-rtlsdr.rules
SUBSYSTEM=="usb", ATTRS{idVendor}=="0bda", ATTRS{idProduct}=="2832", MODE="0666"
```

## 実行

リポジトリのルートから DriverHost_PX4 を常駐で起動し、別端末で px4rec を使う
(ch27 = 557.143 MHz、ch26 = 551.143 MHz):

```
./build/DriverHost_PX4
./build/px4rec -d 10 T 27 ch27.ts
```

## 確認の状態

2026-11-30 に Muse の VM (Debian 系、ドングルなし) で確認した範囲:
`cmake -S macos` の構成、DriverHost_PX4 と px4rec のビルド、ctest 4/4
(isdbt_oneseg_test、rtlsdr_pipeline_test、device_parity_test、rtlsdr_usb_test)、
記録 IQ でのパイプライン回帰 (1140/884 パケット、sync_loss 0)、DriverHost_PX4 の
起動・常駐・終了と px4rec との接続 (受信機なしのため `no T receiver available` で
終わることを確認)。Linux 実機でのロックは未確認。
