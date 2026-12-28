# CANable gs_usb 驱动部署

用于 Linux + systemd 环境：通过 `gs_usb` 驱动识别 USB-CAN 设备，并按 USB ID 和通道将接口命名为 `can1`～`can6`，启用 CAN FD。

## 安装

仓库克隆后，从仓库根目录执行：

```bash
sudo bash public/scripts/canable_gs_usb/install.sh
```

源码包解压后，脚本位于源码根目录的 `scripts/` 下：

```bash
sudo bash scripts/canable_gs_usb/install.sh
```

安装器会安装初始化脚本、systemd 服务和 udev 热插拔规则，启用开机启动，并立即执行一次初始化。系统需具备 `gs_usb` 驱动、`iproute2` 和 `systemd`。macOS 不需要安装该驱动。

## 接口映射

| USB ID | 通道 0（dev_id=0） | 通道 1（dev_id=1） |
| --- | --- | --- |
| ad50:60c5 | can1 | can2 |
| ad50:60c6 | can3 | can4 |
| ad50:60c7 | can5 | can6 |

六路统一使用 CAN FD：仲裁段 1 Mbit/s、采样点 0.75；数据段 5 Mbit/s、采样点 0.75。回环和只听模式关闭。参数在 `canable-gs-usb-up.sh` 顶部配置。

热插拔时 udev 会再次执行初始化；已经按目标名称 UP 的接口不会重新配置。安装器还会为已有的 `/etc/systemd/network/80-can.network`、`81-canfd.network` 补充 `Driver=can`，避免 systemd-networkd 抢占 CANable 接口。

## 检查

```bash
ip -details link show type can
systemctl --no-pager status canable-gs-usb.service
journalctl -b -u canable-gs-usb.service -n 50 --no-pager
```

`canable-gs-usb.service` 是 `Type=oneshot` 服务；执行成功后显示 `inactive (dead)` 且 `status=0/SUCCESS` 属于正常现象，不代表 CAN 接口被关闭。

完整说明见 Linux 端 CANable 部署 SOP。
