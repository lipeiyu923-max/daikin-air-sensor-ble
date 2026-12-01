# 大金空气传感器 BLE 改造（Daikin Air Sensor BLE）

把大金 **BRY88AB151K** 空气检测器（大金空气传感器）从「Wi-Fi + 云端」方案改造为**纯蓝牙本地方案**：
自研 ESP32 固件（ESP-IDF + NimBLE）+ macOS 菜单栏 App，数据不出家门，支持**无线 OTA** 升级固件。

![设备外观](docs/images/BRY88AB151K.jpg)

## 功能

- **四项空气指标**：CO₂（CM1106）、PM2.5（PM2105）、TVOC（SGP30）、温湿度（HDC1080），每 5 秒经 BLE 通知推送
- **机身指示灯保留**：CO₂ / TVOC / PM2.5 三灯按阈值分级点亮（与原厂刻度一致），状态灯（原 WiFi 灯）改为「空气全优」指示
- **CO₂ 校准**：手动基线校准（420 ppm）+ 自动校准；温度偏移补偿可经 BLE 配置
- **无线 OTA**：通过 BLE 直接刷写固件，SHA-256 完整性校验 + 应用层防砖（启动计数回退 + 120 秒健康确认）
- **OTA 可视反馈**：刷写期间状态灯约 1 Hz 低频闪烁，结束自动恢复
- **macOS 菜单栏 App**：实时读数、分级配色、通风提醒、CO₂ 校准按钮、固件无线更新（含进度显示）
- **跨平台 OTA 客户端**：附 Python（bleak）命令行刷写工具，Windows / Linux / macOS 均可用

**明确不做**：甲醛（CH₂O）检测（硬件无此传感器）、Wi-Fi 联网。不改分区表、不改 bootloader。

## 仓库结构

```
firmware/          ESP32 固件源码（ESP-IDF v6.0.1，C）+ 离线测试 + 守卫刷写工具
mac-app/           macOS 菜单栏 App（Swift 6，AppKit + SwiftUI + CoreBluetooth）
releases/          预编译固件镜像（fix3，可直接无线刷入）
docs/
  ble-protocol.md  BLE GATT 接口完整规格（二次开发必读）
  flashing.md      拆机、GPIO0 短接、UART 首次刷写与恢复原厂
  hardware.md      硬件引脚、传感器与指示灯说明
  images/          引脚图片（出处见下）
```

## 快速开始

1. **硬件与拆机**：阅读 [docs/hardware.md](docs/hardware.md) 与 [docs/flashing.md](docs/flashing.md)。
2. **首次刷写**（UART，只需一次）：短接 GPIO0 进 BOOT 模式，用守卫工具把 `releases/daikin_air_ble_fix3.bin` 写入 `ota_1` 分区——**只写 ota_1 + otadata，绝不动 bootloader / 分区表 / 原厂 NVS**。详见 [docs/flashing.md](docs/flashing.md)。
3. **日常使用**：构建并安装 [mac-app](mac-app/README.md)，菜单栏即可看读数。
4. **以后升级固件**：直接在 Mac App 里选新 `.bin` 无线刷入，或用 `firmware/ble_ota_client.py`，无需再拆机短接。
5. **二次开发**：BLE 接口（服务/特征 UUID、14 字节数据帧、OTA 协议、ATT 错误码）全部公开在 [docs/ble-protocol.md](docs/ble-protocol.md)。

## 安全提示

当前 OTA **无链路加密、不要求配对、无镜像签名**，仅做 SHA-256 完整性校验：附近任意 BLE 客户端都能发起刷写。请仅在受控物理环境使用；欢迎贡献绑定/加密/签名加固（见协议文档末尾的建议）。

## 致谢与出处

- 拆机方法、GPIO0 短接刷写步骤与 PCB 引脚图片来自 **[louliangsheng/daikin-air-sensor](https://github.com/louliangsheng/daikin-air-sensor)**（ESPHome 方案），本仓库的刷写文档与图片均出自该项目，特此致谢。
- 拆解视频（B站）：<https://www.bilibili.com/video/BV1PY4y1y7sE>
- 参考项目致谢的先行者：严泽远（nixieclock）、MiWyf、LeoDJ。
- 本仓库的固件与 Mac App 为独立实现（非 ESPHome），BLE 协议与 OTA 机制为自研。

## License

[MIT](LICENSE)