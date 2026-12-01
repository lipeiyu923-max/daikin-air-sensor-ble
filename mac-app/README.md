# macOS 菜单栏 App（办公室空气检测）

Swift 6 / AppKit + SwiftUI / CoreBluetooth / CryptoKit。菜单栏实时显示空气读数，
点开面板看四项指标、分级与告警，支持 CO₂ 校准与固件无线更新。

## 要求

- macOS 13+
- Xcode Command Line Tools（`xcode-select --install`，提供 swiftc 与 SDK）
- 蓝牙权限（首次启动会弹窗；App 为 App Sandbox + `device.bluetooth` entitlement，ad-hoc 签名）

## 构建与测试

```bash
./build.sh        # 构建 build/办公室空气检测.app（swiftc -O，ad-hoc 签名）
./build.sh test   # 离线单元测试（帧解析/新鲜度/分级/告警/OTA 协议）
```

## 安装

```bash
# 退出旧实例后：
rm -rf ~/Applications/办公室空气检测.app
ditto build/办公室空气检测.app ~/Applications/办公室空气检测.app
open ~/Applications/办公室空气检测.app
```

> ad-hoc 签名每次重新构建 cdhash 都会变，macOS 可能重新弹蓝牙授权，属正常现象。

## 使用

- 菜单栏图标旁显示 CO₂ 读数；点击展开面板：CO₂ / PM2.5 / TVOC / 温湿度，分级配色与机身灯一致。
- **CO₂ 校准**：先把设备放到室外新鲜空气中等约 3 分钟，再点面板里的「CO₂ 校准」（标定为 420 ppm）。
- **固件更新**：面板「固件更新 → 选择固件…」选 `.bin`，经 BLE 写入（SHA-256 校验），完成后设备自动重启。
  刷写期间设备状态灯约 1 Hz 闪烁（需设备已在运行 fix3 或更新固件）。
- 断连自动重连（指数退避），休眠唤醒自动重连；15 秒无新帧标记数据过期。

## 自动化钩子（可选）

```bash
open ~/Applications/办公室空气检测.app --args --ota-upload /path/to/firmware.bin
```

启动时自动执行一次 OTA。注意沙箱限制：文件必须先放进 App 容器 tmp 目录
`~/Library/Containers/local.daikin.air-monitor/Data/tmp/`，再从那里传入路径。

## 日志

```bash
/usr/bin/log show --last 10m --info --predicate 'subsystem == "local.daikin.air-monitor"'
```

（zsh 内建 `log` 会遮蔽系统命令，请用全路径；帧序号日志是 INFO 级，需 `--info`。）

## 源码结构

| 文件 | 说明 |
|---|---|
| `Sources/DaikinAirApp.swift` | 入口、菜单栏、确认对话框、OTA 文件选择 |
| `Sources/AirMonitor.swift` | CoreBluetooth 扫描/连接/订阅/重连、OTA 写流控 |
| `Sources/AirSample.swift` | v2 帧解析、新鲜度状态机、重连退避 |
| `Sources/AirOTA.swift` | OTA 载荷构造（BEGIN/分块/SHA-256）与状态解析 |
| `Sources/AirFirmwareUpdater.swift` | OTA 阶段机（上传/提交/重启/失败），ATT 错误映射 |
| `Sources/AirScale.swift` / `AirWarnings.swift` | 分级阈值（与机身灯一致）、告警阈值 |
| `Sources/AirPanel.swift` / `AirNotifications.swift` | SwiftUI 面板与系统通知 |
| `Tests/AirSampleTests.swift` | 离线测试 |

BLE 协议细节见 [docs/ble-protocol.md](../docs/ble-protocol.md)。