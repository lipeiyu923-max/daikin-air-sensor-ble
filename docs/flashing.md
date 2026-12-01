# 刷写指南（首次 UART + 日常无线 OTA）

> **出处**：本文的拆机与 GPIO0 短接刷写步骤、PCB 引脚图片均来自
> [louliangsheng/daikin-air-sensor](https://github.com/louliangsheng/daikin-air-sensor)（ESPHome 方案），特此致谢。
> 拆解视频（B站）：<https://www.bilibili.com/video/BV1PY4y1y7sE>
> 参考项目致谢的先行者：严泽远（nixieclock）、MiWyf、LeoDJ。
> 本仓库的守卫刷写工具与无线 OTA 为自研，刷写目标与恢复策略见下文。

## 0. 总览

- **首次刷写必须 UART**（拆机 + 短接 GPIO0），只需一次。
- **之后所有升级都走 BLE 无线 OTA**，无需再拆机。
- 本固件**不改分区表、不改 bootloader**；守卫 UART 刷写只写 `ota_1`（0x190000）与 otadata 的 0xE000 扇区。
- **强烈建议首次刷写前备份原厂全片**（4 MiB），这是日后恢复原厂的唯一途径。

## 1. 拆机与进入 BOOT 模式

以下步骤与图片出自参考项目：

1. 拆开外壳，取出 PCB（参见上方 B站 拆解视频）。
2. **BRY88AB151K 版为短接图片中 GPIO0 两个针脚（其中一个为 GND），短接后上电即可进入 BOOT 刷写模式**，然后将图片中的 RXD、TXD、GND 连接到 USB 转 TTL 刷机板的 TX、RX、GND 上（注意交叉：板 RXD ↔ 刷机板 TX，板 TXD ↔ 刷机板 RX）。

![GPIO0 与 UART 引脚位置](images/replication.jpg)

3. **进入 BOOT 后 PCB 板上的 LED 灯不亮**。若无法烧录，可尝试对调 RXD/TX 针脚，或一直短接 GPIO0/GND 并重新上电。
4. 刷机板电平必须是 **3.3 V**。
5. 该板 **DTR/RTS 未接 EN/GPIO0，无自动复位电路**：刷写完成后需**手动移除 GPIO0 短接并重新上电（或短接 RST 复位）**才进入正常启动，软件复位无效。

## 2. 备份原厂全片（强烈建议）

进 BOOT 模式后，用 esptool 只读备份：

```bash
python -m esptool --port <你的串口> --baud 115200 read-flash 0 0x400000 factory-backup.bin
# 记录 SHA-256，之后所有守卫操作都要用它核对
sha256sum factory-backup.bin   # macOS: shasum -a 256
```

备份文件请妥善保管，**不要提交到任何公开仓库**。

## 3. 守卫 UART 刷入本固件

工具在 [`firmware/`](../firmware/)，依赖 `esptool==5.7.0` + `pyserial`（Python ≥3.10）：

```bash
python -m venv venv && venv/bin/pip install esptool==5.7.0 pyserial
```

### 3.1 板子还是原厂固件 → `ota_trial.py trial`

要求全片与原厂备份逐字节一致（preflight），然后只写 ota_1 + otadata：

```bash
python ota_trial.py trial --port <串口> \
    --stock factory-backup.bin --stock-sha256 <备份的SHA256> \
    --manifest <发布目录>/manifest.json \
    --expected-sha256 <镜像的SHA256>
```

（没有发布目录时可用 `--build-dir <idf构建目录>` 代替 `--manifest`。）

### 3.2 板子已跑过自研固件 → `flash_bounded.py`

不要求全片等于原厂，但要求 bootloader/分区表/phy_init/尾部仍与原厂一致；只替换 ota_1 与 0xE000 选择子，全片回读证明其他字节不变：

```bash
python flash_bounded.py --port <串口> \
    --stock factory-backup.bin --stock-sha256 <备份的SHA256> \
    --manifest <发布目录>/manifest.json \
    --expected-sha256 <镜像的SHA256>
```

### 3.3 只有预编译 .bin（releases/）

`releases/daikin_air_ble_fix3.bin` 是纯应用镜像。守卫工具的离线校验需要配套 sdkconfig/分区表，
按 [firmware/README.md](../firmware/README.md) 用 ESP-IDF 构建一次即可得到（`firmware/build/`），
然后直接把预编译镜像作为 `--image` 传入：

```bash
python flash_bounded.py --port <串口> \
    --stock factory-backup.bin --stock-sha256 <备份的SHA256> \
    --image ../releases/daikin_air_ble_fix3.bin --build-dir build \
    --expected-sha256 0a9dbfc345018bba351f14fd89ca2a9f20eddf003d7b97feb546a2a0105f77dd
```

> 守卫清单与原厂备份绑定：`--stock-sha256` 必须是**你自己这台机器**备份的哈希
> （NVS 里有出厂校准数据，每台不同），所以不能直接复用别人发布的 manifest。

### 3.4 不装 ESP-IDF 的手动刷写（自担风险）

裸 esptool 没有越界保护与回读校验，**仅在你清楚分区布局时使用**：

```bash
# 1. 读出当前 otadata（8 KiB）
python -m esptool --port <串口> read-flash 0xD000 0x2000 otadata.bin
# 2. 离线生成指向 ota_1 的下一个启动选择子
python make_selector.py otadata.bin selector.bin
# 3. 写应用镜像 + 选择子（仅这两个地址！）
python -m esptool --port <串口> write-flash 0x190000 ../releases/daikin_air_ble_fix3.bin 0xE000 selector.bin
```

### 守卫特性（两个工具共有）

- 连接不复位（DTR/RTS 拉低）、禁用 esptool 隐式重试/重连；
- 写前持久化回滚备份与写意图日志；每段写后立即回读逐字节比对；
- 结束后独立全片回读，证明**只有批准范围变化**；
- 任何校验失败即停，不重试、不覆盖、不自动复位。

刷写完成后：**移除 GPIO0 短接 → 重新上电**，设备即以新固件启动并开始 BLE 广播（`Daikin Air`）。

## 4. 日常升级：无线 OTA

### 方式 A：macOS 菜单栏 App

[mac-app](../mac-app/) 面板里选择 `.bin` 文件即可无线刷入，带进度条与错误提示。

### 方式 B：Python 命令行（跨平台）

```bash
pip install bleak
python firmware/ble_ota_client.py releases/daikin_air_ble_fix3.bin
# 可选：--address XX:XX:XX:XX:XX:XX  --chunk 253  --name "Daikin Air"
```

刷写期间机身**状态灯（原 WiFi 灯）约 1 Hz 闪烁**（fix3 起），COMMIT 后设备 2 秒重启。
注意：**首次无线 OTA 会写入 ota_0，覆盖原厂应用镜像**——请确认已备份原厂全片。

## 5. 恢复原厂

```bash
python restore_factory.py --port <串口> \
    --stock factory-backup.bin --stock-sha256 <备份的SHA256>
```

只把 NVS、otadata 0xE000、两个 OTA 槽恢复为原厂字节（bootloader/分区表/phy_init 本就不动），
结束后全片与备份逐字节一致。同样需手动重新上电。

## 6. 只读串口观察

```bash
python firmware/serial_log.py 60 <串口>   # 抓 60 秒日志到当前目录，不复位
```

正常启动应看到 `BLE advertising: Daikin Air`、采样序号递增、无 boot loop。