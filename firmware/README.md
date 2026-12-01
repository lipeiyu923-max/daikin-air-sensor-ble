# ESP32 固件（daikin-ab-ble）

ESP-IDF **v6.0.1** / NimBLE / 目标 esp32（WROOM-32，DIO / 40 MHz / 4 MiB）。
仅 BLE 外设，最大连接 1，首选 MTU 256；Wi-Fi 不启用。

## 源码

| 文件 | 说明 |
|---|---|
| `main/app_main.c` | BLE GATT 服务、采样/指示灯循环、OTA 状态机与防砖 |
| `main/sensors.c` / `sensors.h` | CM1106 / PM2105 / SGP30 / HDC1080 驱动、校准与基线持久化 |
| `partitions_daikin_ab.csv` | 原厂分区表（**不要改**） |
| `sdkconfig.defaults` | 关键配置（NimBLE 单连接、主机任务栈 6144、自定义分区表等） |
| `sdkconfig` | 完整生成配置（守卫工具据此校验构建） |

## 构建

```bash
# 安装 ESP-IDF v6.0.1 后：
idf.py set-target esp32
idf.py build
# 产物：build/daikin_air_ble.bin
```

注意：顶层 `CMakeLists.txt` 把 `ESPTOOL_WRAPPER` 指向 `esptool_guard.py`——
**构建系统内的一切串口烧录命令都会被拦截**（只允许 elf2image/image-info 等离线命令）。
刷写一律走下面的守卫工具或无线 OTA，这是有意设计。

## 离线测试（无需硬件）

C host 测试用确定性 mock 编译真实应用 C 代码（TinyCC / GCC / Clang 均可）：

```bash
python3 tests/test_ble_host.py --cc clang        # BLE/OTA/防砖 62 项
python3 tests/test_sensors_host.py --compiler clang  # 传感器 62 项
```

守卫工具测试（需 `esptool==5.7.0` + `pyserial`，Python ≥3.10）：

```bash
python -m venv venv && venv/bin/pip install esptool==5.7.0 pyserial
venv/bin/python -m unittest test_ota_trial test_esptool_guard   # 45 项
```

## 守卫刷写 / 恢复工具

| 脚本 | 用途 |
|---|---|
| `ota_trial.py` | `check`（纯离线校验）/ `trial`（原厂全片 preflight 后只写 ota_1+otadata）/ `restore`（按 trial 备份回滚） |
| `flash_bounded.py` | 板子已跑自研固件时的受限刷写：只换 ota_1+0xE000，其余字节全片比对不变 |
| `ota_release.py` | 离线打包发布（app/config/partition/manifest，**不含 bootloader**） |
| `restore_factory.py` | 用原厂备份恢复 NVS/otadata/两个 OTA 槽（bootloader/分区表不动） |
| `make_selector.py` | 离线生成 otadata 启动选择子（手动刷写用） |
| `serial_log.py` | 只读 UART 抓日志（DTR/RTS 拉低，不复位） |
| `ble_ota_client.py` | 跨平台 BLE 无线 OTA 客户端（bleak） |
| `esptool_guard.py` | 构建期 esptool 包装器，拦截一切串口命令 |

共同安全特性：连接不复位、禁隐式重试、写前持久化回滚备份与写意图、写后逐字节回读、
结束独立全片比对、失败即停不覆盖。会话相关参数（原厂备份路径/哈希、板 MAC、串口）
全部经 `--stock/--stock-sha256/--mac/--port` 传入，缺省 fail-closed。

完整刷写步骤见 [docs/flashing.md](../docs/flashing.md)。

## 打包发布

```bash
venv/bin/python ota_release.py package --build-dir build --output-root <目录> \
    --stock factory-backup.bin --stock-sha256 <sha256>
```

生成 `daikin-guarded-release-<随机>/`：镜像 + sdkconfig + sdkconfig.json + 分区表 + manifest。