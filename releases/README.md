# 预编译固件

## daikin_air_ble_fix3.bin（当前最新）

| 项 | 值 |
|---|---|
| 字节数 | 514,544 |
| SHA-256 | `0a9dbfc345018bba351f14fd89ca2a9f20eddf003d7b97feb546a2a0105f77dd` |
| 构建 | ESP-IDF v6.0.1，GCC 15.2.0，目标 esp32，DIO/40M/4MB |
| 测试 | 170 项离线回归全绿（BLE 62 + 传感器 62 + 守卫 46） |
| 实测 | 已经两轮 BLE 无线 OTA 实机刷入验证（含防砖健康确认） |

### fix3 相对 fix2 的变更

- **OTA 期间状态灯（GPIO25，原 WiFi 灯）约 1 Hz 低频闪烁**，会话结束自动恢复「空气全优」指示；
  分级灯（CO₂/TVOC/PM2.5）行为不变。注意：闪烁由**接收端正在运行的固件**实现，
  需先刷入 fix3，之后的 OTA 才能看到闪烁。

### fix2 相对初版的关键修复

- `esp_ota_begin` 改用 `OTA_WITH_SEQUENTIAL_WRITES`（按写入逐段擦除），
  修复一次性预擦除导致的 BLE supervision timeout 断连（reason 520）。

## 刷写方式

- **首次（UART）**：见 [docs/flashing.md](../docs/flashing.md)。守卫工具只写 ota_1 + otadata。
- **之后（无线）**：Mac App 面板「固件更新」选择本文件，或：

```bash
pip install bleak
python ../firmware/ble_ota_client.py daikin_air_ble_fix3.bin
```

校验下载完整性：

```bash
shasum -a 256 daikin_air_ble_fix3.bin
# 应为 0a9dbfc345018bba351f14fd89ca2a9f20eddf003d7b97feb546a2a0105f77dd
```