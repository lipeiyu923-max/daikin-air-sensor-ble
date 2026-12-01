# BLE GATT 接口规格（二次开发必读）

本文档完整描述固件的 BLE 接口，按此可实现任意平台的客户端（iOS / Android / Windows / Linux / ESP32…）。
固件实现见 [`firmware/main/app_main.c`](../firmware/main/app_main.c)；参考客户端：macOS App（[`mac-app/`](../mac-app/)）与 Python bleak 命令行工具（[`firmware/ble_ota_client.py`](../firmware/ble_ota_client.py)）。

## 0. 链路参数

| 项 | 值 |
|---|---|
| 广播名 | `Daikin Air` |
| 角色 | 仅外设（Peripheral），最大连接数 **1** |
| 首选 MTU | **256**（单块写负载上限 = MTU − 3 = **253 字节**） |
| 配对/加密 | **无**（`sm_bonding=0`，明文链路，见文末安全建议） |
| 主服务 UUID | `C5966BB3-BB86-4E35-8CA1-81FF173F2213` |

所有多字节整数均为**小端**。命令字节在前。

## 1. 特征一览

| 特征 | UUID（前缀同上 `C5966xxxB-BB86-4E35-8CA1-81FF173F2213`） | 属性 | 用途 |
|---|---|---|---|
| 主读数 | `C5966BB4-…` | Read + Notify | 14 字节空气数据帧，每 5 秒通知 |
| 校准控制 | `C5966BB6-…` | Write（带响应） | CO₂ 校准、温度偏移 |
| OTA 控制 | `C5966BB7-…` | Write（带响应） | BEGIN / COMMIT / ABORT |
| OTA 数据 | `C5966BB8-…` | Write（带响应） | 镜像分块流 |
| OTA 状态 | `C5966BB9-…` | Read + Notify | 8 字节进度/错误状态 |

对只写特征 Read → ATT `0x02`；对只读特征 Write → ATT `0x05`。

## 2. 主读数帧 `C5966BB4`（14 字节，v2）

每 5 秒 Notify 一次；连接后先 Read 一次可立即获得当前值。

| 偏移 | 类型 | 字段 | 单位/说明 |
|---|---|---|---|
| 0 | u8 | 版本 | 恒 **2**；其他值应丢弃 |
| 1 | u8 | flags | 有效位/状态位，见下表 |
| 2–3 | u16 LE | sequence | 帧序号，每新采样 +1（重启归零）；用于去重与新鲜度判断 |
| 4–5 | u16 LE | CO₂ | ppm（flags bit1 有效时） |
| 6–7 | u16 LE | PM2.5 | µg/m³（flags bit2 有效时） |
| 8–9 | i16 LE | 温度 | **0.1 °C**（除以 10；flags bit0 有效时） |
| 10 | u8 | 湿度 | %RH（flags bit0 有效时） |
| 11 | u8 | 保留 | 0 |
| 12–13 | u16 LE | TVOC | ppb（flags bit6 有效时） |

### flags 位定义

| 位 | 掩码 | 含义 |
|---|---|---|
| 0 | 0x01 | 温湿度有效 |
| 1 | 0x02 | CO₂ 有效 |
| 2 | 0x04 | PM2.5 有效 |
| 3 | 0x08 | PM2.5 检测中（测量周期内，读数 0 属正常，不是故障） |
| 4 | 0x10 | CO₂ 预热中（上电 180 秒内） |
| 5 | 0x20 | **固件数据过期**（传感器采样停滞；整帧应视为不可信） |
| 6 | 0x40 | TVOC 有效 |
| 7 | 0x80 | TVOC 预热中（SGP30 上电 15 秒内） |

客户端建议：
- 有效位未置位时不要显示数值，按「预热中 / 检测中 / 不可用」区分展示。
- 用 sequence 去重；超过 15 秒未见新序号视为超时（Mac App 即此策略）。
- TVOC 若要对齐原厂 AB 显示刻度，用 `min(ppb × 3, 10000)` µg/m³。
- 正常运行 flags 多为 `0x47`；PM2.5 测量周期内为 `0x4B`。

## 3. 校准控制 `C5966BB6`

| 写入 | 含义 | 成功 | 失败 |
|---|---|---|---|
| `01`（1 字节） | CO₂ 手动基线校准到 420 ppm（请在室外/通风处执行） | ATT `0x00` | 预热中 → `0x06`；校准失败 → `0x0E` |
| `02` + i16 LE（共 3 字节） | 设置温度偏移，单位 0.1 °C，范围 0–100（0–10.0 °C，默认 60），持久化到 NVS | ATT `0x00` | 超范围 → `0x06` |
| 其他 | — | — | 长度 <1 或 >3 → `0x0D`；未知命令 → `0x06` |

## 4. OTA 协议

### 4.1 OTA 控制 `C5966BB7`

| 写入字节 | 含义 | 成功 |
|---|---|---|
| `01` + u32 LE size + 32B SHA-256（共 **37 字节**） | **BEGIN**：声明镜像大小与摘要，开始会话 | ATT `0x00`，状态→receiving |
| `02`（1 字节） | **COMMIT**：校验并切换启动分区 | ATT `0x00`，状态→rebooting，**2 秒后重启** |
| `03`（1 字节） | **ABORT**：放弃会话 | ATT `0x00`，状态→idle |

校验规则（按顺序）：
- BEGIN：总长 ≠37 → `0x0D`；已有会话（receiving/verifying/rebooting）→ `0x06`；无可用目标分区 → `0x0E`；`size==0` 或 `size>分区容量`（1,572,864 B）→ `0x06`（last_error=size）；`esp_ota_begin` 失败 → `0x0E`。
  - fix2 起使用 `OTA_WITH_SEQUENTIAL_WRITES`（**按写入逐段擦除**），避免一次性预擦除整个分区导致 BLE  supervision timeout 断连。
- COMMIT：长度 ≠1 → `0x0D`；状态 ≠receiving → `0x06`；`received≠declared` → `0x0E`（size）并 abort；SHA-256 不符 → `0x0E`（sha）并 abort；`esp_ota_end` / `set_boot_partition` / NVS 写入失败 → `0x0E`。
- ABORT：长度 ≠1 → `0x0D`；状态 ≠receiving → `0x06`。
- 其他：总长 <1 或 >37 → `0x0D`；未知命令字节 → `0x06`。

### 4.2 OTA 数据 `C5966BB8`

写入**原始镜像分块，无命令头**。

- 长度 0 → `0x0D`；无会话（状态 ≠receiving）→ `0x06`；超过剩余声明大小（declared−received）→ `0x06`。
- 否则**整块接受**（ATT `0x00`）。固件内部按 ≤256 字节分段写 flash 并累计 SHA-256；**256 是内部分段粒度，不是 ATT 拒绝阈值**——客户端协商更大 MTU 时单块可超过 256，固件照样接受。
- 实际单块上限 = 协商 MTU − 3（首选 MTU 256 → 253 字节）。
- **必须用 Write With Response 做流控**：逐块等待 ATT 响应再发下一块。
- 每累计 16 KiB 通过状态特征通知一次进度。

### 4.3 OTA 状态 `C5966BB9`（8 字节）

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0 | u8 | state：0 idle / 1 receiving / 2 verifying / 3 rebooting / 4 error |
| 1–4 | u32 LE | received（已接收字节数） |
| 5 | u8 | last_error：0 none / 1 size / 2 sha / 3 flash / 4 ota_api / 5 aborted |
| 6–7 | u8×2 | 保留，恒 0 |

通知时机：状态变化时；receiving 期间每 16 KiB。客户端应订阅以观察进度与错误。

### 4.4 会话与断连

- 同一时刻仅一个 OTA 会话。
- **BLE 断连或主机复位自动 abort** 进行中的会话（状态→idle、last_error=aborted）。
- OTA 写入会刷新连接活跃时间；OTA 订阅期间不触发空闲断连。
- COMMIT 成功后设备 2 秒重启，客户端应等待重连并确认新固件健康（见 §5）。
- **OTA 期间的行为（如状态灯闪烁）由正在运行的旧固件决定**；新固件的特性要刷入重启后才生效。

### 4.5 ATT 错误码汇总

| 码 | 含义 | 触发场景 |
|---|---|---|
| `0x02` | Read Not Permitted | 对只写特征 Read |
| `0x05` | Write Not Permitted | 对只读特征 Write |
| `0x06` | Request Not Supported | 已有会话、size 非法、状态不符、未知命令、超剩余大小、校准预热中 |
| `0x0D` | Invalid Attribute Value Length | BEGIN≠37、COMMIT/ABORT≠1、数据长度 0、控制帧长度非法 |
| `0x0E` | Unlikely | begin/end/flash/NVS 内部失败、COMMIT 时 size/SHA 不符、校准失败 |

### 4.6 客户端流程（推荐）

1. 连接设备，发现服务，订阅 `C5966BB9`。
2. 计算镜像 SHA-256 与字节数，向 `C5966BB7` 写 BEGIN（37 字节）。
3. 向 `C5966BB8` 逐块写镜像（≤MTU−3，Write With Response 流控），按状态通知显示进度。
4. 收齐后向 `C5966BB7` 写 COMMIT；设备校验 SHA、切换启动分区、2 秒后重启。
5. 重连，确认帧序号归零重新递增（新固件已启动），观察 120 秒健康确认。
6. 失败按 ATT 码 + last_error 提示；中止写 ABORT。单块写建议 15 秒超时。

实测参考：514 KB 镜像约 7.5 分钟传完（253 B/块、逐块等响应、无额外 pacing）。

## 5. 防砖机制（应用层，不改 bootloader）

NVS 命名空间 `daikin_cal` 内 `ota_pending` / `ota_tries` 两个 u8 键：

- COMMIT 成功：`ota_pending=1`、`ota_tries=0`。
- 每次启动（传感器/BLE 初始化之前）：若 pending 则 tries+1；**tries>3 自动回退**到上一镜像分区并重启。
- **健康确认**：BLE 可用且传感器帧新鲜（序号 15 秒内有变化）连续累计 **120 秒** → 清 pending/tries。
- 回退目标是「上一个自研固件」，不是原厂（首次 OTA 已覆盖 ota_0）。恢复原厂需 UART 全片备份，见 [flashing.md](flashing.md)。

## 6. 安全建议（欢迎贡献）

当前 OTA 无链路加密、不要求配对、无镜像签名，仅 SHA-256 完整性校验。附近任意 BLE 客户端均可刷写任意镜像。建议后续加固：

1. LE Secure Connections 绑定 + 加密链路；
2. 镜像签名验证（如 ECDSA-P256，公钥固化固件）；
3. 客户端鉴权/白名单；
4. OTA 会话速率限制。

在此之前，请仅在受控物理环境使用本固件。