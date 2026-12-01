import AppKit
import SwiftUI

struct AirPanel: View {
    let status: ConnectionStatus
    let stream: SampleStream
    let grades: [AirMetric: Int]
    let canCalibrate: Bool
    let calibrate: () -> Void
    let otaAvailable: Bool
    let firmwarePhase: AirFirmwareUpdater.Phase
    let chooseFirmware: () -> Void
    let cancelFirmware: () -> Void
    let notificationAccess: NotificationAccess
    let notificationAction: () -> Void
    let reconnect: () -> Void
    let quit: () -> Void

    private static let appIcon = Bundle.main.url(forResource: "DaikinAir", withExtension: "icns")
        .flatMap { NSImage(contentsOf: $0) }

    @Environment(\.colorScheme) private var scheme
    @Environment(\.accessibilityReduceTransparency) private var reduceTransparency

    private var sample: AirSample? {
        if case .fresh(let sample) = stream.availability { return sample }
        return nil
    }

    private var dark: Bool { scheme == .dark }
    private var teal: Color { dark ? Color(red: 0.42, green: 0.87, blue: 0.80) : Color(red: 0.04, green: 0.44, blue: 0.40) }
    private var amber: Color { dark ? Color(red: 1.0, green: 0.73, blue: 0.40) : Color(red: 0.60, green: 0.32, blue: 0.07) }
    private var blue: Color { dark ? Color(red: 0.54, green: 0.77, blue: 1.0) : Color(red: 0.17, green: 0.39, blue: 0.66) }
    private var violet: Color { dark ? Color(red: 0.78, green: 0.72, blue: 1.0) : Color(red: 0.36, green: 0.30, blue: 0.61) }
    private var cardFill: Color { .white.opacity(dark ? 0.065 : 0.52) }

    var body: some View {
        VStack(spacing: 9) {
            header.padding(.bottom, 3)
            metric(.co2, icon: "wind", tint: teal, sample?.co2, featured: true)
            HStack(spacing: 9) {
                metric(.temperature, icon: "thermometer", tint: amber, sample?.temperature)
                metric(.humidity, icon: "drop", tint: blue, sample?.humidity)
            }
            HStack(spacing: 9) {
                metric(.pm25, icon: "aqi.medium", tint: blue, sample?.pm25)
                metric(.tvoc, icon: "waveform.path", tint: violet, sample?.tvoc)
            }
            dataStatus
            notificationRow
            firmwareRow
            Divider()
            actions
        }
        .padding(14)
        .frame(width: 376)
        .background {
            if reduceTransparency {
                Color(nsColor: .windowBackgroundColor)
            }
            LinearGradient(
                colors: [Color(red: 0.40, green: 0.70, blue: 0.98).opacity(dark ? 0.18 : 0.24), .clear],
                startPoint: .topLeading, endPoint: .bottomTrailing
            )
        }
    }

    private var header: some View {
        HStack(spacing: 9) {
            Group {
                if let icon = Self.appIcon {
                    Image(nsImage: icon).resizable()
                } else {
                    Image(systemName: "leaf.fill")
                        .font(.system(size: 16, weight: .semibold))
                        .foregroundStyle(teal)
                }
            }
            .frame(width: 35, height: 35)
            .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 2) {
                Text("办公室空气检测")
                    .font(.system(size: 17, weight: .semibold))
                Text("室内环境 · 蓝牙实时监测")
                    .font(.system(size: 11, weight: .medium))
                    .foregroundStyle(.secondary)
            }
            Spacer(minLength: 4)
            HStack(spacing: 5) {
                Circle().fill(linkTint).frame(width: 6, height: 6)
                    .accessibilityHidden(true)
                Text(linkTitle).font(.system(size: 11, weight: .semibold))
            }
            .foregroundStyle(linkTint)
            .padding(.vertical, 6)
            .padding(.horizontal, 8)
            .background(linkTint.opacity(0.12), in: Capsule())
            .fixedSize()
        }
    }

    private func metric<T: BinaryInteger>(
        _ kind: AirMetric, icon: String, tint: Color, _ reading: SensorReading<T>?, featured: Bool = false
    ) -> some View {
        let scale = kind.scale
        let value = kind.value(from: reading)
        let band = value.map { v in grades[kind].map { scale.bands[$0] } ?? scale.band(for: v) }
        let warning = kind.isGraded
            ? grades[kind].flatMap(kind.direction(forBand:))
            : value.flatMap(kind.direction(for:))
        let guidance = "\(scale.guidance)\n应用提醒阈值：\(kind.warningRange)"
        return VStack(alignment: .leading, spacing: 5) {
            HStack(spacing: 6) {
                Image(systemName: icon)
                    .font(.system(size: featured ? 13 : 11, weight: .semibold))
                    .foregroundStyle(tint)
                    .frame(width: featured ? 26 : 22, height: featured ? 26 : 22)
                    .background(tint.opacity(0.10), in: RoundedRectangle(cornerRadius: 7))
                    .accessibilityHidden(true)
                Text(featured ? "二氧化碳 CO₂" : kind.title)
                    .font(.system(size: featured ? 13 : 12, weight: .semibold))
                    .foregroundStyle(.secondary)
                    .fixedSize()
                Spacer(minLength: 0)
                if let band {
                    let tone = color(for: warning == nil || kind.isGraded ? band.tone : .high)
                    Text(warning.map(kind.warningTitle(for:)) ?? band.label)
                        .font(.system(size: 10, weight: .semibold))
                        .foregroundStyle(tone)
                        .padding(.horizontal, 6)
                        .padding(.vertical, 4)
                        .background(tone.opacity(0.11), in: Capsule())
                        .fixedSize()
                }
            }
            HStack(alignment: .firstTextBaseline, spacing: 5) {
                if let value {
                    Text(kind.format(value))
                        .font(.system(size: featured ? 35 : 25, weight: .semibold))
                        .monospacedDigit()
                        .lineLimit(1)
                        .minimumScaleFactor(0.7)
                    Text(kind.unit)
                        .font(.system(size: featured ? 15 : 11, weight: .medium))
                        .foregroundStyle(.secondary)
                        .fixedSize()
                } else {
                    switch reading {
                    case .warmingUp: metricState("预热中", tint: amber)
                    case .measuring: metricState("检测中", tint: blue)
                    case .unavailable: metricState("不可用", tint: .secondary)
                    default: metricState("—", tint: .secondary)
                    }
                }
            }
            .frame(height: featured ? 41 : 28, alignment: .leading)
            scaleBar(scale, value: value)
                .accessibilityHidden(true)
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding(featured ? 13 : 11)
        .background {
            let shape = RoundedRectangle(cornerRadius: featured ? 18 : 15)
            shape.fill(cardFill)
                .overlay { shape.strokeBorder(.white.opacity(dark ? 0.10 : 0.56), lineWidth: 0.5) }
        }
        .help(guidance)
        .accessibilityElement(children: .combine)
        .accessibilityHint(guidance)
    }

    private func scaleBar(_ scale: AirScale, value: Double?) -> some View {
        GeometryReader { proxy in
            let width = proxy.size.width
            let inset: CGFloat = 5
            let trackWidth = max(width - 2 * inset, 0)
            let ticks = scale.bands.map(\.start) + [scale.upper]
            HStack(spacing: 0) {
                ForEach(scale.bands.indices, id: \.self) { index in
                    let fraction = scale.position(for: ticks[index + 1]) - scale.position(for: ticks[index])
                    Rectangle()
                        .fill(value == nil ? Color.secondary.opacity(0.16) : color(for: scale.bands[index].tone).opacity(0.61))
                        .frame(width: trackWidth * fraction)
                }
            }
            .frame(height: 6)
            .clipShape(Capsule())
            .position(x: width / 2, y: 6)

            if let value {
                Circle()
                    .fill(.white)
                    .overlay { Circle().strokeBorder(Color(red: 0.08, green: 0.16, blue: 0.21), lineWidth: 1.7) }
                    .frame(width: 11, height: 11)
                    .position(x: inset + trackWidth * scale.position(for: value), y: 6)
            }

            ForEach(ticks, id: \.self) { tick in
                let label = tick.formatted(.number.grouping(.never))
                Text(label)
                    .font(.system(size: 9, weight: .medium, design: .monospaced))
                    .foregroundStyle(.secondary)
                    .fixedSize()
                    .position(x: min(max(inset + trackWidth * scale.position(for: tick), CGFloat(label.count) * 2.8),
                                     width - CGFloat(label.count) * 2.8), y: 19)
            }
        }
        .frame(height: 24)
    }

    private func color(for tone: AirScale.Tone) -> Color {
        switch tone {
        case .cool: blue
        case .good: teal
        case .caution: amber
        case .high: dark ? Color(red: 1, green: 0.64, blue: 0.60) : Color(red: 0.64, green: 0.22, blue: 0.20)
        case .severe: dark ? Color(red: 1, green: 0.42, blue: 0.42) : Color(red: 0.52, green: 0.08, blue: 0.08)
        }
    }

    private func metricState(_ text: String, tint: some ShapeStyle) -> some View {
        Text(text)
            .font(.system(size: 14, weight: .medium))
            .foregroundStyle(tint)
    }

    private var dataStatus: some View {
        HStack(alignment: .top, spacing: 8) {
            Image(systemName: dataSymbol)
                .font(.system(size: 13, weight: .medium))
                .foregroundStyle(dataTint)
                .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 3) {
                Text(dataTitle).font(.system(size: 12, weight: .semibold))
                    .foregroundStyle(dataTint)
                Text(dataDetail).font(.system(size: 11))
                    .foregroundStyle(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
            }
            Spacer(minLength: 0)
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 3)
        .accessibilityElement(children: .combine)
    }

    private var notificationRow: some View {
        let enabled = notificationAccess == .allowed
        let label: String = switch notificationAccess {
        case .checking, .notRequested: "启用通知"
        case .denied: "通知设置"
        case .allowed: "测试通知"
        }
        let detail: String = switch notificationAccess {
        case .checking: "正在读取通知权限"
        case .notRequested: "授权后可接收持续超标通知"
        case .denied: "通知已被系统关闭"
        case .allowed: "连续 \(AirWarningTracker.delaySeconds) 秒达到警戒线时发送"
        }
        let thresholds = AirMetric.allCases.map(\.warningRange).joined(separator: "\n")
        return HStack(spacing: 8) {
            Image(systemName: enabled ? "bell.badge" : "bell")
                .font(.system(size: 13, weight: .medium))
                .foregroundStyle(enabled ? blue : Color.secondary)
                .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 3) {
                Text("异常提醒").font(.system(size: 12, weight: .semibold))
                Text(detail).font(.system(size: 11)).foregroundStyle(.secondary)
            }
            .help(thresholds)
            .accessibilityElement(children: .combine)
            .accessibilityHint(thresholds)
            Spacer()
            Button(action: notificationAction) {
                Text(label)
                    .font(.system(size: 11, weight: .semibold))
                    .foregroundStyle(blue)
                    .padding(.horizontal, 9)
                    .padding(.vertical, 5)
                    .background(blue.opacity(0.11), in: RoundedRectangle(cornerRadius: 7))
            }
            .buttonStyle(.plain)
            .disabled(notificationAccess == .checking)
            .opacity(notificationAccess == .checking ? 0.5 : 1)
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 4)
    }

    private var firmwareRow: some View {
        let busy: Bool = switch firmwarePhase {
        case .uploading, .committing, .rebooting: true
        default: false
        }
        let failed: Bool = if case .failed = firmwarePhase { true } else { false }
        return HStack(spacing: 8) {
            Image(systemName: "arrow.triangle.2.circlepath")
                .font(.system(size: 13, weight: .medium))
                .foregroundStyle(failed ? Color(red: 0.64, green: 0.22, blue: 0.20) : blue)
                .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 3) {
                Text("固件更新").font(.system(size: 12, weight: .semibold))
                Text(firmwareDetail).font(.system(size: 11))
                    .foregroundStyle(failed ? Color(red: 0.64, green: 0.22, blue: 0.20) : Color.secondary)
                    .fixedSize(horizontal: false, vertical: true)
            }
            Spacer()
            if busy {
                Button(action: cancelFirmware) {
                    Text("取消")
                        .font(.system(size: 11, weight: .semibold))
                        .foregroundStyle(blue)
                        .padding(.horizontal, 9)
                        .padding(.vertical, 5)
                        .background(blue.opacity(0.11), in: RoundedRectangle(cornerRadius: 7))
                }
                .buttonStyle(.plain)
            } else {
                Button(action: chooseFirmware) {
                    Text(firmwarePhase == .done ? "再次更新" : "选择固件…")
                        .font(.system(size: 11, weight: .semibold))
                        .foregroundStyle(blue)
                        .padding(.horizontal, 9)
                        .padding(.vertical, 5)
                        .background(blue.opacity(0.11), in: RoundedRectangle(cornerRadius: 7))
                }
                .buttonStyle(.plain)
                .disabled(!otaAvailable || status != .connected)
                .opacity(otaAvailable && status == .connected ? 1 : 0.5)
            }
        }
        .padding(.horizontal, 8)
        .padding(.vertical, 4)
        .help(otaAvailable
              ? "选择 .bin 固件镜像，经蓝牙写入并校验 SHA-256 后重启生效。"
              : "需要带 BLE OTA 功能的固件版本。")
    }

    private var firmwareDetail: String {
        switch firmwarePhase {
        case .idle:
            return otaAvailable ? "选择 .bin 固件文件，经蓝牙写入并校验。" : "当前固件不支持蓝牙更新。"
        case .uploading(let sent, let total):
            return "正在发送 \(sent / 1024) / \(total / 1024) KB（\(Int(Double(sent) / Double(total) * 100))%）"
        case .committing:
            return "校验 SHA-256 并提交…"
        case .rebooting:
            return "设备重启中，稍后自动重连…"
        case .done:
            return "更新完成，设备已重启。"
        case .failed(let message):
            return message
        }
    }

    private var actions: some View {
        HStack(spacing: 8) {
            Button(action: reconnect) {
                Label("重新连接", systemImage: "arrow.clockwise")
                    .padding(.vertical, 4)
                    .contentShape(Rectangle())
            }
            .disabled(!status.canReconnect)
            .opacity(status.canReconnect ? 1 : 0.45)
            Button(action: calibrate) {
                Label("CO₂ 校准", systemImage: "scope")
                    .padding(.vertical, 4)
                    .contentShape(Rectangle())
            }
            .disabled(!canCalibrate || status != .connected)
            .opacity(canCalibrate && status == .connected ? 1 : 0.45)
            .help(canCalibrate
                  ? "在室外新鲜空气中将 CO₂ 基准标定为 420 ppm，写入传感器永久生效。"
                  : "需要支持校准命令的新版固件。")
            Spacer(minLength: 0)
            Text("分级与指示灯一致")
                .font(.system(size: 10))
                .help("CO₂/PM2.5/TVOC 分级与检测器指示灯统一（含降档回差）；PM2.5 瞬时分档不是 AQI，TVOC 为 AB 显示刻度。")
            Spacer(minLength: 0)
            Button(action: quit) {
                Text("退出").padding(.vertical, 4).contentShape(Rectangle())
            }
            .keyboardShortcut("q", modifiers: .command)
        }
        .padding(.horizontal, 3)
        .font(.system(size: 11))
        .foregroundStyle(.secondary)
        .buttonStyle(.plain)
    }

    private var linkTitle: String {
        switch status {
        case .starting: "蓝牙初始化"
        case .scanning: "扫描中"
        case .connecting: "连接中"
        case .connected: "已连接"
        case .disconnected: "已断开"
        case .unauthorized: "蓝牙未授权"
        case .poweredOff: "蓝牙已关闭"
        case .unsupported: "不支持蓝牙"
        case .unavailable: "蓝牙不可用"
        }
    }

    private var linkTint: Color {
        switch status {
        case .connected: teal
        case .starting, .connecting, .scanning: blue
        default: amber
        }
    }

    private var dataSymbol: String {
        switch stream.availability {
        case .waiting: "dot.radiowaves.left.and.right"
        case .fresh: "clock"
        case .stale: "exclamationmark.circle.fill"
        }
    }

    private var dataTint: Color {
        switch stream.availability {
        case .waiting: blue
        case .fresh: teal
        case .stale: amber
        }
    }

    private var dataTitle: String {
        switch stream.availability {
        case .waiting: "等待采样"
        case .fresh: "实时采样"
        case .stale: "数据已过期"
        }
    }

    private var dataDetail: String {
        switch status {
        case .unauthorized: return "请在「系统设置 → 隐私与安全性 → 蓝牙」允许访问。"
        case .poweredOff: return "打开 Mac 的蓝牙后将自动扫描。"
        case .unsupported, .unavailable: return "此 Mac 的蓝牙当前不可用。"
        default: break
        }
        switch stream.availability {
        case .fresh:
            return "上次更新 \(stream.lastUpdated?.formatted(date: .omitted, time: .standard) ?? "—")"
        case .stale(.disconnected):
            return "连接已中断，正在尝试恢复。"
        case .stale(.timedOut):
            return "15 秒内未收到新的采样。"
        case .stale(.firmware):
            return "检测器报告当前快照过期。"
        case .waiting:
            return switch status {
            case .scanning: "请保持检测器通电并靠近 Mac。"
            case .disconnected: "正在等待自动重连。"
            case .connected, .connecting: "正在等待检测器发来第一帧。"
            default: "正在准备蓝牙连接。"
            }
        }
    }
}
