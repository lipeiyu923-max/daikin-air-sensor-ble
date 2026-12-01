import AppKit
import Combine
import OSLog
import SwiftUI
import UniformTypeIdentifiers

@MainActor
private final class AirAppDelegate: NSObject, NSApplicationDelegate {
    private let monitor = AirMonitor()
    private let notifications = AirNotifications()
    private let updater = AirFirmwareUpdater()
    private let popover = NSPopover()
    private let logger = Logger(subsystem: "local.daikin.air-monitor", category: "MenuBar")
    private var item: NSStatusItem?
    private var subscription: AnyCancellable?
    private var otaTestURL: URL?

    func applicationDidFinishLaunching(_ notification: Notification) {
        let item = NSStatusBar.system.statusItem(withLength: NSStatusItem.squareLength)
        self.item = item
        item.button?.target = self
        item.button?.action = #selector(togglePanel(_:))
        item.button?.imagePosition = .imageOnly

        let controller = NSHostingController(rootView: LiveAirPanel(monitor: monitor, notifications: notifications, updater: updater))
        controller.sizingOptions = [.preferredContentSize]
        popover.contentViewController = controller
        popover.behavior = .transient
        notifications.openPanel = { [weak self] in self?.showPanel() }

        subscription = monitor.$stream.sink { [weak self] stream in
            self?.updateStatusItem(for: stream)
            self?.notifications.consume(stream)
            self?.startOTATestIfReady()
        }

        // Launch-argument driven upload for end-to-end testing without UI automation.
        let arguments = CommandLine.arguments
        if let index = arguments.firstIndex(of: "--ota-upload"), index + 1 < arguments.count {
            otaTestURL = URL(fileURLWithPath: arguments[index + 1])
            logger.notice("OTA test upload armed: \(arguments[index + 1], privacy: .public)")
        }
    }

    private func startOTATestIfReady() {
        guard let url = otaTestURL, monitor.otaAvailable, !updater.isActive else { return }
        otaTestURL = nil
        Task { await updater.run(monitor: monitor, fileURL: url) }
    }

    func applicationShouldHandleReopen(_ sender: NSApplication, hasVisibleWindows flag: Bool) -> Bool {
        showPanel()
        return false
    }

    @objc private func togglePanel(_ sender: Any?) {
        if popover.isShown {
            popover.performClose(sender)
        } else {
            showPanel()
        }
    }

    private func showPanel() {
        guard let button = item?.button, button.window != nil,
              let controller = popover.contentViewController, !popover.isShown else { return }
        notifications.refreshAccess()
        popover.contentSize = controller.view.fittingSize
        popover.show(relativeTo: button.bounds, of: button, preferredEdge: .minY)
        controller.view.window?.makeKey()
        logger.notice("Menu panel presentation requested; shown: \(self.popover.isShown)")
    }

    private func updateStatusItem(for stream: SampleStream) {
        let symbol: String
        let detail: String
        switch stream.availability {
        case .fresh(let sample):
            let warning = AirMetric.allCases.contains { metric in
                if metric.isGraded {
                    return monitor.grades[metric].flatMap(metric.direction(forBand:)) != nil
                }
                return metric.value(in: sample).flatMap(metric.direction(for:)) != nil
            }
            symbol = warning ? "exclamationmark.triangle" : "leaf.fill"
            detail = AirMetric.co2.value(in: sample).map { "CO₂ \(AirMetric.co2.format($0)) ppm" } ?? "正在采样"
        case .stale:
            symbol = "exclamationmark.circle"
            detail = "数据已过期"
        case .waiting:
            symbol = "leaf"
            detail = "等待采样"
        }
        let title = "办公室空气检测 · \(detail)"
        let image = NSImage(systemSymbolName: symbol, accessibilityDescription: title)
        image?.isTemplate = true
        item?.button?.image = image
        item?.button?.toolTip = title
        item?.button?.setAccessibilityLabel(title)
    }
}

private struct LiveAirPanel: View {
    @ObservedObject var monitor: AirMonitor
    @ObservedObject var notifications: AirNotifications
    @ObservedObject var updater: AirFirmwareUpdater

    var body: some View {
        AirPanel(status: monitor.status, stream: monitor.stream, grades: monitor.grades,
                 canCalibrate: monitor.canCalibrate, calibrate: confirmCalibration,
                 otaAvailable: monitor.otaAvailable, firmwarePhase: updater.phase,
                 chooseFirmware: chooseFirmware, cancelFirmware: updater.cancel,
                 notificationAccess: notifications.access,
                 notificationAction: notificationAction, reconnect: monitor.reconnect) {
            NSApplication.shared.terminate(nil)
        }
    }

    private func chooseFirmware() {
        let picker = NSOpenPanel()
        picker.title = "选择固件镜像"
        picker.allowedContentTypes = [UTType(filenameExtension: "bin") ?? .data]
        picker.allowsOtherFileTypes = true
        picker.allowsMultipleSelection = false
        NSApp.activate(ignoringOtherApps: true)
        guard picker.runModal() == .OK, let url = picker.url else { return }
        let alert = NSAlert()
        alert.messageText = "确认更新固件？"
        alert.informativeText = "将把 \(url.lastPathComponent) 经蓝牙写入检测器，校验通过后自动重启生效。更新期间请保持检测器通电、不要远离 Mac。"
        alert.alertStyle = .warning
        alert.addButton(withTitle: "开始更新")
        alert.addButton(withTitle: "取消")
        guard alert.runModal() == .alertFirstButtonReturn else { return }
        Task { await updater.run(monitor: monitor, fileURL: url) }
    }

    private func confirmCalibration() {
        let alert = NSAlert()
        alert.messageText = "CO₂ 校准"
        alert.informativeText = "请先把检测器放到室外新鲜空气中，等待约 3 分钟读数稳定后再继续。校准会把当前浓度标定为 420 ppm，写入传感器并永久生效。确认现在开始？"
        alert.alertStyle = .warning
        alert.addButton(withTitle: "开始校准")
        alert.addButton(withTitle: "取消")
        NSApp.activate(ignoringOtherApps: true)
        if alert.runModal() == .alertFirstButtonReturn {
            monitor.calibrateCO2()
        }
    }

    private func notificationAction() {
        switch notifications.access {
        case .checking: break
        case .notRequested: notifications.requestAccess()
        case .allowed: notifications.sendTest()
        case .denied: notifications.openSettings()
        }
    }
}

@main
struct DaikinAirApp {
    @MainActor static func main() {
        let app = NSApplication.shared
        let delegate = AirAppDelegate()
        app.delegate = delegate
        withExtendedLifetime(delegate) { app.run() }
    }
}
