import AppKit
import Combine
import OSLog
import UserNotifications

enum NotificationAccess { case checking, notRequested, allowed, denied }

@MainActor
final class AirNotifications: NSObject, ObservableObject, UNUserNotificationCenterDelegate {
    @Published private(set) var access: NotificationAccess = .checking
    var openPanel: (() -> Void)?

    private let center = UNUserNotificationCenter.current()
    private let logger = Logger(subsystem: "local.daikin.air-monitor", category: "Notifications")
    private var tracker = AirWarningTracker()
    private var requestingPermission = false

    override init() {
        super.init()
        center.delegate = self
        refreshAccess()
    }

    func refreshAccess() {
        Task { await updateAccess() }
    }

    private func updateAccess() async {
        let status: UNAuthorizationStatus = await withCheckedContinuation { continuation in
            center.getNotificationSettings { @Sendable settings in
                continuation.resume(returning: settings.authorizationStatus)
            }
        }
        let next: NotificationAccess = switch status {
        case .notDetermined: .notRequested
        case .authorized, .provisional, .ephemeral: .allowed
        case .denied: .denied
        @unknown default: .denied
        }
        if next != access {
            tracker = AirWarningTracker()
            access = next
            logger.notice("Notification authorization: \(status.rawValue)")
        }
    }

    func requestAccess() {
        guard !requestingPermission else { return }
        requestingPermission = true
        center.requestAuthorization(options: [.alert, .sound]) { @Sendable [weak self] _, error in
            Task { @MainActor in
                guard let self else { return }
                if let error {
                    self.logger.error("Notification authorization request failed: \(error.localizedDescription, privacy: .public)")
                }
                await self.updateAccess()
                self.requestingPermission = false
            }
        }
    }

    func openSettings() {
        NSWorkspace.shared.open(URL(string: "x-apple.systempreferences:com.apple.Notifications-Settings.extension")!)
    }

    func consume(_ stream: SampleStream) {
        guard access == .allowed else { return }
        let warnings = tracker.consume(stream.availability, at: .now)
        guard !warnings.isEmpty else { return }
        post(title: "空气指标警告", subtitle: "读数已连续 \(AirWarningTracker.delaySeconds) 秒达到应用警戒线",
             body: warnings.map(\.description).joined(separator: "\n"))
    }

    func sendTest() {
        guard access == .allowed else { return }
        post(title: "办公室空气检测", subtitle: "测试通知", body: "通知已可用。这条消息不代表当前读数异常。")
    }

    private func post(title: String, subtitle: String, body: String) {
        let content = UNMutableNotificationContent()
        content.title = title
        content.subtitle = subtitle
        content.body = body
        content.sound = .default
        content.threadIdentifier = "daikin-air-alerts"
        let request = UNNotificationRequest(identifier: UUID().uuidString, content: content, trigger: nil)
        center.add(request) { @Sendable [weak self] error in
            Task { @MainActor in
                guard let self else { return }
                if let error {
                    self.logger.error("Local notification failed: \(error.localizedDescription, privacy: .public)")
                    await self.updateAccess()
                } else {
                    self.logger.notice("Local notification submitted")
                }
            }
        }
    }

    nonisolated func userNotificationCenter(_ center: UNUserNotificationCenter,
                                            willPresent notification: UNNotification) async -> UNNotificationPresentationOptions {
        [.banner, .list, .sound]
    }

    nonisolated func userNotificationCenter(_ center: UNUserNotificationCenter,
                                            didReceive response: UNNotificationResponse) async {
        await MainActor.run { openPanel?() }
    }
}
