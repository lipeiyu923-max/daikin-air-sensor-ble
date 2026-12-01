import CoreBluetooth
import Foundation
import OSLog

@MainActor
final class AirFirmwareUpdater: ObservableObject {
    enum Phase: Equatable {
        case idle
        case uploading(sent: Int, total: Int)
        case committing
        case rebooting
        case done
        case failed(String)
    }

    @Published private(set) var phase: Phase = .idle
    private var cancelled = false
    private let logger = Logger(subsystem: "local.daikin.air-monitor", category: "FirmwareUpdate")

    var isActive: Bool {
        switch phase {
        case .uploading, .committing, .rebooting: true
        default: false
        }
    }

    func cancel() { cancelled = true }

    func run(monitor: AirMonitor, fileURL: URL) async {
        guard !isActive else { return }
        cancelled = false
        do {
            let image = try Data(contentsOf: fileURL)
            guard !image.isEmpty, image.count <= AirOTA.maxImageSize else {
                throw NSError(domain: "AirOTA", code: 1, userInfo: [NSLocalizedDescriptionKey: "固件文件大小非法（需 1 B – 1.5 MB）"])
            }
            let total = image.count
            phase = .uploading(sent: 0, total: total)
            logger.notice("OTA begin: \(total) bytes from \(fileURL.lastPathComponent, privacy: .public)")
            try await monitor.otaBegin(AirOTA.beginPayload(size: UInt32(total), sha256: AirOTA.digest(of: image)))
            // 256 B matches the firmware's internal flash-write segment size; MTU negotiation usually caps below this.
            let chunkSize = max(20, min(monitor.otaMaxChunk, 256))
            var sent = 0
            for chunk in AirOTA.chunks(of: image, size: chunkSize) {
                if cancelled {
                    await monitor.otaAbort()
                    phase = .idle
                    logger.notice("OTA cancelled by user")
                    return
                }
                try await monitor.otaChunk(chunk)
                sent += chunk.count
                phase = .uploading(sent: sent, total: total)
            }
            phase = .committing
            try await monitor.otaCommit()
            logger.notice("OTA committed; device will reboot")
            phase = .rebooting
            try? await Task.sleep(for: .seconds(3))
            phase = .done
        } catch {
            if cancelled {
                phase = .idle
            } else {
                let message = Self.message(for: error)
                logger.error("OTA failed: \(message, privacy: .public)")
                phase = .failed(message)
            }
        }
    }

    private static func message(for error: any Error) -> String {
        let ns = error as NSError
        if ns.domain == CBATTErrorDomain {
            switch ns.code {
            case 0x06: return "设备拒绝：会话忙、预热中或参数非法"
            case 0x0D: return "命令格式被设备拒绝"
            case 0x0E: return "设备端校验或写入失败（SHA/大小不符或 flash 错误）"
            default: return "蓝牙写入错误（ATT \(ns.code)）"
            }
        }
        if error is CancellationError { return "连接中断，更新已中止" }
        if ns.domain == "AirOTA", ns.code == 2 { return "设备响应超时" }
        return ns.localizedDescription
    }
}