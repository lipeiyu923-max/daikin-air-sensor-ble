import CryptoKit
import Foundation

enum AirOTA {
    static let maxImageSize = 1_572_864

    static func beginPayload(size: UInt32, sha256: [UInt8]) -> Data {
        var data = Data([0x01])
        withUnsafeBytes(of: size.littleEndian) { data.append(contentsOf: $0) }
        data.append(contentsOf: sha256)
        return data
    }

    static func chunks(of image: Data, size: Int) -> [Data] {
        guard size > 0, !image.isEmpty else { return [] }
        return stride(from: 0, to: image.count, by: size).map { start in
            image[image.index(image.startIndex, offsetBy: start)..<image.index(image.startIndex, offsetBy: min(start + size, image.count))]
        }
    }

    static func digest(of image: Data) -> [UInt8] {
        Array(SHA256.hash(data: image))
    }

    struct Status: Equatable {
        let state: UInt8
        let received: UInt32
        let error: UInt8
    }

    static func parseStatus(_ data: Data) -> Status? {
        guard data.count == 8 else { return nil }
        let bytes = Array(data)
        let received = UInt32(bytes[1]) | (UInt32(bytes[2]) << 8) | (UInt32(bytes[3]) << 16) | (UInt32(bytes[4]) << 24)
        return Status(state: bytes[0], received: received, error: bytes[5])
    }
}