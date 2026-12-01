import Foundation

enum SensorReading<Value: Equatable>: Equatable {
    case value(Value)
    case warmingUp
    case measuring
    case unavailable
}

struct AirSample: Equatable {
    let sequence: UInt16
    let firmwareStale: Bool
    let temperature: SensorReading<Int16>
    let humidity: SensorReading<UInt8>
    let co2: SensorReading<UInt16>
    let pm25: SensorReading<UInt16>
    let tvoc: SensorReading<UInt16>

    init?(_ data: Data) {
        guard data.count == 14 else { return nil }
        let bytes = Array(data)
        guard bytes[0] == 2 else { return nil }
        let flags = bytes[1]
        func word(_ offset: Int) -> UInt16 {
            UInt16(bytes[offset]) | (UInt16(bytes[offset + 1]) << 8)
        }
        func reading<T: Equatable>(
            _ value: T, valid mask: UInt8, or alternative: SensorReading<T> = .unavailable
        ) -> SensorReading<T> {
            if flags & 0x20 != 0 { return .unavailable }
            return flags & mask != 0 ? .value(value) : alternative
        }

        sequence = word(2)
        firmwareStale = flags & 0x20 != 0
        temperature = reading(Int16(bitPattern: word(8)), valid: 0x01)
        humidity = reading(bytes[10], valid: 0x01)
        co2 = reading(word(4), valid: 0x02, or: flags & 0x10 != 0 ? .warmingUp : .unavailable)
        pm25 = reading(word(6), valid: 0x04, or: flags & 0x08 != 0 ? .measuring : .unavailable)
        tvoc = reading(word(12), valid: 0x40, or: flags & 0x80 != 0 ? .warmingUp : .unavailable)
    }
}

struct SampleStream: Equatable {
    static let freshnessWindow = Duration.seconds(15)

    enum StaleReason: Equatable {
        case disconnected, timedOut, firmware
    }

    enum Availability: Equatable {
        case waiting
        case fresh(AirSample)
        case stale(StaleReason)
    }

    private(set) var availability: Availability = .waiting
    private(set) var lastUpdated: Date?
    private(set) var expiresAt: ContinuousClock.Instant?
    private var sequence: UInt16?

    mutating func connect(at now: ContinuousClock.Instant) {
        sequence = nil
        expiresAt = now + Self.freshnessWindow
    }

    mutating func disconnect() {
        sequence = nil
        expiresAt = nil
        availability = .stale(.disconnected)
    }

    mutating func receive(_ sample: AirSample, at now: ContinuousClock.Instant, timestamp: Date) {
        if sample.firmwareStale {
            sequence = sample.sequence
            expiresAt = nil
            availability = .stale(.firmware)
        } else if sequence != sample.sequence {
            sequence = sample.sequence
            expiresAt = now + Self.freshnessWindow
            lastUpdated = timestamp
            availability = .fresh(sample)
        }
    }

    mutating func expire(at now: ContinuousClock.Instant) {
        guard let expiresAt, now >= expiresAt else { return }
        self.expiresAt = nil
        availability = .stale(.timedOut)
    }
}

struct ReconnectBackoff {
    private var delay = 1

    mutating func next() -> Duration {
        defer { delay = min(delay * 2, 30) }
        return .seconds(delay)
    }

    mutating func reset() {
        delay = 1
    }
}

enum ConnectionStatus: Equatable {
    case starting, scanning, connecting, connected, disconnected, unauthorized, poweredOff, unsupported, unavailable

    var canReconnect: Bool {
        switch self {
        case .scanning, .connecting, .connected, .disconnected: true
        default: false
        }
    }
}
