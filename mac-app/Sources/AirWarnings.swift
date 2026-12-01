import Foundation

enum AirMetric: CaseIterable, Hashable {
    case co2, temperature, humidity, pm25, tvoc

    var title: String {
        switch self {
        case .co2: "CO₂"
        case .temperature: "温度"
        case .humidity: "相对湿度"
        case .pm25: "PM2.5"
        case .tvoc: "TVOC"
        }
    }

    var unit: String {
        switch self {
        case .co2: "ppm"
        case .temperature: "°C"
        case .humidity: "% RH"
        case .pm25: "µg/m³"
        case .tvoc: "µg/m³"
        }
    }

    var scale: AirScale {
        switch self {
        case .co2: .co2
        case .temperature: .temperature
        case .humidity: .humidity
        case .pm25: .pm25
        case .tvoc: .tvoc
        }
    }

    var isGraded: Bool { self != .temperature && self != .humidity }

    private var limits: (low: Double?, high: Double) {
        switch self {
        case .co2: (nil, 1500)
        case .temperature: (10, 32)
        case .humidity: (20, 75)
        case .pm25: (nil, 75)
        case .tvoc: (nil, 3000)
        }
    }

    var warningRange: String {
        let high = "≥\(Int(limits.high))"
        let range = limits.low.map { "≤\(Int($0)) 或 \(high)" } ?? high
        return "\(title) \(range) \(unit)"
    }

    func direction(for value: Double) -> WarningDirection? {
        guard !isGraded else { return nil }
        if let low = limits.low, value <= low { return .low }
        return value >= limits.high ? .high : nil
    }

    func direction(forBand index: Int) -> WarningDirection? {
        index >= 2 ? .high : nil
    }

    func warningTitle(for direction: WarningDirection) -> String {
        switch self {
        case .co2: "需通风"
        case .temperature: direction == .low ? "过冷" : "过热"
        case .humidity: direction == .low ? "过干" : "过湿"
        case .pm25: "明显偏高"
        case .tvoc: "信号很高"
        }
    }

    func value<T: BinaryInteger>(from reading: SensorReading<T>?) -> Double? {
        guard case .value(let raw) = reading else { return nil }
        switch self {
        case .temperature: return Double(raw) / 10
        case .tvoc: return min(Double(raw) * 3, 10000)
        default: return Double(raw)
        }
    }

    func value(in sample: AirSample) -> Double? {
        switch self {
        case .co2: value(from: sample.co2)
        case .temperature: value(from: sample.temperature)
        case .humidity: value(from: sample.humidity)
        case .pm25: value(from: sample.pm25)
        case .tvoc: value(from: sample.tvoc)
        }
    }

    func format(_ value: Double) -> String {
        value.formatted(.number.precision(.fractionLength(self == .temperature ? 1 : 0)))
    }
}

enum WarningDirection: Hashable { case low, high }

struct AirWarning: Equatable {
    let metric: AirMetric
    let value: Double
    let direction: WarningDirection

    var description: String {
        "\(metric.title) \(metric.format(value)) \(metric.unit) · \(metric.warningTitle(for: direction))"
    }
}

struct AirWarningTracker {
    static let delaySeconds = 30

    private struct Run {
        let direction: WarningDirection?
        let since: ContinuousClock.Instant
    }

    private struct Episode {
        var run: Run?
        var reported: Set<WarningDirection> = []
    }

    private var episodes: [AirMetric: Episode] = [:]
    private var grades = AirGradeTracker()
    private var lastSequence: UInt16?
    private var lastSample: ContinuousClock.Instant?

    mutating func consume(_ availability: SampleStream.Availability, at now: ContinuousClock.Instant) -> [AirWarning] {
        guard case .fresh(let sample) = availability else {
            pause()
            return []
        }
        if let lastSample, now - lastSample >= SampleStream.freshnessWindow {
            pause()
        }
        guard lastSequence != sample.sequence else { return [] }
        lastSequence = sample.sequence
        lastSample = now
        var warnings: [AirWarning] = []
        for metric in AirMetric.allCases {
            var episode = episodes[metric, default: Episode()]
            if let value = metric.value(in: sample) {
                let direction = metric.isGraded
                    ? metric.direction(forBand: grades.bandIndex(for: metric, value: value))
                    : metric.direction(for: value)
                if let run = episode.run, run.direction == direction {
                    if now - run.since >= .seconds(Self.delaySeconds) {
                        if let direction {
                            if episode.reported.insert(direction).inserted {
                                warnings.append(AirWarning(metric: metric, value: value, direction: direction))
                            }
                        } else {
                            episode.reported.removeAll()
                        }
                    }
                } else {
                    episode.run = Run(direction: direction, since: now)
                }
            } else {
                episode.run = nil
            }
            episodes[metric] = episode
        }
        return warnings
    }

    private mutating func pause() {
        lastSequence = nil
        lastSample = nil
        grades.reset()
        for metric in AirMetric.allCases { episodes[metric]?.run = nil }
    }
}
