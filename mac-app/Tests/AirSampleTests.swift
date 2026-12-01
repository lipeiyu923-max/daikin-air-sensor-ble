import Foundation

@main
struct AirSampleTests {
    static func main() {
        let valid = Data([0x02, 0x47, 0x2a, 0, 0x20, 0x03, 0, 0, 0xe7, 0, 0x39, 0, 0x04, 0x01])
        let warmup = Data([0x02, 0x99, 0x2b, 0, 0, 0, 0, 0, 0xce, 0xff, 0x2d, 0, 0, 0])
        let stale = Data([0x02, 0x20, 0x2b, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
        let sample = AirSample(valid)!
        let warming = AirSample(warmup)!
        let expired = AirSample(stale)!
        let now = ContinuousClock.now
        let timestamp = Date(timeIntervalSince1970: 1_700_000_000)

        precondition(sample.sequence == 42 && sample.co2 == .value(800) && sample.pm25 == .value(0))
        precondition(sample.temperature == .value(231) && sample.humidity == .value(57) && sample.tvoc == .value(260))
        precondition(warming.temperature == .value(-50) && warming.humidity == .value(45))
        precondition(warming.co2 == .warmingUp && warming.tvoc == .warmingUp && warming.pm25 == .measuring)
        precondition(expired.firmwareStale && expired.sequence == 43)
        precondition(AirSample(valid.dropLast()) == nil && AirSample(valid + Data([0])) == nil)
        precondition(AirSample(Data([1]) + valid.dropFirst()) == nil)
        let sliced = (Data([9]) + valid).dropFirst()
        precondition(sliced.startIndex == 1 && AirSample(sliced) == sample)

        var noFlags = valid
        noFlags[1] = 0
        let unavailable = AirSample(noFlags)!
        precondition(unavailable.temperature == .unavailable && unavailable.humidity == .unavailable)
        precondition(unavailable.co2 == .unavailable && unavailable.pm25 == .unavailable && unavailable.tvoc == .unavailable)
        var withStaleValues = valid
        withStaleValues[1] |= 0x20
        let masked = AirSample(withStaleValues)!
        precondition(masked.temperature == .unavailable && masked.humidity == .unavailable)
        precondition(masked.co2 == .unavailable && masked.pm25 == .unavailable && masked.tvoc == .unavailable)
        var zeroTVOC = valid
        zeroTVOC[12] = 0
        zeroTVOC[13] = 0
        precondition(AirSample(zeroTVOC)?.tvoc == .value(0))

        var stream = SampleStream()
        stream.connect(at: now)
        stream.expire(at: now + .seconds(14))
        precondition(stream.availability == .waiting)
        stream.expire(at: now + .seconds(15))
        precondition(stream.availability == .stale(.timedOut))
        stream.receive(sample, at: now + .seconds(16), timestamp: timestamp)
        precondition(stream.availability == .fresh(sample) && stream.lastUpdated == timestamp)
        stream.receive(sample, at: now + .seconds(27), timestamp: timestamp + 11)
        precondition(stream.expiresAt == now + .seconds(31) && stream.lastUpdated == timestamp)
        stream.expire(at: now + .milliseconds(30_999))
        precondition(stream.availability == .fresh(sample))
        stream.expire(at: now + .seconds(31))
        precondition(stream.availability == .stale(.timedOut))
        stream.receive(sample, at: now + .seconds(32), timestamp: timestamp + 16)
        precondition(stream.availability == .stale(.timedOut))
        stream.receive(warming, at: now + .seconds(33), timestamp: timestamp + 17)
        precondition(stream.availability == .fresh(warming))
        stream.receive(expired, at: now + .seconds(34), timestamp: timestamp + 18)
        precondition(stream.availability == .stale(.firmware) && stream.lastUpdated == timestamp + 17)
        stream.receive(warming, at: now + .seconds(35), timestamp: timestamp + 19)
        precondition(stream.availability == .stale(.firmware))
        stream.disconnect()
        precondition(stream.availability == .stale(.disconnected) && stream.expiresAt == nil)
        stream.connect(at: now + .seconds(40))
        precondition(stream.availability == .stale(.disconnected))
        stream.receive(warming, at: now + .seconds(41), timestamp: timestamp + 25)
        precondition(stream.availability == .fresh(warming))

        var wrap = valid
        wrap[2] = 255
        wrap[3] = 255
        stream.receive(AirSample(wrap)!, at: now + .seconds(45), timestamp: timestamp + 29)
        wrap[2] = 0
        wrap[3] = 0
        let wrapped = AirSample(wrap)!
        stream.receive(wrapped, at: now + .seconds(50), timestamp: timestamp + 34)
        precondition(wrapped.sequence == 0 && stream.availability == .fresh(wrapped))

        var backoff = ReconnectBackoff()
        precondition((0..<8).map { _ in backoff.next() } == [1, 2, 4, 8, 16, 30, 30, 30].map { .seconds($0) })
        backoff.reset()
        precondition(backoff.next() == .seconds(1))
        let cases: [(AirScale, [Double], [String])] = [
            (.temperature, [-20, 19.9, 20, 25.9, 26], ["偏冷", "偏冷", "舒适", "舒适", "偏热"]),
            (.humidity, [29, 30, 49, 50, 59, 60], ["偏干", "适宜", "适宜", "略湿", "略湿", "偏湿"]),
            (.co2, [399, 999, 1000, 1499, 1500, 1999, 2000, 6000],
             ["较低", "较低", "留意通风", "留意通风", "建议通风", "建议通风", "立即通风", "立即通风"]),
            (.pm25, [0, 49, 50, 74, 75, 149, 150], ["较低", "较低", "偏高", "偏高", "较高", "较高", "严重"]),
            (.tvoc, [0, 999, 1000, 2999, 3000, 5999, 6000],
             ["信号低", "信号低", "信号中", "信号中", "信号高", "信号高", "信号很高"])
        ]
        for (scale, values, expected) in cases {
            precondition(values.map { scale.band(for: $0).label } == expected)
            let lower = scale.bands[0].start
            precondition(scale.position(for: lower - 1) == 0 && scale.position(for: scale.upper + 1) == 1)
            precondition(scale.position(for: (lower + scale.upper) / 2) == 0.5)
            let positions = (scale.bands.map(\.start) + [scale.upper]).map(scale.position(for:))
            precondition(zip(positions, positions.dropFirst()).allSatisfy { $0 < $1 })
        }
        testWarnings(at: now)
        testGrading()
        testOTA()
        print("Passed: BLE v2 fixtures, freshness, reconnect, unified scales, hysteresis, warning thresholds, freshness guards, deduplication and OTA protocol.")
    }

    private static func testOTA() {
        let sha = (0..<32).map { UInt8($0) }
        let begin = AirOTA.beginPayload(size: 480_016, sha256: sha)
        precondition(begin.count == 37 && begin[0] == 0x01)
        precondition(Array(begin[1..<5]) == [0x10, 0x53, 0x07, 0x00])
        precondition(Array(begin[5..<37]) == sha)

        let image = Data((0..<1000).map { UInt8($0 % 251) })
        let chunks = AirOTA.chunks(of: image, size: 512)
        precondition(chunks.map(\.count) == [512, 488])
        precondition(chunks.reduce(Data(), +) == image)
        precondition(AirOTA.chunks(of: Data(), size: 512).isEmpty)
        precondition(AirOTA.chunks(of: image, size: 0).isEmpty)
        precondition(AirOTA.chunks(of: image, size: 1000).count == 1)

        precondition(AirOTA.digest(of: Data("abc".utf8)).map { String(format: "%02x", $0) }.joined()
                     == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad")

        let status = AirOTA.parseStatus(Data([1, 0x00, 0x40, 0x00, 0x00, 0, 0, 0]))
        precondition(status == AirOTA.Status(state: 1, received: 16384, error: 0))
        precondition(AirOTA.parseStatus(Data([0])) == nil)
        precondition(AirOTA.maxImageSize == 1_572_864)
    }

    private static func testGrading() {
        precondition(AirMetric.tvoc.value(from: SensorReading<UInt16>.value(260)) == 780)
        precondition(AirMetric.tvoc.value(from: SensorReading<UInt16>.value(4000)) == 10000)
        precondition(AirMetric.tvoc.unit == "µg/m³")

        var grades = AirGradeTracker()
        precondition(grades.bandIndex(for: .co2, value: 1000) == 1)
        precondition(grades.bandIndex(for: .co2, value: 960) == 1)
        precondition(grades.bandIndex(for: .co2, value: 950) == 0)
        precondition(grades.bandIndex(for: .co2, value: 2000) == 3)
        precondition(grades.bandIndex(for: .co2, value: 900) == 0)
        precondition(grades.bandIndex(for: .co2, value: 1500) == 2)
        precondition(grades.bandIndex(for: .co2, value: 1450) == 1)
        precondition(grades.bandIndex(for: .pm25, value: 75) == 2)
        precondition(grades.bandIndex(for: .pm25, value: 71) == 2)
        precondition(grades.bandIndex(for: .pm25, value: 70) == 1)
        precondition(grades.bandIndex(for: .pm25, value: 46) == 1)
        precondition(grades.bandIndex(for: .pm25, value: 45) == 0)
        precondition(grades.bandIndex(for: .tvoc, value: 3000) == 2)
        precondition(grades.bandIndex(for: .tvoc, value: 2950) == 2)
        precondition(grades.bandIndex(for: .tvoc, value: 2900) == 1)
        precondition(grades.bandIndex(for: .tvoc, value: 900) == 0)
        grades.reset()
        precondition(grades.bandIndex(for: .co2, value: 960) == 0)
        precondition(AirMetric.co2.direction(forBand: 1) == nil && AirMetric.co2.direction(forBand: 2) == .high)
        precondition(AirMetric.co2.direction(for: 2000) == nil)
    }

    private static func testWarnings(at now: ContinuousClock.Instant) {
        func frame(_ sequence: Int, high: Bool = false, flags: UInt8 = 0x47) -> SampleStream.Availability {
            let co2: UInt16 = high ? 1500 : 800
            let tvoc: UInt16 = high ? 1000 : 0
            let temp: UInt16 = high ? 100 : 230
            let bytes: [UInt8] = [
                2, flags, UInt8(sequence), 0, UInt8(truncatingIfNeeded: co2), UInt8(co2 >> 8),
                high ? 75 : 0, 0, UInt8(truncatingIfNeeded: temp), UInt8(temp >> 8),
                high ? 75 : 40, 0, UInt8(truncatingIfNeeded: tvoc), UInt8(tvoc >> 8)
            ]
            return .fresh(AirSample(Data(bytes))!)
        }

        precondition(AirMetric.temperature.direction(for: 10) == .low && AirMetric.temperature.direction(for: 32) == .high)
        precondition(AirMetric.temperature.direction(for: 10.1) == nil && AirMetric.temperature.direction(for: 31.9) == nil)
        precondition(AirMetric.humidity.direction(for: 20) == .low && AirMetric.humidity.direction(for: 75) == .high)
        precondition(AirMetric.humidity.direction(for: 21) == nil && AirMetric.humidity.direction(for: 74) == nil)

        var tracker = AirWarningTracker()
        for time in stride(from: 0, to: 30, by: 5) {
            precondition(tracker.consume(frame(time, high: true), at: now + .seconds(time)).isEmpty)
        }
        precondition(tracker.consume(frame(25, high: true), at: now + .seconds(30)).isEmpty)
        let warnings = tracker.consume(frame(30, high: true), at: now + .seconds(30))
        precondition(warnings.map(\.metric) == AirMetric.allCases)
        precondition(warnings.map(\.direction) == [.high, .low, .high, .high, .high])
        precondition(warnings.map(\.value) == [1500, 10, 75, 75, 3000])
        precondition(tracker.consume(.stale(.disconnected), at: now + .seconds(31)).isEmpty)
        for time in stride(from: 35, through: 65, by: 5) {
            precondition(tracker.consume(frame(time, high: true), at: now + .seconds(time)).isEmpty)
        }
        for time in stride(from: 70, through: 100, by: 5) {
            precondition(tracker.consume(frame(time), at: now + .seconds(time)).isEmpty)
        }
        for time in stride(from: 105, to: 135, by: 5) {
            precondition(tracker.consume(frame(time, high: true), at: now + .seconds(time)).isEmpty)
        }
        precondition(tracker.consume(frame(135, high: true), at: now + .seconds(135)) == warnings)

        tracker = AirWarningTracker()
        for time in [0, 5, 10, 30, 35, 40] {
            precondition(tracker.consume(frame(time, high: true), at: now + .seconds(time)).isEmpty)
        }
        precondition(tracker.consume(frame(45, high: true, flags: 0x98), at: now + .seconds(45)).isEmpty)
        for time in stride(from: 50, to: 80, by: 5) {
            precondition(tracker.consume(frame(time, high: true), at: now + .seconds(time)).isEmpty)
        }
        precondition(tracker.consume(frame(80, high: true), at: now + .seconds(80)) == warnings)
    }
}
