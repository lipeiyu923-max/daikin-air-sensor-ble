struct AirScale {
    enum Tone { case cool, good, caution, high, severe }

    struct Band {
        let start: Double
        let label: String
        let tone: Tone

        init(_ start: Double, _ label: String, _ tone: Tone) {
            self.start = start
            self.label = label
            self.tone = tone
        }
    }

    let bands: [Band]
    let upper: Double
    let guidance: String
    let hysteresis: Double

    init(bands: [Band], upper: Double, guidance: String, hysteresis: Double = 0) {
        self.bands = bands
        self.upper = upper
        self.guidance = guidance
        self.hysteresis = hysteresis
    }

    func band(for value: Double) -> Band {
        bands.last(where: { value >= $0.start }) ?? bands[0]
    }

    func position(for value: Double) -> Double {
        let lower = bands[0].start
        return min(max((value - lower) / (upper - lower), 0), 1)
    }

    static let temperature = AirScale(
        bands: [.init(-10, "偏冷", .cool), .init(20, "舒适", .good), .init(26, "偏热", .caution)], upper: 40,
        guidance: "20 至低于 26 °C 为本应用的舒适参考，体感还受季节、衣着和活动量影响。"
    )
    static let humidity = AirScale(
        bands: [.init(0, "偏干", .cool), .init(30, "适宜", .good), .init(50, "略湿", .caution), .init(60, "偏湿", .high)], upper: 100,
        guidance: "美国 EPA 建议室内相对湿度低于 60%，理想范围约 30–50%。"
    )
    static let co2 = AirScale(
        bands: [.init(400, "较低", .good), .init(1000, "留意通风", .caution), .init(1500, "建议通风", .high),
                .init(2000, "立即通风", .severe)], upper: 2500,
        guidance: "分级与检测器指示灯一致（1000/1500/2000 ppm，降档回差 50）。用于提示通风，不是健康限值。",
        hysteresis: 50
    )
    static let pm25 = AirScale(
        bands: [.init(0, "较低", .good), .init(50, "偏高", .caution), .init(75, "较高", .high),
                .init(150, "严重", .severe)], upper: 200,
        guidance: "分级与检测器指示灯一致（50/75/150 µg/m³，降档回差 5）。这是一帧瞬时值的参考分档，不是 AQI。",
        hysteresis: 5
    )
    static let tvoc = AirScale(
        bands: [.init(0, "信号低", .good), .init(1000, "信号中", .caution), .init(3000, "信号高", .high),
                .init(6000, "信号很高", .severe)], upper: 10000,
        guidance: "AB 显示刻度 min(ppb×3, 10000) µg/m³，分级与检测器指示灯一致（1000/3000/6000，降档回差 100）。不是健康限值。",
        hysteresis: 100
    )
}

struct AirGradeTracker {
    private var indices: [AirMetric: Int] = [:]

    mutating func bandIndex(for metric: AirMetric, value: Double) -> Int {
        let scale = metric.scale
        var current = indices[metric] ?? 0
        let target = scale.bands.lastIndex(where: { value >= $0.start }) ?? 0
        if target > current {
            current = target
        } else {
            while current > 0 && value <= scale.bands[current].start - scale.hysteresis {
                current -= 1
            }
        }
        indices[metric] = current
        return current
    }

    mutating func reset() { indices = [:] }
}
