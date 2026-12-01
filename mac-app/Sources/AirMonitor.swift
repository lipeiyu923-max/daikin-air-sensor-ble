import AppKit
import Combine
import CoreBluetooth
import OSLog

@MainActor
final class AirMonitor: NSObject, ObservableObject, @preconcurrency CBCentralManagerDelegate, @preconcurrency CBPeripheralDelegate {
    @Published private(set) var status: ConnectionStatus = .starting
    @Published private(set) var stream = SampleStream()
    @Published private(set) var grades: [AirMetric: Int] = [:]
    @Published private(set) var canCalibrate = false
    @Published private(set) var otaAvailable = false

    private let serviceID = CBUUID(string: "C5966BB3-BB86-4E35-8CA1-81FF173F2213")
    private let readingID = CBUUID(string: "C5966BB4-BB86-4E35-8CA1-81FF173F2213")
    private let controlID = CBUUID(string: "C5966BB6-BB86-4E35-8CA1-81FF173F2213")
    private let otaControlID = CBUUID(string: "C5966BB7-BB86-4E35-8CA1-81FF173F2213")
    private let otaDataID = CBUUID(string: "C5966BB8-BB86-4E35-8CA1-81FF173F2213")
    private let otaStatusID = CBUUID(string: "C5966BB9-BB86-4E35-8CA1-81FF173F2213")
    private let logger = Logger(subsystem: "local.daikin.air-monitor", category: "Bluetooth")
    private var central: CBCentralManager!
    private var peripheral: CBPeripheral?
    private var characteristic: CBCharacteristic?
    private var controlCharacteristic: CBCharacteristic?
    private var otaControl: CBCharacteristic?
    private var otaData: CBCharacteristic?
    private var otaStatus: CBCharacteristic?
    private var writeWaiters: [CBUUID: (id: UInt64, continuation: CheckedContinuation<Void, any Error>)] = [:]
    private var writeSequence: UInt64 = 0
    private var gradeTracker = AirGradeTracker()
    private var sessionActive = false
    private var cancelling = false
    private var initialReadPending = false
    private var backoff = ReconnectBackoff()
    private var retryTask: Task<Void, Never>?
    private var setupTask: Task<Void, Never>?
    private var expiryTask: Task<Void, Never>?

    override init() {
        super.init()
        central = CBCentralManager(delegate: self, queue: .main, options: [CBCentralManagerOptionShowPowerAlertKey: false])
        NSWorkspace.shared.notificationCenter.addObserver(
            self, selector: #selector(didWake(_:)), name: NSWorkspace.didWakeNotification, object: nil
        )
    }

    @objc private func didWake(_ notification: Notification) {
        reconnect()
    }

    func reconnect() {
        guard central.state == .poweredOn else { return }
        retryTask?.cancel()
        retryTask = nil
        backoff.reset()
        if peripheral != nil {
            cancelAttempt()
        } else {
            if central.isScanning { central.stopScan() }
            startScan()
        }
    }

    private func startScan() {
        guard central.state == .poweredOn, peripheral == nil else { return }
        if !central.isScanning {
            central.scanForPeripherals(withServices: [serviceID])
            logger.notice("Scanning for Daikin Air")
        }
        status = .scanning
    }

    private func scheduleRetry() {
        guard central.state == .poweredOn, retryTask == nil else { return }
        let delay = backoff.next()
        retryTask = Task { [weak self] in
            do { try await Task.sleep(for: delay) } catch { return }
            self?.retryTask = nil
            self?.startScan()
        }
    }

    private func scheduleExpiry() {
        expiryTask?.cancel()
        expiryTask = nil
        guard let deadline = stream.expiresAt else { return }
        expiryTask = Task { [weak self] in
            do { try await ContinuousClock().sleep(until: deadline) } catch { return }
            self?.stream.expire(at: .now)
        }
    }

    private func closeSession() {
        expiryTask?.cancel()
        expiryTask = nil
        if sessionActive { stream.disconnect() }
        sessionActive = false
    }

    private func releasePeripheral() {
        setupTask?.cancel()
        setupTask = nil
        closeSession()
        peripheral?.delegate = nil
        peripheral = nil
        characteristic = nil
        controlCharacteristic = nil
        otaControl = nil
        otaData = nil
        otaStatus = nil
        canCalibrate = false
        otaAvailable = false
        for waiter in writeWaiters.values { waiter.continuation.resume(throwing: CancellationError()) }
        writeWaiters = [:]
        gradeTracker.reset()
        grades = [:]
        cancelling = false
        initialReadPending = false
    }

    private func cancelAttempt() {
        guard let peripheral, !cancelling else { return }
        cancelling = true
        setupTask?.cancel()
        closeSession()
        status = .disconnected
        central.cancelPeripheralConnection(peripheral)
    }

    private func endAttempt(_ device: CBPeripheral, error: Error?) {
        guard device === peripheral else { return }
        if let error {
            logger.notice("Link ended: \(error.localizedDescription, privacy: .public)")
        } else {
            logger.notice("Link ended")
        }
        releasePeripheral()
        if central.state == .poweredOn {
            status = .disconnected
            scheduleRetry()
        }
    }

    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        logger.notice("Bluetooth state: \(central.state.rawValue)")
        if central.state == .poweredOn {
            if retryTask == nil { startScan() }
            return
        }

        retryTask?.cancel()
        retryTask = nil
        releasePeripheral()
        backoff.reset()
        status = switch central.state {
        case .poweredOff: .poweredOff
        case .unauthorized: .unauthorized
        case .unsupported: .unsupported
        case .unknown, .resetting: .starting
        default: .unavailable
        }
    }

    func centralManager(_ central: CBCentralManager, didDiscover device: CBPeripheral,
                        advertisementData: [String: Any], rssi RSSI: NSNumber) {
        guard central.isScanning, peripheral == nil else { return }
        central.stopScan()
        peripheral = device
        device.delegate = self
        status = .connecting
        central.connect(device)
        setupTask = Task { [weak self] in
            do { try await Task.sleep(for: .seconds(12)) } catch { return }
            self?.logger.error("Connection, service discovery, or subscription timed out")
            self?.cancelAttempt()
        }
    }

    func centralManager(_ central: CBCentralManager, didConnect device: CBPeripheral) {
        guard device === peripheral, !cancelling else { return }
        sessionActive = true
        stream.connect(at: .now)
        scheduleExpiry()
        device.discoverServices([serviceID])
    }

    func centralManager(_ central: CBCentralManager, didFailToConnect device: CBPeripheral, error: Error?) {
        endAttempt(device, error: error)
    }

    func centralManager(_ central: CBCentralManager, didDisconnectPeripheral device: CBPeripheral, error: Error?) {
        endAttempt(device, error: error)
    }

    func peripheral(_ device: CBPeripheral, didDiscoverServices error: Error?) {
        guard device === peripheral, !cancelling else { return }
        guard error == nil, let service = device.services?.first(where: { $0.uuid == serviceID }) else {
            logger.error("Daikin GATT service discovery failed")
            cancelAttempt()
            return
        }
        device.discoverCharacteristics([readingID, controlID, otaControlID, otaDataID, otaStatusID], for: service)
    }

    func peripheral(_ device: CBPeripheral, didDiscoverCharacteristicsFor service: CBService, error: Error?) {
        guard device === peripheral, !cancelling, service.uuid == serviceID else { return }
        guard error == nil,
              let reading = service.characteristics?.first(where: { $0.uuid == readingID }),
              reading.properties.contains([.read, .notify]) else {
            logger.error("Daikin reading characteristic with Read and Notify was not found")
            cancelAttempt()
            return
        }
        if let control = service.characteristics?.first(where: { $0.uuid == controlID }),
           control.properties.contains(.write) {
            controlCharacteristic = control
            canCalibrate = true
        }
        if let control = service.characteristics?.first(where: { $0.uuid == otaControlID }),
           let data = service.characteristics?.first(where: { $0.uuid == otaDataID }),
           control.properties.contains(.write), data.properties.contains(.write) {
            otaControl = control
            otaData = data
            otaAvailable = true
            logger.notice("OTA characteristics discovered; firmware update available")
            if let status = service.characteristics?.first(where: { $0.uuid == otaStatusID }),
               status.properties.contains(.notify) {
                otaStatus = status
                device.setNotifyValue(true, for: status)
            }
        }
        characteristic = reading
        initialReadPending = true
        device.readValue(for: reading)
    }

    func peripheral(_ device: CBPeripheral, didUpdateNotificationStateFor reading: CBCharacteristic, error: Error?) {
        guard device === peripheral, !cancelling else { return }
        if reading === otaStatus {
            if error == nil, reading.isNotifying {
                logger.notice("OTA status notifications subscribed")
            } else {
                logger.error("OTA status subscription failed")
            }
            return
        }
        guard reading === characteristic else { return }
        guard error == nil, reading.isNotifying else {
            logger.error("Notify subscription failed")
            cancelAttempt()
            return
        }
        setupTask?.cancel()
        setupTask = nil
        status = .connected
        if case .fresh = stream.availability { backoff.reset() }
        logger.notice("Notify subscription active")
    }

    func peripheral(_ device: CBPeripheral, didUpdateValueFor reading: CBCharacteristic, error: Error?) {
        guard device === peripheral, !cancelling else { return }
        if reading === otaStatus {
            if let data = reading.value, let status = AirOTA.parseStatus(data) {
                logger.notice("OTA status: state \(status.state) received \(status.received) error \(status.error)")
            }
            return
        }
        guard reading === characteristic else { return }
        let source = initialReadPending ? "Read" : "Notify"
        if initialReadPending {
            initialReadPending = false
            device.setNotifyValue(true, for: reading)
        }
        guard error == nil, let data = reading.value, let sample = AirSample(data) else {
            logger.error("\(source, privacy: .public) did not contain a valid v2 frame")
            return
        }
        logger.info("\(source, privacy: .public) sequence \(sample.sequence, privacy: .public), stale: \(sample.firmwareStale, privacy: .public)")
        var next = stream
        next.receive(sample, at: .now, timestamp: .now)
        guard next != stream else { return }
        stream = next
        if case .fresh(let fresh) = stream.availability {
            for metric in AirMetric.allCases where metric.isGraded {
                if let value = metric.value(in: fresh) {
                    grades[metric] = gradeTracker.bandIndex(for: metric, value: value)
                } else {
                    grades[metric] = nil
                }
            }
        }
        scheduleExpiry()
        if status == .connected, case .fresh = stream.availability { backoff.reset() }
    }

    func calibrateCO2() {
        guard let peripheral, let controlCharacteristic, !cancelling else { return }
        logger.notice("Requesting CO₂ baseline calibration to 420 ppm")
        peripheral.writeValue(Data([0x01]), for: controlCharacteristic, type: .withResponse)
    }

    func peripheral(_ device: CBPeripheral, didWriteValueFor characteristic: CBCharacteristic, error: Error?) {
        guard device === peripheral else { return }
        if let waiter = writeWaiters.removeValue(forKey: characteristic.uuid) {
            if let error {
                waiter.continuation.resume(throwing: error)
            } else {
                waiter.continuation.resume()
            }
            return
        }
        guard characteristic === controlCharacteristic else { return }
        if let error {
            logger.error("CO₂ calibration write failed: \(error.localizedDescription, privacy: .public)")
        } else {
            logger.notice("CO₂ calibration command acknowledged by firmware")
        }
    }

    var otaMaxChunk: Int {
        peripheral?.maximumWriteValueLength(for: .withResponse) ?? 20
    }

    func otaBegin(_ payload: Data) async throws {
        guard let otaControl else { throw CancellationError() }
        try await otaWrite(payload, to: otaControl)
    }

    func otaChunk(_ payload: Data) async throws {
        guard let otaData else { throw CancellationError() }
        try await otaWrite(payload, to: otaData)
    }

    func otaCommit() async throws {
        guard let otaControl else { throw CancellationError() }
        try await otaWrite(Data([0x02]), to: otaControl)
    }

    func otaAbort() async {
        guard let otaControl else { return }
        try? await otaWrite(Data([0x03]), to: otaControl)
    }

    private func otaWrite(_ data: Data, to characteristic: CBCharacteristic) async throws {
        guard let peripheral, !cancelling else { throw CancellationError() }
        let uuid = characteristic.uuid
        writeSequence += 1
        let id = writeSequence
        try await withCheckedThrowingContinuation { (continuation: CheckedContinuation<Void, any Error>) in
            writeWaiters[uuid] = (id, continuation)
            peripheral.writeValue(data, for: characteristic, type: .withResponse)
            Task { [weak self] in
                try? await Task.sleep(for: .seconds(15))
                guard let self, let stale = self.writeWaiters[uuid], stale.id == id else { return }
                self.writeWaiters[uuid] = nil
                stale.continuation.resume(throwing: NSError(domain: "AirOTA", code: 2))
            }
        }
    }

    func peripheral(_ device: CBPeripheral, didModifyServices invalidatedServices: [CBService]) {
        guard device === peripheral, invalidatedServices.contains(where: { $0.uuid == serviceID }) else { return }
        cancelAttempt()
    }
}
