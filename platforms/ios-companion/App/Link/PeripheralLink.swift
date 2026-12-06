import CoreBluetooth
import Foundation
import MotoNavigationCore

/// CoreBluetooth central for the round display, reduced from the MOTO GPS
/// app's `ESP32BLECentral` to the pieces the sensor app needs: encrypted v1
/// session handshake, heartbeats, paced writes, state restoration and the
/// bounded reconnect/backoff loop. Only idle sensor frames are sent.
///
/// The byte format lives in shared/ble_protocol through
/// MotoSensorProtocolCodec; nothing here knows a payload layout.
@MainActor
final class PeripheralLink: NSObject {
    private static let serviceUUID = CBUUID(string: MotoSensorProtocolCodec.serviceUUIDString())
    private static let phoneToDeviceUUID = CBUUID(string: MotoSensorProtocolCodec.phoneToDeviceUUIDString())
    private static let deviceToPhoneUUID = CBUUID(string: MotoSensorProtocolCodec.deviceToPhoneUUIDString())

    var onConnectionChange: ((PeripheralConnection) -> Void)?
    /// The round screen reports the page the rider selected (BOOT key or
    /// swipe) as a DeviceCommand. Page numbers follow the shared protocol:
    /// 0 navigation, 1 speed/weather, 2 compass, 3 music.
    var onDevicePageChange: ((UInt8) -> Void)?
    /// RSSI of the round display in dBm, reported after each `refreshRssi()`.
    var onRssi: ((Int) -> Void)?

    private(set) var connection = PeripheralConnection.idle {
        didSet { if connection != oldValue { onConnectionChange?(connection) } }
    }

    private func trace(_ message: @autoclosure () -> String) {
        #if DEBUG
        print("[PeripheralLink] \(message())")
        #endif
    }

    private static let restorationID = "org.example.peripheraldataflow.central"
    private static let knownPeripheralKey = "PeripheralDataFlow.KnownPeripheralIdentifier"
    private static let writeWithoutResponsePacingMs: UInt64 = 15

    private lazy var central = CBCentralManager(
        delegate: self,
        queue: .main,
        options: [CBCentralManagerOptionRestoreIdentifierKey: Self.restorationID]
    )
    private var peripheral: CBPeripheral?
    private var phoneToDeviceCharacteristic: CBCharacteristic?
    private var deviceToPhoneCharacteristic: CBCharacteristic?
    private var codec: MotoSensorProtocolCodec?
    private var handshake: BLEHandshakeGate?
    private var shouldMaintainConnection = false
    private var protocolReady = false
    private var transportTeardown = BLETransportTeardown()
    private var transportTeardownInProgress: Bool { transportTeardown.isWaiting }
    private var transportTeardownTask: Task<Void, Never>?
    private var requiresFreshDiscovery = false
    private var allowsStateRestoration = true
    private var reconnectAttempt = 0
    private var reconnectTask: Task<Void, Never>?
    private var connectionTimeoutTask: Task<Void, Never>?
    private var gattSetupTimeoutTask: Task<Void, Never>?
    private var handshakeTask: Task<Void, Never>?
    private var heartbeatTask: Task<Void, Never>?
    private var heartbeatClock = BLESessionHeartbeatClock()
    private var writePumpTask: Task<Void, Never>?
    private var lastWriteWithoutResponseAtMs: UInt64 = 0
    private var lastValidDeviceFrameAtMs: UInt64 = 0
    private var deviceHeartbeatTimeoutMs: UInt64 = 5_000
    private var outboundFrames: [Data] = []
    private var writeWithResponseInFlight = false
    private var gattSetupInProgress = false
    private var sessionID: UInt32 = {
        var value = UInt32.random(in: 1 ... .max)
        if value == 0 { value = 1 }
        return value
    }()

    /// Idempotent. Called at launch and again whenever the stream is enabled.
    func connect() {
        trace("connect requested; central=\(central.state.rawValue)")
        shouldMaintainConnection = true
        reconnectTask?.cancel()
        reconnectTask = nil
        switch central.state {
        case .poweredOn:
            connectKnownPeripheralOrScan()
        case .unknown, .resetting:
            connection = .scanning
        default:
            connection = .bluetoothUnavailable
        }
    }

    func disconnect() {
        shouldMaintainConnection = false
        allowsStateRestoration = false
        reconnectTask?.cancel()
        reconnectTask = nil
        cancelTransportTeardown()
        connectionTimeoutTask?.cancel()
        connectionTimeoutTask = nil
        central.stopScan()
        if let peripheral {
            peripheral.delegate = nil
            central.cancelPeripheralConnection(peripheral)
        }
        self.peripheral = nil
        clearProtocolState()
        connection = .idle
    }

    var isProtocolReady: Bool { protocolReady }

    func sendTelemetry(_ input: MotoSensorTelemetryInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeTelemetry(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendAltitude(_ input: MotoSensorAltitudeInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeAltitudeState(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendSensorFix(_ input: MotoSensorFixInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeSensorFix(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendMotionRaw(_ input: MotoSensorMotionRawInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeMotionRaw(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendMotionFused(_ input: MotoSensorMotionFusedInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeMotionFused(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendBarometer(_ input: MotoSensorBarometerInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeBarometer(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendPedometer(_ input: MotoSensorPedometerInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodePedometer(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendActivity(_ input: MotoSensorActivityInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeActivity(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func sendEnvironment(_ input: MotoSensorEnvironmentInput) {
        guard protocolReady, let codec else { return }
        do {
            _ = try send(codec.encodeEnvironment(input))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    /// Asks Core Bluetooth for a fresh RSSI of the connected round display.
    func refreshRssi() {
        guard protocolReady, let peripheral else { return }
        peripheral.readRSSI()
    }

    // MARK: - Connection lifecycle (mirrors ESP32BLECentral)

    private func startScan() {
        guard central.state == .poweredOn else { return }
        connection = .scanning
        central.scanForPeripherals(
            withServices: [Self.serviceUUID],
            options: [CBCentralManagerScanOptionAllowDuplicatesKey: false]
        )
    }

    private func connectKnownPeripheralOrScan() {
        guard shouldMaintainConnection, !transportTeardownInProgress else { return }
        if let peripheral {
            if peripheral.state == .connecting {
                if connectionTimeoutTask == nil {
                    scheduleConnectionTimeout(for: peripheral)
                }
                return
            }
            if peripheral.state == .connected {
                beginGattSetup(for: peripheral)
                return
            }
        }
        if requiresFreshDiscovery {
            startScan()
            return
        }
        if let rawIdentifier = UserDefaults.standard.string(forKey: Self.knownPeripheralKey),
           let identifier = UUID(uuidString: rawIdentifier),
           let known = central.retrievePeripherals(withIdentifiers: [identifier]).first
        {
            attachAndConnect(known)
            return
        }
        if let connected = central.retrieveConnectedPeripherals(withServices: [Self.serviceUUID]).first {
            attachAndConnect(connected)
            return
        }
        startScan()
    }

    private func attachAndConnect(_ peripheral: CBPeripheral) {
        guard shouldMaintainConnection, !transportTeardownInProgress else { return }
        requiresFreshDiscovery = false
        central.stopScan()
        connectionTimeoutTask?.cancel()
        connectionTimeoutTask = nil
        self.peripheral = peripheral
        peripheral.delegate = self
        connection = .connecting(name: peripheral.name ?? "MOTO GPS")
        if peripheral.state == .connected {
            peripheral.discoverServices([Self.serviceUUID])
        } else {
            central.connect(peripheral)
            scheduleConnectionTimeout(for: peripheral)
        }
    }

    private func scheduleConnectionTimeout(for candidate: CBPeripheral) {
        connectionTimeoutTask?.cancel()
        connectionTimeoutTask = Task { @MainActor [weak self, weak candidate] in
            try? await Task.sleep(for: .seconds(12))
            guard !Task.isCancelled,
                  let self,
                  let candidate,
                  self.shouldMaintainConnection,
                  candidate === self.peripheral,
                  candidate.state != .connected
            else { return }
            UserDefaults.standard.removeObject(forKey: Self.knownPeripheralKey)
            self.recoverFromTransportError("连接设备超时，正在重新扫描")
        }
    }

    private func beginGattSetup(for candidate: CBPeripheral) {
        guard shouldMaintainConnection,
              !transportTeardownInProgress,
              central.state == .poweredOn,
              candidate === peripheral,
              candidate.state == .connected,
              codec == nil,
              !gattSetupInProgress
        else { return }

        gattSetupInProgress = true
        scheduleGattSetupTimeout(for: candidate)

        if let service = candidate.services?.first(where: { $0.uuid == Self.serviceUUID }) {
            if hasRequiredCharacteristics(service) {
                configureCharacteristics(from: service, on: candidate)
            } else {
                candidate.discoverCharacteristics(
                    [Self.phoneToDeviceUUID, Self.deviceToPhoneUUID],
                    for: service
                )
            }
        } else {
            candidate.discoverServices([Self.serviceUUID])
        }
    }

    private func scheduleGattSetupTimeout(for candidate: CBPeripheral) {
        gattSetupTimeoutTask?.cancel()
        gattSetupTimeoutTask = Task { @MainActor [weak self, weak candidate] in
            try? await Task.sleep(for: .seconds(6))
            guard !Task.isCancelled,
                  let self,
                  let candidate,
                  candidate === self.peripheral,
                  self.shouldMaintainConnection,
                  self.codec == nil
            else { return }
            self.recoverFromTransportError("恢复圆屏服务超时，正在重新连接")
        }
    }

    private func hasRequiredCharacteristics(_ service: CBService) -> Bool {
        let characteristics = service.characteristics ?? []
        return characteristics.contains(where: { $0.uuid == Self.phoneToDeviceUUID }) &&
            characteristics.contains(where: { $0.uuid == Self.deviceToPhoneUUID })
    }

    private func configureCharacteristics(
        from service: CBService,
        on candidate: CBPeripheral
    ) {
        guard shouldMaintainConnection,
              candidate === peripheral,
              service.uuid == Self.serviceUUID
        else { return }

        let characteristics = service.characteristics ?? []
        guard let rx = characteristics.first(where: { $0.uuid == Self.phoneToDeviceUUID }),
              rx.properties.contains(.writeWithoutResponse) || rx.properties.contains(.write),
              let tx = characteristics.first(where: { $0.uuid == Self.deviceToPhoneUUID }),
              tx.properties.contains(.notify)
        else {
            recoverFromTransportError("设备 BLE 特征或权限与 v1 不匹配")
            return
        }

        phoneToDeviceCharacteristic = rx
        deviceToPhoneCharacteristic = tx
        if tx.isNotifying {
            finishProtocolSetup(for: candidate)
        } else {
            candidate.setNotifyValue(true, for: tx)
        }
    }

    private func finishProtocolSetup(for peripheral: CBPeripheral) {
        guard codec == nil,
              !protocolReady,
              let rx = phoneToDeviceCharacteristic,
              deviceToPhoneCharacteristic?.isNotifying == true
        else { return }
        gattSetupTimeoutTask?.cancel()
        gattSetupTimeoutTask = nil
        gattSetupInProgress = false
        let writeType: CBCharacteristicWriteType = rx.properties.contains(.writeWithoutResponse)
            ? .withoutResponse
            : .withResponse
        let maximum = peripheral.maximumWriteValueLength(for: writeType)
        let localMaximumFrameSize = max(
            BLEHandshakeGate.minimumFrameSize,
            min(BLEHandshakeGate.maximumFrameSize, maximum)
        )
        let codec = MotoSensorProtocolCodec(maximumFrameSize: UInt(localMaximumFrameSize))
        self.codec = codec
        sessionID = Self.makeSessionID()
        heartbeatClock.begin(sessionID: sessionID, nowMs: Self.monotonicMs())
        trace("starting v1 handshake; session=\(sessionID) frame=\(localMaximumFrameSize)")
        do {
            var handshake = BLEHandshakeGate(localMaximumFrameSize: localMaximumFrameSize)
            try handshake.begin(sessionID: sessionID)
            self.handshake = handshake
            try sendHandshakeFrame(for: .awaitingInitialDeviceReady, codec: codec)
            scheduleHandshakeTimeout(for: .awaitingInitialDeviceReady)
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    private func acceptDeviceReady(_ value: MotoSensorConnectionStatus) {
        guard var handshake, let codec else {
            recoverFromTransportError("设备在握手开始前发送了状态")
            return
        }

        let status = BLEDeviceHandshakeStatus(
            role: value.role,
            state: value.state,
            minimumVersion: value.minimumVersion,
            maximumVersion: value.maximumVersion,
            capabilities: value.capabilities,
            sessionID: value.sessionID,
            maximumFrameSize: value.maximumFrameSize,
            heartbeatIntervalMs: value.heartbeatIntervalMs
        )

        do {
            let transition = try handshake.acceptDeviceReady(status)
            self.handshake = handshake
            switch transition {
            case let .sendPhoneReady(maximumFrameSize):
                codec.setMaximumFrameSize(UInt(maximumFrameSize))
                try sendHandshakeFrame(for: .awaitingFinalDeviceReady, codec: codec)
                scheduleHandshakeTimeout(for: .awaitingFinalDeviceReady)

            case let .protocolReady(maximumFrameSize):
                codec.setMaximumFrameSize(UInt(maximumFrameSize))
                handshakeTask?.cancel()
                handshakeTask = nil
                protocolReady = true
                // Keeping the attempt counter until the full handshake
                // succeeded gives repeated GATT failures a real backoff.
                reconnectAttempt = 0
                deviceHeartbeatTimeoutMs = handshake.deviceLivenessTimeoutMs
                connection = .connected(name: peripheral?.name ?? "MOTO GPS")
                lastValidDeviceFrameAtMs = Self.monotonicMs()
                startHeartbeat()
                onReady?()
            }
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    /// Fired every time a session becomes ready so the sensor stream can send
    /// its latest sample immediately instead of waiting for the next tick.
    var onReady: (() -> Void)?

    private func scheduleHandshakeTimeout(for expectedStage: BLEHandshakeStage) {
        handshakeTask?.cancel()
        handshakeTask = Task { @MainActor [weak self] in
            for attempt in 1 ... 5 {
                try? await Task.sleep(for: .seconds(1))
                guard !Task.isCancelled,
                      let self,
                      self.handshake?.stage == expectedStage,
                      !self.protocolReady,
                      let codec = self.codec
                else { return }
                do {
                    self.trace("retrying handshake stage=\(expectedStage) attempt=\(attempt)")
                    try self.sendHandshakeFrame(for: expectedStage, codec: codec)
                } catch {
                    self.recoverFromTransportError(error.localizedDescription)
                    return
                }
            }
            try? await Task.sleep(for: .seconds(1))
            guard !Task.isCancelled,
                  let self,
                  self.handshake?.stage == expectedStage,
                  !self.protocolReady
            else { return }
            self.recoverFromTransportError("BLE v1 握手超时，正在重新连接")
        }
    }

    private func sendHandshakeFrame(
        for stage: BLEHandshakeStage,
        codec: MotoSensorProtocolCodec
    ) throws {
        let frames: [Data]
        switch stage {
        case .awaitingInitialDeviceReady:
            frames = try codec.encodePhoneStarting(withSessionID: sessionID)
        case .awaitingFinalDeviceReady:
            frames = try codec.encodePhoneReady(withSessionID: sessionID)
        case .idle, .ready:
            return
        }

        // ConnectionStatus is a single short frame. Prefer an acknowledged
        // GATT write: canSendWriteWithoutResponse can remain false during
        // CoreBluetooth restoration without issuing its readiness callback.
        if frames.count == 1,
           let peripheral,
           let characteristic = phoneToDeviceCharacteristic,
           characteristic.properties.contains(.write),
           !writeWithResponseInFlight
        {
            writeWithResponseInFlight = true
            peripheral.writeValue(frames[0], for: characteristic, type: .withResponse)
            return
        }
        try send(frames)
    }

    private func clearProtocolState() {
        gattSetupTimeoutTask?.cancel()
        gattSetupTimeoutTask = nil
        handshakeTask?.cancel()
        handshakeTask = nil
        heartbeatTask?.cancel()
        heartbeatTask = nil
        heartbeatClock.reset()
        writePumpTask?.cancel()
        writePumpTask = nil
        lastWriteWithoutResponseAtMs = 0
        phoneToDeviceCharacteristic = nil
        deviceToPhoneCharacteristic = nil
        codec = nil
        handshake = nil
        protocolReady = false
        lastValidDeviceFrameAtMs = 0
        deviceHeartbeatTimeoutMs = 5_000
        outboundFrames.removeAll()
        writeWithResponseInFlight = false
        gattSetupInProgress = false
    }

    private func recoverFromTransportError(_ message: String) {
        guard !transportTeardownInProgress else { return }
        trace("transport recovery: \(message)")
        let failedPeripheral = peripheral
        central.stopScan()
        reconnectTask?.cancel()
        reconnectTask = nil
        connectionTimeoutTask?.cancel()
        connectionTimeoutTask = nil
        clearProtocolState()

        guard shouldMaintainConnection else {
            cancelTransportTeardown()
            failedPeripheral?.delegate = nil
            peripheral = nil
            connection = .idle
            return
        }
        connection = .failed(message: message)

        if let failedPeripheral,
           failedPeripheral.state != .disconnected
        {
            startTransportTeardownTimeout()
            central.cancelPeripheralConnection(failedPeripheral)
            return
        }
        cancelTransportTeardown()
        failedPeripheral?.delegate = nil
        peripheral = nil
        scheduleReconnect()
    }

    private func cancelTransportTeardown() {
        transportTeardownTask?.cancel()
        transportTeardownTask = nil
        transportTeardown.cancel()
    }

    private func startTransportTeardownTimeout() {
        guard let generation = transportTeardown.begin() else { return }
        transportTeardownTask = Task { @MainActor [weak self] in
            try? await Task.sleep(for: .milliseconds(BLETransportTeardown.timeoutMs))
            guard !Task.isCancelled, let self,
                  self.shouldMaintainConnection,
                  self.transportTeardown.consumeTimeout(generation: generation)
            else { return }
            self.transportTeardownTask = nil
            self.trace("transport teardown timed out; replacing central and scanning afresh")
            self.peripheral?.delegate = nil
            self.peripheral = nil
            self.central.delegate = nil
            self.requiresFreshDiscovery = true
            self.allowsStateRestoration = false
            self.central = CBCentralManager(
                delegate: self,
                queue: .main,
                options: [CBCentralManagerOptionRestoreIdentifierKey: Self.restorationID]
            )
            self.scheduleReconnect()
        }
    }

    @discardableResult
    private func send(_ frames: [Data]) throws -> Bool {
        guard phoneToDeviceCharacteristic != nil else { return false }
        var resetQueuedFrames = false
        if outboundFrames.count + frames.count > 64 {
            // Sensor frames are self-contained; drop the backlog rather than
            // growing without bound while CoreBluetooth backpressure clears.
            outboundFrames.removeAll(keepingCapacity: true)
            resetQueuedFrames = true
        }
        outboundFrames.append(contentsOf: frames)
        flushWrites()
        return resetQueuedFrames
    }

    private func flushWrites() {
        guard let peripheral,
              let characteristic = phoneToDeviceCharacteristic,
              !outboundFrames.isEmpty
        else { return }

        if characteristic.properties.contains(.writeWithoutResponse) {
            guard writePumpTask == nil else { return }
            let now = Self.monotonicMs()
            switch BLEWritePumpPolicy.action(
                pendingFrameCount: outboundFrames.count,
                canSend: peripheral.canSendWriteWithoutResponse,
                nowMs: now,
                lastSendMs: lastWriteWithoutResponseAtMs,
                pacingMs: Self.writeWithoutResponsePacingMs
            ) {
            case .idle:
                return
            case let .wait(milliseconds):
                scheduleWritePump(afterMs: milliseconds)
                return
            case .sendOne:
                let frame = outboundFrames.removeFirst()
                peripheral.writeValue(
                    frame,
                    for: characteristic,
                    type: .withoutResponse
                )
                lastWriteWithoutResponseAtMs = now
                if !outboundFrames.isEmpty {
                    scheduleWritePump(afterMs: Self.writeWithoutResponsePacingMs)
                }
            }
            return
        }

        guard characteristic.properties.contains(.write),
              !writeWithResponseInFlight
        else { return }
        writeWithResponseInFlight = true
        let frame = outboundFrames.removeFirst()
        peripheral.writeValue(
            frame,
            for: characteristic,
            type: .withResponse
        )
    }

    private func scheduleWritePump(afterMs delayMs: UInt64) {
        guard writePumpTask == nil else { return }
        writePumpTask = Task { @MainActor [weak self] in
            try? await Task.sleep(for: .milliseconds(delayMs))
            guard !Task.isCancelled, let self else { return }
            self.writePumpTask = nil
            self.flushWrites()
        }
    }

    private func scheduleReconnect() {
        guard shouldMaintainConnection else { return }
        reconnectTask?.cancel()
        let delays: [UInt64] = [1, 2, 4, 8, 15, 30]
        let delay = delays[min(reconnectAttempt, delays.count - 1)]
        reconnectAttempt = min(reconnectAttempt + 1, delays.count - 1)
        reconnectTask = Task { @MainActor [weak self] in
            try? await Task.sleep(for: .seconds(delay))
            guard !Task.isCancelled, let self else { return }
            self.reconnectTask = nil
            guard self.shouldMaintainConnection,
                  self.central.state == .poweredOn
            else { return }
            self.connectKnownPeripheralOrScan()
        }
    }

    private func startHeartbeat() {
        heartbeatTask?.cancel()
        heartbeatTask = Task { @MainActor [weak self] in
            while !Task.isCancelled {
                try? await Task.sleep(for: .seconds(1))
                guard !Task.isCancelled,
                      let self,
                      self.protocolReady,
                      let codec = self.codec,
                      self.peripheral != nil
                else { return }

                let now = Self.monotonicMs()
                guard let sessionElapsed = self.heartbeatClock.elapsedMs(sessionID: self.sessionID, nowMs: now)
                else { return }
                if self.lastValidDeviceFrameAtMs > 0,
                   now > self.lastValidDeviceFrameAtMs + self.deviceHeartbeatTimeoutMs
                {
                    self.recoverFromTransportError("设备心跳超时，正在重连")
                    return
                }
                do {
                    try self.send(
                        codec.encodeHeartbeat(
                            withSessionID: self.sessionID,
                            monotonicMs: sessionElapsed
                        )
                    )
                } catch {
                    self.recoverFromTransportError(error.localizedDescription)
                    return
                }
            }
        }
    }

    private func acknowledge(sequence: UInt16, commandID: UInt16, status: SensorCommandDisposition) {
        guard let codec else { return }
        do {
            try send(codec.encodeAck(forSequence: sequence, status: status.rawValue, commandID: commandID))
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    private static func monotonicMs() -> UInt64 {
        UInt64(ProcessInfo.processInfo.systemUptime * 1_000)
    }

    private static func makeSessionID() -> UInt32 {
        var value = UInt32.random(in: 1 ... .max)
        if value == 0 { value = 1 }
        return value
    }
}

extension PeripheralLink: @preconcurrency CBCentralManagerDelegate {
    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        guard central === self.central else { return }
        trace("central state changed to \(central.state.rawValue)")
        if central.state == .poweredOn, shouldMaintainConnection {
            if reconnectTask == nil { connectKnownPeripheralOrScan() }
        } else if central.state != .poweredOn {
            reconnectTask?.cancel()
            reconnectTask = nil
            connectionTimeoutTask?.cancel()
            connectionTimeoutTask = nil
            if let peripheral, peripheral.state != .disconnected {
                central.cancelPeripheralConnection(peripheral)
            }
            cancelTransportTeardown()
            peripheral?.delegate = nil
            peripheral = nil
            clearProtocolState()
            connection = shouldMaintainConnection ? .bluetoothUnavailable : .idle
        }
    }

    func centralManager(
        _ central: CBCentralManager,
        willRestoreState dict: [String: Any]
    ) {
        guard central === self.central, allowsStateRestoration,
              !transportTeardownInProgress,
              let restored = dict[CBCentralManagerRestoredStatePeripheralsKey] as? [CBPeripheral],
              let peripheral = restored.first
        else { return }
        shouldMaintainConnection = true
        trace("restored peripheral \(peripheral.identifier); state=\(peripheral.state.rawValue)")
        cancelTransportTeardown()
        self.peripheral = peripheral
        peripheral.delegate = self
        connection = .connecting(name: peripheral.name ?? "MOTO GPS")
        if peripheral.state == .connected, central.state == .poweredOn {
            beginGattSetup(for: peripheral)
        } else if central.state == .poweredOn {
            central.connect(peripheral)
            scheduleConnectionTimeout(for: peripheral)
        }
    }

    func centralManager(
        _ central: CBCentralManager,
        didDiscover peripheral: CBPeripheral,
        advertisementData _: [String: Any],
        rssi _: NSNumber
    ) {
        guard central === self.central, shouldMaintainConnection,
              !transportTeardownInProgress, self.peripheral == nil else { return }
        attachAndConnect(peripheral)
    }

    func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        guard central === self.central else { return }
        guard shouldMaintainConnection, !transportTeardownInProgress,
              peripheral === self.peripheral else {
            central.cancelPeripheralConnection(peripheral)
            return
        }
        reconnectTask?.cancel()
        reconnectTask = nil
        connectionTimeoutTask?.cancel()
        connectionTimeoutTask = nil
        cancelTransportTeardown()
        clearProtocolState()
        UserDefaults.standard.set(
            peripheral.identifier.uuidString,
            forKey: Self.knownPeripheralKey
        )
        connection = .connecting(name: peripheral.name ?? "MOTO GPS")
        beginGattSetup(for: peripheral)
    }

    func centralManager(
        _ central: CBCentralManager,
        didFailToConnect peripheral: CBPeripheral,
        error: Error?
    ) {
        guard central === self.central, peripheral === self.peripheral else { return }
        connectionTimeoutTask?.cancel()
        connectionTimeoutTask = nil
        clearProtocolState()
        cancelTransportTeardown()
        peripheral.delegate = nil
        self.peripheral = nil
        connection = shouldMaintainConnection
            ? .failed(message: error?.localizedDescription ?? "无法连接设备")
            : .idle
        scheduleReconnect()
    }

    func centralManager(
        _ central: CBCentralManager,
        didDisconnectPeripheral peripheral: CBPeripheral,
        error: Error?
    ) {
        guard central === self.central, peripheral === self.peripheral else { return }
        connectionTimeoutTask?.cancel()
        connectionTimeoutTask = nil
        clearProtocolState()
        cancelTransportTeardown()
        peripheral.delegate = nil
        self.peripheral = nil
        connection = shouldMaintainConnection
            ? .failed(message: error?.localizedDescription ?? "设备连接已断开，等待重连")
            : .idle
        scheduleReconnect()
    }
}

extension PeripheralLink: @preconcurrency CBPeripheralDelegate {
    func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        guard shouldMaintainConnection, !transportTeardownInProgress,
              peripheral === self.peripheral else { return }
        if let error {
            recoverFromTransportError(error.localizedDescription)
            return
        }
        guard let service = peripheral.services?.first(where: { $0.uuid == Self.serviceUUID }) else {
            recoverFromTransportError("设备缺少 MOTO GPS 服务")
            return
        }
        peripheral.discoverCharacteristics(
            [Self.phoneToDeviceUUID, Self.deviceToPhoneUUID],
            for: service
        )
    }

    func peripheral(
        _ peripheral: CBPeripheral,
        didDiscoverCharacteristicsFor service: CBService,
        error: Error?
    ) {
        guard shouldMaintainConnection, !transportTeardownInProgress,
              peripheral === self.peripheral else { return }
        if let error {
            recoverFromTransportError(error.localizedDescription)
            return
        }
        configureCharacteristics(from: service, on: peripheral)
    }

    func peripheral(
        _ peripheral: CBPeripheral,
        didUpdateNotificationStateFor characteristic: CBCharacteristic,
        error: Error?
    ) {
        guard shouldMaintainConnection, !transportTeardownInProgress,
              peripheral === self.peripheral else { return }
        guard characteristic.uuid == Self.deviceToPhoneUUID,
              characteristic.service?.uuid == Self.serviceUUID
        else { return }
        if let error {
            recoverFromTransportError(error.localizedDescription)
            return
        }
        guard characteristic.isNotifying, phoneToDeviceCharacteristic != nil else {
            recoverFromTransportError("设备通知订阅没有生效")
            return
        }
        finishProtocolSetup(for: peripheral)
    }

    func peripheral(
        _ peripheral: CBPeripheral,
        didUpdateValueFor characteristic: CBCharacteristic,
        error: Error?
    ) {
        guard shouldMaintainConnection, !transportTeardownInProgress,
              peripheral === self.peripheral else { return }
        guard characteristic.uuid == Self.deviceToPhoneUUID,
              characteristic.service?.uuid == Self.serviceUUID
        else { return }
        if let error {
            recoverFromTransportError(error.localizedDescription)
            return
        }
        // A restored link can deliver a stale notification from the previous
        // process before this connection has recreated its codec.
        guard let codec else { return }
        guard let frame = characteristic.value, !frame.isEmpty else { return }

        do {
            let inbound = try codec.pushDeviceFrame(frame, receivedAtMs: Self.monotonicMs())
            lastValidDeviceFrameAtMs = Self.monotonicMs()
            if inbound.duplicate { return }
            guard inbound.complete else { return }
            if let status = inbound.connectionStatus {
                // The previous process's final Ready belongs to a dead session
                // and must not poison the new reassembler's sequence baseline.
                guard status.sessionID == sessionID else {
                    codec.resetInboundState()
                    return
                }
                guard !protocolReady else { return }
                acceptDeviceReady(status)
                return
            }
            if let heartbeat = inbound.heartbeat {
                guard protocolReady, let handshake else {
                    codec.resetInboundState()
                    return
                }
                try handshake.validateProtocolSession(heartbeat.sessionID)
                return
            }
            guard protocolReady else {
                codec.resetInboundState()
                return
            }
            if inbound.acknowledgement != nil { return }
            guard let command = inbound.deviceCommand else { return }
            // PageSelected (kind 0) is the only command the sensor app
            // understands; it has no page of its own to sync, so accept it.
            let status: SensorCommandDisposition = command.kind == 0 ? .accepted : .unsupported
            if status == .accepted {
                onDevicePageChange?(command.page)
            }
            if command.ackRequested {
                acknowledge(sequence: command.sequence, commandID: command.commandID, status: status)
            }
        } catch {
            recoverFromTransportError(error.localizedDescription)
        }
    }

    func peripheral(_ peripheral: CBPeripheral, didReadRSSI RSSI: NSNumber, error: Error?) {
        guard peripheral === self.peripheral else { return }
        guard error == nil else { return }
        onRssi?(RSSI.intValue)
    }

    func peripheralIsReady(toSendWriteWithoutResponse peripheral: CBPeripheral) {
        guard shouldMaintainConnection, !transportTeardownInProgress,
              peripheral === self.peripheral else { return }
        flushWrites()
    }

    func peripheral(
        _ peripheral: CBPeripheral,
        didWriteValueFor characteristic: CBCharacteristic,
        error: Error?
    ) {
        guard shouldMaintainConnection, !transportTeardownInProgress,
              peripheral === self.peripheral else { return }
        guard characteristic.uuid == Self.phoneToDeviceUUID,
              characteristic.service?.uuid == Self.serviceUUID
        else { return }
        writeWithResponseInFlight = false
        if let error {
            recoverFromTransportError(error.localizedDescription)
            return
        }
        flushWrites()
    }
}
