import Combine
import CoreLocation
import Foundation

/// Owns the sensor hubs and the round-screen link and keeps the status the UI
/// shows. Everything runs on the main actor; Core Location, Core Motion and
/// Core Bluetooth deliver on it too, so no extra synchronisation is needed.
///
/// Frame rates on the wire:
/// - RiderTelemetry + SensorFix: every send interval (1 Hz by default)
/// - Barometer, Pedometer: about 1 Hz as Core Motion reports
/// - Activity: on every classification change or impact event
/// - MotionRaw, MotionFused: at the configured motion rate (1-20 Hz)
/// - Environment: on every RSSI read (5 s) and when sun/moon change
@MainActor
final class AppModel: ObservableObject {
    enum SensorFamily: String, CaseIterable, Identifiable {
        case telemetry
        case altitude
        case fix
        case rawMotion
        case fusedMotion
        case barometer
        case pedometer
        case activity
        case environment

        var id: String { rawValue }

        var label: String {
            switch self {
            case .telemetry: return "骑行动态"
            case .altitude: return "GPS 海拔"
            case .fix: return "定位详情"
            case .rawMotion: return "原始运动"
            case .fusedMotion: return "融合姿态"
            case .barometer: return "气压计"
            case .pedometer: return "计步"
            case .activity: return "活动/冲击"
            case .environment: return "环境/链路"
            }
        }
    }

    @Published private(set) var connection = PeripheralConnection.idle
    @Published private(set) var sample: SensorSample?
    @Published private(set) var fixDetail: FixDetail?
    @Published private(set) var rawMotion: RawMotionSample?
    @Published private(set) var fusedMotion: FusedMotionSample?
    @Published private(set) var barometer: BarometerSample?
    @Published private(set) var pedometer: PedometerSample?
    @Published private(set) var activity: ActivitySample?
    @Published private(set) var environment: EnvironmentSnapshot?
    @Published private(set) var altitude: AltitudeReading?
    @Published private(set) var authorization: CLAuthorizationStatus = .notDetermined
    @Published private(set) var sentFrames = 0
    @Published private(set) var sentByFamily: [SensorFamily: Int] = [:]
    @Published private(set) var lastSentAt: Date?
    @Published private(set) var devicePage: UInt8?

    /// Master switch for the stream. Off keeps Bluetooth scanning alive but
    /// stops Core Location and Core Motion entirely (no indicator, no drain).
    @Published var streamingEnabled: Bool {
        didSet {
            UserDefaults.standard.set(streamingEnabled, forKey: Self.streamingKey)
            applyStreaming()
        }
    }
    @Published var sendInterval: Double {
        didSet {
            hub.setInterval(sendInterval)
            UserDefaults.standard.set(sendInterval, forKey: Self.intervalKey)
        }
    }
    @Published var mountOrientation: MountOrientation {
        didSet {
            hub.mountOrientation = mountOrientation
            UserDefaults.standard.set(mountOrientation.rawValue, forKey: Self.orientationKey)
        }
    }
    /// Raw and fused motion frame rate.
    @Published var motionRateHz: Double {
        didSet {
            motion.setRate(motionRateHz)
            UserDefaults.standard.set(motionRateHz, forKey: Self.motionRateKey)
        }
    }
    /// When off, raw and fused motion frames are collected for the UI but not
    /// sent, which halves the BLE traffic for riders who only want the
    /// riding pages.
    @Published var motionStreamEnabled: Bool {
        didSet {
            UserDefaults.standard.set(motionStreamEnabled, forKey: Self.motionEnabledKey)
        }
    }

    private let link = PeripheralLink()
    private let hub = LocationSensorHub()
    private let motion = MotionSensorHub()

    private static let streamingKey = "PeripheralDataFlow.StreamingEnabled"
    private static let intervalKey = "PeripheralDataFlow.SendInterval"
    private static let orientationKey = "PeripheralDataFlow.MountOrientation"
    private static let motionRateKey = "PeripheralDataFlow.MotionRateHz"
    private static let motionEnabledKey = "PeripheralDataFlow.MotionStreamEnabled"

    /// RSSI refresh cadence and the position change that recomputes sun times.
    private static let rssiInterval: TimeInterval = 5
    private static let sunRefreshDistanceM: Double = 5_000
    private static let sunRefreshInterval: TimeInterval = 600
    private var rssiTask: Task<Void, Never>?
    private var latestRssi: Int?
    private var sunTimes: CelestialCalculator.SunTimes?
    private var sunTimesReference: (latitude: Double, longitude: Double) = (0, 0)
    private var sunComputedAt = Date.distantPast

    init() {
        streamingEnabled = (UserDefaults.standard.object(forKey: Self.streamingKey) as? Bool) ?? true
        let storedInterval = UserDefaults.standard.double(forKey: Self.intervalKey)
        sendInterval = LocationSensorHub.allowedIntervals.contains(storedInterval) ? storedInterval : 1.0
        mountOrientation = MountOrientation(
            rawValue: UserDefaults.standard.integer(forKey: Self.orientationKey)
        ) ?? .topForward
        let storedRate = UserDefaults.standard.double(forKey: Self.motionRateKey)
        motionRateHz = MotionSensorHub.allowedRatesHz.contains(storedRate) ? storedRate : 5
        motionStreamEnabled = (UserDefaults.standard.object(forKey: Self.motionEnabledKey) as? Bool) ?? true

        link.onConnectionChange = { [weak self] value in self?.connection = value }
        link.onDevicePageChange = { [weak self] page in self?.devicePage = page }
        link.onRssi = { [weak self] rssi in self?.ingest(rssi: rssi) }
        link.onReady = { [weak self] in
            // A fresh session is a fresh ride for climb/descent and step totals.
            self?.hub.resetAltitudeSession()
            self?.motion.resetSession()
            self?.sendLatestSample()
            self?.startRssiLoop()
            self?.link.refreshRssi()
        }
        hub.onSample = { [weak self] value in
            self?.sample = value
            self?.send(value)
        }
        hub.onFixDetail = { [weak self] value in
            self?.fixDetail = value
            self?.send(value)
            self?.refreshSunTimesIfNeeded(position: value)
        }
        hub.onAltitude = { [weak self] reading in
            self?.altitude = reading
            self?.send(reading)
        }
        hub.onAuthorizationChange = { [weak self] value in self?.authorization = value }
        motion.onRaw = { [weak self] value in
            self?.rawMotion = value
            self?.send(value)
        }
        motion.onFused = { [weak self] value in
            self?.fusedMotion = value
            self?.send(value)
        }
        motion.onBarometer = { [weak self] value in
            self?.barometer = value
            self?.send(value)
        }
        motion.onPedometer = { [weak self] value in
            self?.pedometer = value
            self?.send(value)
        }
        motion.onActivity = { [weak self] value in
            self?.activity = value
            self?.send(value)
        }

        hub.setInterval(sendInterval)
        hub.mountOrientation = mountOrientation
        motion.setRate(motionRateHz)
        hub.setRunning(streamingEnabled)
        motion.setRunning(streamingEnabled)
        // Also creates the restore-aware central at launch, which Core
        // Bluetooth requires before it will relaunch the app for a live link.
        link.connect()
    }

    var locationDenied: Bool {
        authorization == .denied || authorization == .restricted
    }

    var devicePageLabel: String {
        guard let devicePage else { return "—" }
        switch devicePage {
        case 0: return "导航"
        case 1: return "天气"
        case 2: return "罗盘"
        case 3: return "海拔"
        default: return "未知"
        }
    }

    private func applyStreaming() {
        hub.setRunning(streamingEnabled)
        motion.setRunning(streamingEnabled)
    }

    private func noteSent(_ family: SensorFamily) {
        sentFrames &+= 1
        sentByFamily[family, default: 0] &+= 1
        lastSentAt = Date()
    }

    private func sendLatestSample() {
        guard let sample else { return }
        send(sample)
        if let fixDetail { send(fixDetail) }
        if let environment { send(environment) }
    }

    // MARK: - RiderTelemetry (0x17) and AltitudeState (0x15)

    private func send(_ value: SensorSample) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorTelemetryInput()
        input.hasFix = value.hasFix
        input.latitudeE6 = Self.coordinateE6(value.latitude)
        input.longitudeE6 = Self.coordinateE6(value.longitude)
        input.accuracyDm = Self.saturate(Double(UInt16.max), (value.horizontalAccuracy * 10).rounded())
        input.speedDeciKPH = value.speedMps.map { Int32(($0 * 3.6 * 10).rounded()) } ?? -1
        if let heading = value.headingDeg {
            input.headingCentiDegrees = Int32((heading * 100).rounded())
            input.headingSource = value.headingSource == .magnetic ? 2 : 1
            input.headingAccuracyDeg = UInt8(min(255, max(0, value.headingAccuracyDeg.rounded())))
        } else {
            input.headingCentiDegrees = -1
        }
        link.sendTelemetry(input)
        noteSent(.telemetry)
    }

    private func send(_ reading: AltitudeReading) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorAltitudeInput()
        input.hasReading = true
        input.altitudeM = reading.altitudeM
        input.ascentM = reading.ascentM
        input.descentM = reading.descentM
        link.sendAltitude(input)
        noteSent(.altitude)
    }

    // MARK: - SensorFix (0x18)

    private func send(_ value: FixDetail) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorFixInput()
        input.latitudeE6 = Self.coordinateE6(value.latitude)
        input.longitudeE6 = Self.coordinateE6(value.longitude)
        if let altitude = value.altitudeM {
            input.hasAltitude = true
            input.altitudeDm = Self.clampI32((altitude * 10).rounded())
        }
        if let accuracy = value.verticalAccuracyM {
            input.hasVerticalAccuracy = true
            input.verticalAccuracyDm = Self.saturate(Double(UInt16.max), (accuracy * 10).rounded())
        }
        if let speed = value.speedMps {
            input.hasSpeed = true
            input.speedCms = Self.clampI16((speed * 100).rounded())
        }
        if let accuracy = value.speedAccuracyMps {
            input.hasSpeedAccuracy = true
            input.speedAccuracyCms = Self.saturate(Double(UInt16.max), (accuracy * 100).rounded())
        }
        if let course = value.courseDeg, course >= 0, course < 360 {
            input.courseCdeg = Self.cdeg(course)
            if let accuracy = value.courseAccuracyDeg, accuracy >= 0 {
                input.hasCourseAccuracy = true
                input.courseAccuracyDdeg = Self.saturate(Double(UInt16.max), (accuracy * 10).rounded())
            }
        }
        if let floor = value.floor {
            input.hasFloor = true
            input.floor = Self.clampI16(Double(floor))
        }
        input.source = value.source.wireValue
        input.hasTimestamp = true
        input.timestampS = UInt32(clamping: Int(max(0, value.timestamp.timeIntervalSince1970)))
        if let heading = value.trueHeadingDeg, heading >= 0, heading < 360 {
            input.hasTrueHeading = true
            input.trueHeadingCdeg = Self.cdeg(heading)
        }
        if let heading = value.magneticHeadingDeg, heading >= 0, heading < 360 {
            input.hasMagneticHeading = true
            input.magneticHeadingCdeg = Self.cdeg(heading)
        }
        if let accuracy = value.headingAccuracyDeg, accuracy >= 0 {
            input.headingAccuracyDeg = UInt8(min(255, accuracy.rounded()))
        }
        if let field = value.magneticField {
            input.hasMagneticField = true
            input.magneticFieldX = Self.clampI16((field.x * 10).rounded())
            input.magneticFieldY = Self.clampI16((field.y * 10).rounded())
            input.magneticFieldZ = Self.clampI16((field.z * 10).rounded())
        }
        link.sendSensorFix(input)
        noteSent(.fix)
    }

    // MARK: - MotionRaw (0x19) and MotionFused (0x1A)

    private func send(_ value: RawMotionSample) {
        guard link.isProtocolReady, motionStreamEnabled else { return }
        let input = MotoSensorMotionRawInput()
        if let a = value.acceleration {
            input.hasAcceleration = true
            input.accelerationX = Self.clampI16((a.x * 1_000).rounded())
            input.accelerationY = Self.clampI16((a.y * 1_000).rounded())
            input.accelerationZ = Self.clampI16((a.z * 1_000).rounded())
        }
        if let r = value.rotation {
            input.hasRotation = true
            input.rotationX = Self.clampI16((r.x * 10).rounded())
            input.rotationY = Self.clampI16((r.y * 10).rounded())
            input.rotationZ = Self.clampI16((r.z * 10).rounded())
        }
        if let m = value.magnetometer {
            input.hasMagnetometer = true
            input.magneticX = Self.clampI16((m.x * 10).rounded())
            input.magneticY = Self.clampI16((m.y * 10).rounded())
            input.magneticZ = Self.clampI16((m.z * 10).rounded())
        }
        link.sendMotionRaw(input)
        noteSent(.rawMotion)
    }

    private func send(_ value: FusedMotionSample) {
        guard link.isProtocolReady, motionStreamEnabled else { return }
        let input = MotoSensorMotionFusedInput()
        if let roll = value.roll, let pitch = value.pitch, let yaw = value.yaw {
            input.hasAttitude = true
            input.rollDdeg = Self.clampI16((roll * 10).rounded())
            input.pitchDdeg = Self.clampI16((pitch * 10).rounded())
            input.yawDdeg = Self.clampI16((Self.wrap360(yaw) * 10).rounded())
        }
        if let q = value.quaternion {
            input.hasQuaternion = true
            input.quaternionW = Self.clampI16((q.w * 10_000).rounded(), limit: 10_000)
            input.quaternionX = Self.clampI16((q.x * 10_000).rounded(), limit: 10_000)
            input.quaternionY = Self.clampI16((q.y * 10_000).rounded(), limit: 10_000)
            input.quaternionZ = Self.clampI16((q.z * 10_000).rounded(), limit: 10_000)
        }
        if let r = value.rotationRate {
            input.hasRotationRate = true
            input.rotationX = Self.clampI16((r.x * 10).rounded())
            input.rotationY = Self.clampI16((r.y * 10).rounded())
            input.rotationZ = Self.clampI16((r.z * 10).rounded())
        }
        if let g = value.gravity {
            input.hasGravity = true
            input.gravityX = Self.clampI16((g.x * 1_000).rounded())
            input.gravityY = Self.clampI16((g.y * 1_000).rounded())
            input.gravityZ = Self.clampI16((g.z * 1_000).rounded())
        }
        if let u = value.userAcceleration {
            input.hasUserAcceleration = true
            input.userAccelerationX = Self.clampI16((u.x * 1_000).rounded())
            input.userAccelerationY = Self.clampI16((u.y * 1_000).rounded())
            input.userAccelerationZ = Self.clampI16((u.z * 1_000).rounded())
        }
        link.sendMotionFused(input)
        noteSent(.fusedMotion)
    }

    // MARK: - BarometerState (0x1B), PedometerState (0x1C), ActivityState (0x1D)

    private func send(_ value: BarometerSample) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorBarometerInput()
        if let pressure = value.pressureKPa {
            input.hasPressure = true
            input.pressurePa = UInt32(clamping: Int(max(0, (pressure * 1_000).rounded())))
        }
        if let relative = value.relativeAltitudeM {
            input.hasRelativeAltitude = true
            input.relativeAltitudeDm = Self.clampI32((relative * 10).rounded())
        }
        if let absolute = value.absoluteAltitudeM {
            input.hasAbsoluteAltitude = true
            input.absoluteAltitudeDm = Self.clampI32((absolute * 10).rounded())
        }
        link.sendBarometer(input)
        noteSent(.barometer)
    }

    private func send(_ value: PedometerSample) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorPedometerInput()
        if let steps = value.steps {
            input.hasSteps = true
            input.steps = UInt32(clamping: max(0, steps))
        }
        if let distance = value.distanceM {
            input.hasDistance = true
            input.distanceDm = UInt32(clamping: Int(max(0, (distance * 10).rounded())))
        }
        if value.floorsAscended != nil || value.floorsDescended != nil {
            input.hasFloors = true
            input.floorsAscended = UInt16(clamping: max(0, value.floorsAscended ?? 0))
            input.floorsDescended = UInt16(clamping: max(0, value.floorsDescended ?? 0))
        }
        if let cadence = value.cadenceSpm {
            input.hasCadence = true
            input.cadenceSpm = UInt16(clamping: Int(max(0, cadence.rounded())))
        }
        if let pace = value.paceSecPerM, pace > 0 {
            input.hasPace = true
            input.paceCsPerM = UInt32(clamping: Int((pace * 100).rounded()))
        }
        link.sendPedometer(input)
        noteSent(.pedometer)
    }

    private func send(_ value: ActivitySample) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorActivityInput()
        input.hasActivity = value.kind != .unknown
        input.activity = value.kind.wireValue
        input.confidencePct = UInt8(clamping: value.confidencePct)
        input.fallDetected = value.fallDetected
        input.crashDetected = value.crashDetected
        input.fallDetectionAvailable = value.impactDetectorAvailable
        input.crashDetectionAvailable = value.impactDetectorAvailable
        if let event = value.eventTime {
            input.eventTimeS = UInt32(clamping: Int(max(0, event.timeIntervalSince1970)))
        }
        link.sendActivity(input)
        noteSent(.activity)
    }

    // MARK: - EnvironmentState (0x1E)

    struct EnvironmentSnapshot: Equatable {
        var rssiDbm: Int?
        var linkQualityPct: Int?
        var latitude: Double
        var longitude: Double
        var sunTimes: CelestialCalculator.SunTimes?
        var moon: CelestialCalculator.Moon
    }

    private func startRssiLoop() {
        rssiTask?.cancel()
        rssiTask = Task { @MainActor [weak self] in
            while !Task.isCancelled {
                try? await Task.sleep(for: .seconds(Self.rssiInterval))
                guard !Task.isCancelled, let self, self.link.isProtocolReady else { return }
                self.link.refreshRssi()
            }
        }
    }

    private func ingest(rssi: Int) {
        latestRssi = rssi
        publishEnvironment()
    }

    private func refreshSunTimesIfNeeded(position: FixDetail) {
        let now = Date()
        let movedM: Double
        if sunTimes != nil {
            movedM = hypot(position.latitude - sunTimesReference.latitude,
                           position.longitude - sunTimesReference.longitude) * 111_000
        } else {
            movedM = .infinity
        }
        guard movedM >= Self.sunRefreshDistanceM
                || now.timeIntervalSince(sunComputedAt) >= Self.sunRefreshInterval else { return }
        sunTimesReference = (position.latitude, position.longitude)
        sunComputedAt = now
        sunTimes = CelestialCalculator.sunTimes(
            for: now, latitudeDeg: position.latitude, longitudeDeg: position.longitude)
        publishEnvironment()
    }

    private func publishEnvironment() {
        let snapshot = EnvironmentSnapshot(
            rssiDbm: latestRssi,
            linkQualityPct: latestRssi.map(Self.linkQuality(rssi:)),
            latitude: sunTimesReference.latitude,
            longitude: sunTimesReference.longitude,
            sunTimes: sunTimes,
            moon: CelestialCalculator.moon(for: Date()))
        environment = snapshot
        send(snapshot)
    }

    /// RSSI to a 0-100 score: -55 dBm or better is a solid link, -95 dBm or
    /// worse is marginal.
    static func linkQuality(rssi: Int) -> Int {
        let clamped = Double(max(-95, min(-55, rssi)))
        return Int(((clamped + 95) / 40 * 100).rounded())
    }

    private func send(_ value: EnvironmentSnapshot) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorEnvironmentInput()
        let latitude = value.latitude
        let longitude = value.longitude
        input.referenceLatitudeE6 = Self.coordinateE6(latitude)
        input.referenceLongitudeE6 = Self.coordinateE6(longitude)
        if let sun = value.sunTimes, abs(latitude) <= 90, abs(longitude) <= 180 {
            input.hasSun = true
            input.dayNumber = sun.dayNumber
            input.sunriseS = UInt32(clamping: Int(max(0, sun.sunrise.timeIntervalSince1970)))
            input.sunsetS = UInt32(clamping: Int(max(0, sun.sunset.timeIntervalSince1970)))
        }
        input.hasMoon = true
        input.moonPhase = value.moon.phase
        input.moonIlluminationPct = value.moon.illuminationPct
        if let rssi = value.rssiDbm {
            input.hasRssi = true
            input.rssiDbm = Int16(clamping: rssi)
            if let quality = value.linkQualityPct {
                input.hasLinkQuality = true
                input.linkQualityPct = UInt8(clamping: quality)
            }
        }
        link.sendEnvironment(input)
        noteSent(.environment)
    }

    // MARK: - Scaling helpers

    private static func coordinateE6(_ value: Double) -> Int32 {
        guard value.isFinite else { return 0 }
        let scaled = (value * 1_000_000).rounded()
        return Int32(min(Double(Int32.max), max(Double(Int32.min), scaled)))
    }

    private static func saturate(_ maximum: Double, _ value: Double) -> UInt16 {
        guard value.isFinite, value > 0 else { return 0 }
        return UInt16(min(maximum, value))
    }

    private static func clampI16(_ value: Double, limit: Double = 32_767) -> Int16 {
        guard value.isFinite else { return 0 }
        return Int16(max(-limit, min(limit, value)))
    }

    private static func clampI32(_ value: Double) -> Int32 {
        guard value.isFinite else { return 0 }
        return Int32(max(Double(Int32.min), min(Double(Int32.max), value)))
    }

    /// Degrees in [0, 360) to centidegrees in [0, 36000).
    private static func cdeg(_ degrees: Double) -> UInt16 {
        UInt16(min(35_999, max(0, (wrap360(degrees) * 100).rounded())))
    }

    private static func wrap360(_ degrees: Double) -> Double {
        var value = degrees.truncatingRemainder(dividingBy: 360)
        if value < 0 { value += 360 }
        return value
    }
}
