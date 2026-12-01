import CoreMotion
import Foundation

/// Three-component vector in the phone's body frame (x right, y up, z out of
/// the screen), in the units each sample documents.
struct Vec3: Equatable, Sendable {
    var x: Double
    var y: Double
    var z: Double
}

struct Quaternion: Equatable, Sendable {
    var w: Double
    var x: Double
    var y: Double
    var z: Double
}

enum ActivityKind: String, CaseIterable, Identifiable {
    case unknown
    case stationary
    case walking
    case running
    case cycling
    case automotive

    var id: String { rawValue }

    /// Wire value of ActivityKind in the shared protocol.
    var wireValue: UInt8 {
        switch self {
        case .unknown: return 0
        case .stationary: return 1
        case .walking: return 2
        case .running: return 3
        case .cycling: return 4
        case .automotive: return 5
        }
    }

    var label: String {
        switch self {
        case .unknown: return "未知"
        case .stationary: return "静止"
        case .walking: return "步行"
        case .running: return "跑步"
        case .cycling: return "骑行"
        case .automotive: return "驾车"
        }
    }
}

/// Unfiltered Core Motion data: acceleration in g, rotation rate in degrees
/// per second, magnetometer in microtesla.
struct RawMotionSample: Equatable {
    var acceleration: Vec3?
    var rotation: Vec3?
    var magnetometer: Vec3?
    var timestamp: Date
}

/// CMDeviceMotion: attitude in degrees (roll, pitch, yaw) with its unit
/// quaternion, rotation rate in degrees per second, gravity and user
/// acceleration in g.
struct FusedMotionSample: Equatable {
    var roll: Double?
    var pitch: Double?
    var yaw: Double?
    var quaternion: Quaternion?
    var rotationRate: Vec3?
    var gravity: Vec3?
    var userAcceleration: Vec3?
    var timestamp: Date
}

/// CMAltimeter: pressure in kilopascals, altitudes in metres. The relative
/// altitude is measured from the start of the session.
struct BarometerSample: Equatable {
    var pressureKPa: Double?
    var relativeAltitudeM: Double?
    var absoluteAltitudeM: Double?
    var timestamp: Date
}

/// CMPedometer totals since the session started. Cadence is steps per
/// minute; pace is seconds per metre.
struct PedometerSample: Equatable {
    var steps: Int?
    var distanceM: Double?
    var floorsAscended: Int?
    var floorsDescended: Int?
    var cadenceSpm: Double?
    var paceSecPerM: Double?
    var timestamp: Date
}

struct ActivitySample: Equatable {
    var kind: ActivityKind
    var confidencePct: Int
    var fallDetected: Bool
    var crashDetected: Bool
    var impactDetectorAvailable: Bool
    var eventTime: Date?
}

enum ImpactEvent: Equatable {
    case fall
    case crash
}

/// Detects falls and crashes from the accelerometer alone. iOS does not let a
/// third-party app read the system fall or crash detectors (those live on
/// Apple Watch / in the OS), so this is a deliberate heuristic:
/// - crash: total acceleration above 4 g at any moment (hard impact).
/// - fall: a free-fall phase (below 0.3 g for at least 80 ms) followed within
///   2 s by an impact above 2.2 g.
/// Each event starts a 60 s cooldown so one tumble reports once.
struct ImpactDetector {
    static let crashThresholdG = 4.0
    static let freeFallThresholdG = 0.3
    static let freeFallMinimum: TimeInterval = 0.08
    static let impactThresholdG = 2.2
    static let fallWindow: TimeInterval = 2.0
    static let cooldown: TimeInterval = 60.0

    private var freeFallSince: Date?
    private var lastEventAt: Date?

    mutating func reset() {
        freeFallSince = nil
        lastEventAt = nil
    }

    mutating func feed(magnitudeG: Double, at time: Date) -> ImpactEvent? {
        if let lastEventAt, time.timeIntervalSince(lastEventAt) < Self.cooldown {
            freeFallSince = nil
            return nil
        }
        if magnitudeG >= Self.crashThresholdG {
            lastEventAt = time
            freeFallSince = nil
            return .crash
        }
        if magnitudeG <= Self.freeFallThresholdG {
            if freeFallSince == nil { freeFallSince = time }
            return nil
        }
        defer {
            if magnitudeG > Self.freeFallThresholdG * 2 { freeFallSince = nil }
        }
        if let since = freeFallSince,
           time.timeIntervalSince(since) >= Self.freeFallMinimum,
           time.timeIntervalSince(since) <= Self.fallWindow,
           magnitudeG >= Self.impactThresholdG
        {
            lastEventAt = time
            freeFallSince = nil
            return .fall
        }
        return nil
    }
}

/// Core Motion hub: raw accelerometer/gyro/magnetometer, fused device
/// motion, barometer, pedometer and activity classification. Everything is
/// delivered on the main actor so the app model can forward frames without
/// extra synchronisation. Motion & Fitness authorisation is required for the
/// pedometer, the activity manager and (on recent iOS) the altimeter.
@MainActor
final class MotionSensorHub: NSObject {
    static let allowedRatesHz: [Double] = [1, 5, 10, 20]

    var onRaw: ((RawMotionSample) -> Void)?
    var onFused: ((FusedMotionSample) -> Void)?
    var onBarometer: ((BarometerSample) -> Void)?
    var onPedometer: ((PedometerSample) -> Void)?
    var onActivity: ((ActivitySample) -> Void)?

    private(set) var rateHz: Double = 5
    private(set) var running = false
    private(set) var motionAuthorized = false
    private(set) var barometerAvailable = CMAltimeter.isRelativeAltitudeAvailable()
    private(set) var absoluteAltitudeAvailable = CMAltimeter.isAbsoluteAltitudeAvailable()
    private(set) var pedometerAvailable = CMPedometer.isStepCountingAvailable()
    private(set) var activityAvailable = CMMotionActivityManager.isActivityAvailable()

    private let manager = CMMotionManager()
    private let altimeter = CMAltimeter()
    private let pedometer = CMPedometer()
    private let activityManager = CMMotionActivityManager()
    private var sessionStartedAt = Date()
    private var detector = ImpactDetector()
    private var latestActivity = ActivitySample(
        kind: .unknown, confidencePct: 0, fallDetected: false,
        crashDetected: false, impactDetectorAvailable: true, eventTime: nil)
    private var lastPedometerEmit = Date.distantPast

    func setRate(_ hz: Double) {
        guard Self.allowedRatesHz.contains(hz), hz != rateHz else { return }
        rateHz = hz
        if running { startMotionUpdates() }
    }

    func setRunning(_ value: Bool) {
        guard value != running else { return }
        running = value
        if value {
            sessionStartedAt = Date()
            detector.reset()
            startMotionUpdates()
            startBarometer()
            startPedometer()
            startActivity()
        } else {
            stopAll()
        }
    }

    /// A new link session is a new ride: pedometer totals restart and the
    /// impact detector forgets its cooldown.
    func resetSession() {
        sessionStartedAt = Date()
        detector.reset()
        latestActivity.fallDetected = false
        latestActivity.crashDetected = false
        latestActivity.eventTime = nil
        if running { startPedometer() }
    }

    private func stopAll() {
        manager.stopDeviceMotionUpdates()
        manager.stopAccelerometerUpdates()
        manager.stopGyroUpdates()
        manager.stopMagnetometerUpdates()
        altimeter.stopRelativeAltitudeUpdates()
        altimeter.stopAbsoluteAltitudeUpdates()
        pedometer.stopPedometerUpdates()
        activityManager.stopActivityUpdates()
    }

    // MARK: - Device motion and raw sensors

    private func startMotionUpdates() {
        let interval = 1.0 / rateHz
        manager.stopDeviceMotionUpdates()
        manager.stopAccelerometerUpdates()
        manager.stopGyroUpdates()
        manager.stopMagnetometerUpdates()
        guard manager.isDeviceMotionAvailable else { return }
        manager.deviceMotionUpdateInterval = interval
        manager.accelerometerUpdateInterval = interval
        manager.gyroUpdateInterval = interval
        manager.magnetometerUpdateInterval = interval
        if manager.isAccelerometerAvailable { manager.startAccelerometerUpdates() }
        if manager.isGyroAvailable { manager.startGyroUpdates() }
        if manager.isMagnetometerAvailable { manager.startMagnetometerUpdates() }
        manager.startDeviceMotionUpdates(to: .main) { [weak self] motion, _ in
            guard let self, let motion else { return }
            self.ingest(motion)
        }
    }

    private func ingest(_ motion: CMDeviceMotion) {
        // CMDeviceMotion.timestamp is uptime, not a wall-clock date; the
        // sample carries wall time because that is what the link reports.
        let time = Date()
        let radians = 180.0 / Double.pi

        var raw = RawMotionSample(timestamp: time)
        if let a = manager.accelerometerData {
            raw.acceleration = Vec3(x: a.acceleration.x, y: a.acceleration.y, z: a.acceleration.z)
        }
        if let g = manager.gyroData {
            raw.rotation = Vec3(x: g.rotationRate.x * radians, y: g.rotationRate.y * radians,
                                z: g.rotationRate.z * radians)
        }
        if let m = manager.magnetometerData {
            raw.magnetometer = Vec3(x: m.field.x, y: m.field.y, z: m.field.z)
        }

        var fused = FusedMotionSample(timestamp: time)
        let attitude = motion.attitude
        fused.roll = attitude.roll * radians
        fused.pitch = attitude.pitch * radians
        fused.yaw = attitude.yaw * radians
        let q = attitude.quaternion
        fused.quaternion = Quaternion(w: q.w, x: q.x, y: q.y, z: q.z)
        fused.rotationRate = Vec3(x: motion.rotationRate.x * radians, y: motion.rotationRate.y * radians,
                                  z: motion.rotationRate.z * radians)
        fused.gravity = Vec3(x: motion.gravity.x, y: motion.gravity.y, z: motion.gravity.z)
        fused.userAcceleration = Vec3(x: motion.userAcceleration.x, y: motion.userAcceleration.y,
                                      z: motion.userAcceleration.z)

        // Impact detection uses the raw acceleration including gravity so a
        // free fall reads near 0 g and a hit reads several g.
        if let a = raw.acceleration {
            let magnitude = (a.x * a.x + a.y * a.y + a.z * a.z).squareRoot()
            if let event = detector.feed(magnitudeG: magnitude, at: Date()) {
                recordImpact(event)
            }
        }

        onRaw?(raw)
        onFused?(fused)
    }

    private func recordImpact(_ event: ImpactEvent) {
        latestActivity.fallDetected = event == .fall
        latestActivity.crashDetected = event == .crash
        latestActivity.eventTime = Date()
        onActivity?(latestActivity)
    }

    // MARK: - Barometer

    private func startBarometer() {
        guard barometerAvailable else { return }
        altimeter.startRelativeAltitudeUpdates(to: .main) { [weak self] data, _ in
            guard let self, let data else { return }
            var sample = BarometerSample(timestamp: Date())
            sample.pressureKPa = data.pressure.doubleValue
            sample.relativeAltitudeM = data.relativeAltitude.doubleValue
            if self.absoluteAltitudeAvailable, let absolute = self.latestAbsoluteAltitudeM {
                sample.absoluteAltitudeM = absolute
            }
            self.onBarometer?(sample)
        }
        guard absoluteAltitudeAvailable else { return }
        altimeter.startAbsoluteAltitudeUpdates(to: .main) { [weak self] data, _ in
            guard let data else { return }
            self?.latestAbsoluteAltitudeM = data.altitude.doubleValue
        }
    }

    private var latestAbsoluteAltitudeM: Double?

    // MARK: - Pedometer

    private func startPedometer() {
        guard pedometerAvailable else { return }
        pedometer.stopPedometerUpdates()
        pedometer.startActivityUpdates(from: sessionStartedAt) { [weak self] data in
            guard let self, let data else { return }
            let now = Date()
            // CMPedometer can call back many times a second; one frame a
            // second is what the link and the display want.
            guard now.timeIntervalSince(self.lastPedometerEmit) >= 1.0 else { return }
            self.lastPedometerEmit = now
            var sample = PedometerSample(timestamp: now)
            sample.steps = data.numberOfSteps.intValue
            sample.distanceM = data.distance?.doubleValue
            sample.floorsAscended = data.floorsAscended?.intValue
            sample.floorsDescended = data.floorsDescended?.intValue
            if let cadence = data.currentCadence?.doubleValue, cadence > 0 {
                sample.cadenceSpm = cadence * 60.0
            }
            if let pace = data.currentPace?.doubleValue, pace > 0 {
                sample.paceSecPerM = pace
            }
            self.onPedometer?(sample)
        }
    }

    // MARK: - Activity

    private func startActivity() {
        guard activityAvailable else { return }
        activityManager.startActivityUpdates(to: .main) { [weak self] activity in
            guard let self, let activity else { return }
            var kind = ActivityKind.unknown
            if activity.automotive.boolValue {
                kind = .automotive
            } else if activity.cycling.boolValue {
                kind = .cycling
            } else if activity.running.boolValue {
                kind = .running
            } else if activity.walking.boolValue {
                kind = .walking
            } else if activity.stationary.boolValue {
                kind = .stationary
            }
            var sample = self.latestActivity
            sample.kind = kind
            switch activity.confidence {
            case .high: sample.confidencePct = 100
            case .medium: sample.confidencePct = 66
            case .low: sample.confidencePct = 33
            @unknown default: sample.confidencePct = 33
            }
            sample.impactDetectorAvailable = true
            self.latestActivity = sample
            self.onActivity?(sample)
        }
    }
}
