import Combine
import CoreLocation
import Foundation

/// Owns the sensor hub and the round-screen link and keeps the status the UI
/// shows. Everything runs on the main actor; Core Location and Core Bluetooth
/// deliver on it too, so no extra synchronisation is needed.
@MainActor
final class AppModel: ObservableObject {
    @Published private(set) var connection = PeripheralConnection.idle
    @Published private(set) var sample: SensorSample?
    @Published private(set) var altitude: AltitudeReading?
    @Published private(set) var authorization: CLAuthorizationStatus = .notDetermined
    @Published private(set) var sentFrames = 0
    @Published private(set) var lastSentAt: Date?
    @Published private(set) var devicePage: UInt8?

    /// Master switch for the stream. Off keeps Bluetooth scanning alive but
    /// stops Core Location entirely (no blue/orange indicator, no GPS drain).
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

    private let link = PeripheralLink()
    private let hub = LocationSensorHub()

    private static let streamingKey = "PeripheralDataFlow.StreamingEnabled"
    private static let intervalKey = "PeripheralDataFlow.SendInterval"
    private static let orientationKey = "PeripheralDataFlow.MountOrientation"

    init() {
        streamingEnabled = (UserDefaults.standard.object(forKey: Self.streamingKey) as? Bool) ?? true
        let storedInterval = UserDefaults.standard.double(forKey: Self.intervalKey)
        sendInterval = LocationSensorHub.allowedIntervals.contains(storedInterval) ? storedInterval : 1.0
        mountOrientation = MountOrientation(
            rawValue: UserDefaults.standard.integer(forKey: Self.orientationKey)
        ) ?? .topForward

        link.onConnectionChange = { [weak self] value in self?.connection = value }
        link.onDevicePageChange = { [weak self] page in self?.devicePage = page }
        link.onReady = { [weak self] in
            // A fresh session is a fresh ride for the climb/descent totals.
            self?.hub.resetAltitudeSession()
            self?.sendLatestSample()
        }
        hub.onSample = { [weak self] value in
            self?.sample = value
            self?.send(value)
        }
        hub.onAltitude = { [weak self] reading in
            self?.altitude = reading
            self?.send(reading)
        }
        hub.onAuthorizationChange = { [weak self] value in self?.authorization = value }

        hub.setInterval(sendInterval)
        hub.mountOrientation = mountOrientation
        hub.setRunning(streamingEnabled)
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
    }

    private func sendLatestSample() {
        guard let sample else { return }
        send(sample)
    }

    private func send(_ value: SensorSample) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorTelemetryInput()
        input.hasFix = value.hasFix
        input.latitudeE6 = Self.coordinateE6(value.latitude)
        input.longitudeE6 = Self.coordinateE6(value.longitude)
        input.accuracyDm = Self.saturate(UInt16.max, (value.horizontalAccuracy * 10).rounded())
        input.speedDeciKPH = value.speedMps.map { Int32(($0 * 3.6 * 10).rounded()) } ?? -1
        if let heading = value.headingDeg {
            input.headingCentiDegrees = Int32((heading * 100).rounded())
            input.headingSource = value.headingSource == .magnetic ? 2 : 1
            input.headingAccuracyDeg = UInt8(min(255, max(0, value.headingAccuracyDeg.rounded())))
        } else {
            input.headingCentiDegrees = -1
        }
        link.sendTelemetry(input)
        sentFrames &+= 1
        lastSentAt = Date()
    }

    private func send(_ reading: AltitudeReading) {
        guard link.isProtocolReady else { return }
        let input = MotoSensorAltitudeInput()
        input.hasReading = true
        input.altitudeM = reading.altitudeM
        input.ascentM = reading.ascentM
        input.descentM = reading.descentM
        link.sendAltitude(input)
    }

    private static func coordinateE6(_ value: Double) -> Int32 {
        guard value.isFinite else { return 0 }
        let scaled = (value * 1_000_000).rounded()
        return Int32(min(Double(Int32.max), max(Double(Int32.min), scaled)))
    }

    private static func saturate(_ maximum: Double, _ value: Double) -> UInt16 {
        guard value.isFinite, value > 0 else { return 0 }
        return UInt16(min(maximum, value))
    }
}
