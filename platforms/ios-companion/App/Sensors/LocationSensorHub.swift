import CoreLocation
import Foundation

/// How the phone is mounted on the handlebar. Core Location's compass heading
/// is measured from the top of the phone; the sensor hub rotates it back to
/// the bike's forward direction so a landscape mount does not read 90° off.
enum MountOrientation: Int, CaseIterable, Identifiable {
    case topForward = 0
    case topLeft = 90
    case topBackward = 180
    case topRight = 270

    var id: Int { rawValue }

    /// Clockwise angle of the phone's top relative to the bike's front.
    var offsetDeg: Double { Double(rawValue) }

    var label: String {
        switch self {
        case .topForward: return "竖放，顶部朝前"
        case .topLeft: return "横放，顶部朝左"
        case .topBackward: return "倒放，顶部朝后"
        case .topRight: return "横放，顶部朝右"
        }
    }
}

enum HeadingSourceKind: String {
    case none
    case gnssCourse
    case magnetic

    var label: String {
        switch self {
        case .none: return "无"
        case .gnssCourse: return "GPS 航迹"
        case .magnetic: return "磁力罗盘"
        }
    }
}

/// Everything one idle sensor frame carries, in the units the UI shows.
struct SensorSample: Equatable {
    var latitude: Double
    var longitude: Double
    var horizontalAccuracy: Double
    var hasFix: Bool
    var speedMps: Double?
    var headingDeg: Double?
    var headingSource: HeadingSourceKind
    var headingAccuracyDeg: Double
    var verticalAccuracy: Double
    var timestamp: Date
}

/// Collects GNSS position/speed/course and the phone compass, and publishes
/// one coherent sample per send interval. Runs with background location so the
/// stream survives screen lock; Core Bluetooth's background mode keeps the link.
@MainActor
final class LocationSensorHub: NSObject {
    /// A fix worse than this is not a fix: the weather page would resolve the
    /// wrong city and the compass has no trustworthy speed.
    static let maximumFixAccuracyM: Double = 500
    /// Core Location course is undefined below walking pace; below this the
    /// compass takes over so a parked bike still points north.
    static let courseMinimumSpeedMps: Double = 1.5
    /// Near steel and magnets the compass reports poor accuracy; rather than
    /// send a wrong heading, report none and let the device hold its gyro.
    static let maximumHeadingAccuracyDeg: Double = 45
    /// GNSS altitude wanders; anything worse is hidden on the round screen.
    static let maximumVerticalAccuracyM: Double = 50
    static let allowedIntervals: [Double] = [1.0, 2.0]

    var onSample: ((SensorSample) -> Void)?
    /// Emitted at most once per second by the altitude tracker (median of five
    /// fixes, 3 m deadband on climb/descent).
    var onAltitude: ((AltitudeReading) -> Void)?
    var onAuthorizationChange: ((CLAuthorizationStatus) -> Void)?

    private(set) var authorization: CLAuthorizationStatus = .notDetermined
    private(set) var interval: TimeInterval = 1.0
    var mountOrientation: MountOrientation = .topForward {
        didSet { publishSample() }
    }

    private let manager = CLLocationManager()
    private var latestHeading: CLHeading?
    private var latestLocation: CLLocation?
    private var running = false
    private var sendTask: Task<Void, Never>?
    private var altitudeTracker = AltitudeTracker()
    private var lastAcceptedAltitudeAt: TimeInterval = -.infinity

    override init() {
        super.init()
        manager.delegate = self
        manager.activityType = .automotiveNavigation
        manager.desiredAccuracy = kCLLocationAccuracyBestForNavigation
        manager.distanceFilter = kCLDistanceFilterNone
        // Keep the radio feed at 1 Hz without forcing GPS to its fastest cadence.
        manager.headingFilter = 2
        manager.headingOrientation = .portrait
        // The stream must survive screen lock and app switching.
        manager.allowsBackgroundLocationUpdates = true
        manager.pausesLocationUpdatesAutomatically = false
        manager.showsBackgroundLocationIndicator = true
    }

    func setRunning(_ value: Bool) {
        guard value != running else { return }
        running = value
        if value {
            switch manager.authorizationStatus {
            case .notDetermined:
                manager.requestWhenInUseAuthorization()
            case .authorizedAlways, .authorizedWhenInUse:
                startUpdates()
            case .restricted, .denied:
                break
            @unknown default:
                break
            }
        } else {
            stopUpdates()
        }
    }

    func setInterval(_ seconds: TimeInterval) {
        guard Self.allowedIntervals.contains(seconds), seconds != interval else { return }
        interval = seconds
        if running { startSendLoop() }
    }

    /// Climb/descent totals are per ride; the app resets them when the link
    /// comes up so a reconnect does not keep the previous ride's numbers.
    func resetAltitudeSession() {
        altitudeTracker.reset()
    }

    private func startUpdates() {
        manager.startUpdatingLocation()
        manager.startUpdatingHeading()
        startSendLoop()
        if let latestLocation { ingest(location: latestLocation) }
    }

    private func stopUpdates() {
        manager.stopUpdatingLocation()
        manager.stopUpdatingHeading()
        sendTask?.cancel()
        sendTask = nil
    }

    private func startSendLoop() {
        sendTask?.cancel()
        let interval = interval
        sendTask = Task { @MainActor [weak self] in
            while !Task.isCancelled {
                try? await Task.sleep(for: .seconds(interval))
                guard !Task.isCancelled, let self, self.running else { return }
                self.publishSample()
            }
        }
    }

    private func ingest(location: CLLocation) {
        latestLocation = location
        let verticalAccuracy = location.verticalAccuracy
        if verticalAccuracy >= 0, verticalAccuracy <= Self.maximumVerticalAccuracyM {
            // The tracker is fed at most once per second so its median window
            // spans about five seconds of fixes.
            if location.timestamp.timeIntervalSince1970 - lastAcceptedAltitudeAt >= 1.0 {
                lastAcceptedAltitudeAt = location.timestamp.timeIntervalSince1970
                if let reading = altitudeTracker.accept(
                    altitudeM: location.altitude,
                    at: location.timestamp.timeIntervalSince1970
                ) {
                    onAltitude?(reading)
                }
            }
        }
    }

    private func publishSample() {
        guard running else { return }
        let location = latestLocation
        let heading = latestHeading
        let horizontalAccuracy = location?.horizontalAccuracy ?? -1
        let hasFix = horizontalAccuracy >= 0 && horizontalAccuracy <= Self.maximumFixAccuracyM

        var speedMps: Double? = nil
        if let location, location.speed >= 0, location.speedAccuracy >= 0 {
            speedMps = location.speed
        }

        // While moving, the GNSS course is absolute and immune to magnets;
        // parked or slow, only the phone compass knows where north is.
        var headingDeg: Double? = nil
        var source = HeadingSourceKind.none
        var headingAccuracy = 0.0
        if let location, let speedMps, speedMps >= Self.courseMinimumSpeedMps,
           location.course >= 0
        {
            headingDeg = location.course
            source = .gnssCourse
            let courseAccuracy = location.courseAccuracy
            headingAccuracy = courseAccuracy >= 0 ? min(courseAccuracy, 255) : 15
        } else if let heading, heading.headingAccuracy >= 0,
                  heading.headingAccuracy <= Self.maximumHeadingAccuracyDeg
        {
            let reported = heading.trueHeading >= 0 ? heading.trueHeading : heading.magneticHeading
            headingDeg = (reported + mountOrientation.offsetDeg).truncatingRemainder(dividingBy: 360)
            if let value = headingDeg, value < 0 { headingDeg = value + 360 }
            source = .magnetic
            headingAccuracy = heading.headingAccuracy
        }

        let sample = SensorSample(
            latitude: location?.coordinate.latitude ?? 0,
            longitude: location?.coordinate.longitude ?? 0,
            horizontalAccuracy: horizontalAccuracy,
            hasFix: hasFix,
            speedMps: speedMps,
            headingDeg: headingDeg,
            headingSource: source,
            headingAccuracyDeg: headingAccuracy,
            verticalAccuracy: location?.verticalAccuracy ?? -1,
            timestamp: Date()
        )
        onSample?(sample)
    }
}

extension LocationSensorHub: @preconcurrency CLLocationManagerDelegate {
    func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
        authorization = manager.authorizationStatus
        onAuthorizationChange?(authorization)
        guard running else { return }
        switch manager.authorizationStatus {
        case .authorizedAlways, .authorizedWhenInUse:
            startUpdates()
        default:
            break
        }
    }

    func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        guard let newest = locations.last else { return }
        ingest(location: newest)
    }

    func locationManager(_ manager: CLLocationManager, didUpdateHeading newHeading: CLHeading) {
        latestHeading = newHeading
    }

    func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {
        // Position best effort: the next fix replaces the failure. The sample
        // builder already reports "no fix" while accuracy is invalid.
    }
}
