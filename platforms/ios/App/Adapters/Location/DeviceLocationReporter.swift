import CoreLocation

/// Reports a coarse WGS-84 fix to the round display while the phone is
/// connected but no route is active, so the weather page resolves the rider's
/// city from the phone's own GNSS instead of the hotspot's carrier IP.
/// Navigation keeps its separate best-for-navigation CLLocationManager; this
/// source only fills the idle gap and stops as soon as a route starts.
@MainActor
final class DeviceLocationReporter: NSObject {
    /// Shorter than the device's ten-minute fix lifetime, so a single dropped
    /// frame never lets the device fall back to IP location.
    static let minimumIntervalS: TimeInterval = 5 * 60
    /// City-level accuracy is enough for a local forecast; anything looser is
    /// discarded rather than resolving the wrong city.
    static let maximumAcceptedAccuracyM: CLLocationAccuracy = 5_000

    private let manager = CLLocationManager()
    private var running = false
    private var lastSentAt = Date.distantPast

    /// latitude, longitude, horizontal accuracy in metres.
    var onFix: ((Double, Double, Double) -> Void)?

    override init() {
        super.init()
        manager.delegate = self
        manager.activityType = .otherNavigation
        manager.desiredAccuracy = kCLLocationAccuracyKilometer
        manager.distanceFilter = 1_000
    }

    /// Starts or stops reporting. Call whenever the device connection or the
    /// navigation state changes; repeated calls with the same value are free.
    func setRunning(_ value: Bool) {
        guard value != running else { return }
        running = value
        if value {
            switch manager.authorizationStatus {
            case .notDetermined:
                manager.requestWhenInUseAuthorization()
            case .authorizedAlways, .authorizedWhenInUse:
                manager.startUpdatingLocation()
            case .restricted, .denied:
                break
            @unknown default:
                break
            }
        } else {
            manager.stopUpdatingLocation()
        }
    }

    private func push(_ location: CLLocation) {
        guard running,
              location.horizontalAccuracy >= 0,
              location.horizontalAccuracy <= Self.maximumAcceptedAccuracyM
        else { return }
        let now = Date()
        guard now.timeIntervalSince(lastSentAt) >= Self.minimumIntervalS else { return }
        lastSentAt = now
        onFix?(
            location.coordinate.latitude,
            location.coordinate.longitude,
            location.horizontalAccuracy
        )
    }
}

extension DeviceLocationReporter: @preconcurrency CLLocationManagerDelegate {
    func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
        guard running else { return }
        switch manager.authorizationStatus {
        case .authorizedAlways, .authorizedWhenInUse:
            manager.startUpdatingLocation()
        default:
            break
        }
    }

    func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        for location in locations { push(location) }
    }

    func locationManager(_ manager: CLLocationManager, didFailWithError error: Error) {
        // A city-level fix is best effort; the device keeps its IP fallback.
    }
}
