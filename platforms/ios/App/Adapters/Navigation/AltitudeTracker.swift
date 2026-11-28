import Foundation

/// Altitude as it is shown on the round screen.
struct AltitudeReading: Equatable, Sendable {
    let altitudeM: Int16
    let ascentM: UInt16
    let descentM: UInt16
}

/// Turns the noisy GNSS altitude stream into a number a rider can read.
///
/// Two problems are handled here rather than on the terminal:
/// 1. GNSS altitude wanders by several metres between fixes even when standing
///    still, so the displayed value is the median of the last five samples.
/// 2. Session climb/descent must not accumulate that noise, so totals only move
///    after the smoothed value leaves a 3 m deadband measured from the last
///    accepted anchor.
struct AltitudeTracker {
    /// The protocol carries one write per second; faster updates only burn
    /// radio time and battery without changing what the rider can read.
    static let emitInterval: TimeInterval = 1.0

    private static let windowSize = 5
    private static let deadbandM = 3.0
    private static let minimumAltitudeM = -1200.0
    private static let maximumAltitudeM = 9000.0

    private var window: [Double] = []
    private var anchorM: Double?
    private var ascentM = 0.0
    private var descentM = 0.0
    private var lastEmittedAt: TimeInterval = -.infinity

    mutating func reset() {
        window.removeAll(keepingCapacity: true)
        anchorM = nil
        ascentM = 0
        descentM = 0
        lastEmittedAt = -.infinity
    }

    /// Returns a reading at most once per `emitInterval`, or nil when the fix
    /// is unusable or the previous reading is still fresh.
    mutating func accept(altitudeM rawAltitudeM: Double,
                         at time: TimeInterval) -> AltitudeReading? {
        guard rawAltitudeM.isFinite else { return nil }
        let altitudeM = min(max(rawAltitudeM, Self.minimumAltitudeM),
                            Self.maximumAltitudeM)

        window.append(altitudeM)
        if window.count > Self.windowSize {
            window.removeFirst()
        }
        let smoothedM = window.sorted()[window.count / 2]

        if let anchor = anchorM {
            let deltaM = smoothedM - anchor
            if deltaM >= Self.deadbandM {
                ascentM += deltaM
                anchorM = smoothedM
            } else if deltaM <= -Self.deadbandM {
                descentM += -deltaM
                anchorM = smoothedM
            }
        } else {
            anchorM = smoothedM
        }

        guard time - lastEmittedAt >= Self.emitInterval else { return nil }
        lastEmittedAt = time
        return AltitudeReading(
            altitudeM: Int16(clamping: Int(smoothedM.rounded())),
            ascentM: UInt16(clamping: Int(ascentM.rounded())),
            descentM: UInt16(clamping: Int(descentM.rounded()))
        )
    }
}
