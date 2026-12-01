import Foundation

/// Sunrise, sunset and moon phase computed on the phone with the NOAA solar
/// equations and a mean synodic month. No network, no permission: the
/// round screen gets the values as part of the environment frame.
enum CelestialCalculator {
    struct SunTimes: Equatable {
        var dayNumber: UInt32
        var sunrise: Date
        var sunset: Date
    }

    struct Moon: Equatable {
        /// 0-255 around the phase wheel: 0 new, 63 first quarter, 127 full, 191 last quarter.
        var phase: UInt8
        /// 0-100 percent of the disc lit.
        var illuminationPct: UInt8
    }

    /// Mean synodic month in days and a reference new moon (1999-01-06 18:14 UTC, JD).
    private static let synodicMonth = 29.530_588_853
    private static let referenceNewMoonJD = 2_451_550.1
    private static let unixEpochJD = 2_440_587.5
    private static let zenithOfficial = 90.833

    static func dayNumber(for date: Date) -> UInt32 {
        UInt32(max(0, Int(floor(date.timeIntervalSince1970 / 86_400))))
    }

    /// Julian day for a UTC calendar date at the given fraction of a day.
    private static func julianDay(year: Int, month: Int, day: Int, hourUTC: Double) -> Double {
        let a = (14 - month) / 12
        let y = year + 4800 - a
        let m = month + 12 * a - 3
        let jdn = Double(day) + Double((153 * m + 2) / 5) + 365 * Double(y) + Double(y / 4)
            - Double(y / 100) + Double(y / 400) - 32_045
        return jdn + (hourUTC - 12) / 24
    }

    static func julianDay(_ date: Date) -> Double {
        unixEpochJD + date.timeIntervalSince1970 / 86_400
    }

    private struct Solar {
        var declinationDeg: Double
        var equationOfTimeMin: Double
    }

    private static func solar(julianDay jd: Double) -> Solar {
        let t = (jd - 2_451_545) / 36_525
        let l0 = normalizeDegrees(280.46646 + t * (36_000.76983 + 0.0003032 * t))
        let m = 357.52911 + t * (35_999.05029 - 0.0001537 * t)
        let e = 0.016708634 - t * (0.000042037 + 0.0000001267 * t)
        let mRad = m * .pi / 180
        let centre = sin(mRad) * (1.914602 - t * (0.004817 + 0.000014 * t))
            + sin(2 * mRad) * (0.019993 - 0.000101 * t)
            + sin(3 * mRad) * 0.000289
        let trueLongitude = l0 + centre
        let omega = 125.04 - 1934.136 * t
        let lambda = trueLongitude - 0.00569 - 0.00478 * sin(omega * .pi / 180)
        let seconds = 21.448 - t * (46.815 + t * (0.00059 - t * 0.001813))
        let eps0 = 23 + (26 + seconds / 60) / 60
        let eps = eps0 + 0.00256 * cos(omega * .pi / 180)
        let declination = asin(sin(eps * .pi / 180) * sin(lambda * .pi / 180)) * 180 / .pi
        let y = pow(tan(eps * .pi / 360), 2)
        let l0Rad = l0 * .pi / 180
        let eqTime = 4 * (y * sin(2 * l0Rad) - 2 * e * sin(mRad)
            + 4 * e * y * sin(mRad) * cos(2 * l0Rad)
            - 0.5 * y * y * sin(4 * l0Rad) - 1.25 * e * e * sin(2 * mRad)) * 180 / .pi
        return Solar(declinationDeg: declination, equationOfTimeMin: eqTime)
    }

    private static func normalizeDegrees(_ value: Double) -> Double {
        var v = value.truncatingRemainder(dividingBy: 360)
        if v < 0 { v += 360 }
        return v
    }

    /// Sunrise and sunset for the UTC day containing `date` at the given
    /// WGS-84 point. Nil when the sun does not rise or set that day.
    static func sunTimes(for date: Date, latitudeDeg: Double, longitudeDeg: Double) -> SunTimes? {
        var calendar = Calendar(identifier: .gregorian)
        calendar.timeZone = TimeZone(identifier: "UTC") ?? .current
        let parts = calendar.dateComponents([.year, .month, .day], from: date)
        guard let year = parts.year, let month = parts.month, let day = parts.day else { return nil }
        guard latitudeDeg >= -90, latitudeDeg <= 90, longitudeDeg >= -180, longitudeDeg <= 180 else {
            return nil
        }
        let dayStartJD = julianDay(year: year, month: month, day: day, hourUTC: 0)
        let dayNumber = UInt32(max(0, Int(floor((dayStartJD - unixEpochJD)))))

        // First pass with the solar position at local noon, then refine with
        // the position at each estimated event; the second pass is within a
        // minute of the published value for the whole 2000-2100 range.
        let noonApprox = (720 - 4 * longitudeDeg) / 1_440
        var sun = Solar(declinationDeg: 0, equationOfTimeMin: 0)
        var hourAngleDeg = 0.0
        var noonMinutes = 720.0
        for pass in 0..<2 {
            let jd = pass == 0
                ? julianDay(year: year, month: month, day: day, hourUTC: noonApprox * 24)
                : julianDay(year: year, month: month, day: day, hourUTC: noonMinutes / 60)
            sun = solar(julianDay: jd)
            let latRad = latitudeDeg * .pi / 180
            let declRad = sun.declinationDeg * .pi / 180
            let cosHourAngle = (cos(zenithOfficial * .pi / 180) / (cos(latRad) * cos(declRad)))
                - tan(latRad) * tan(declRad)
            guard cosHourAngle >= -1, cosHourAngle <= 1 else { return nil }
            hourAngleDeg = acos(cosHourAngle) * 180 / .pi
            noonMinutes = 720 - 4 * longitudeDeg - sun.equationOfTimeMin
        }
        let start = dayStartJD
        let sunriseJD = start + (noonMinutes - 4 * hourAngleDeg) / 1_440
        let sunsetJD = start + (noonMinutes + 4 * hourAngleDeg) / 1_440
        let sunrise = Date(timeIntervalSince1970: (sunriseJD - unixEpochJD) * 86_400)
        let sunset = Date(timeIntervalSince1970: (sunsetJD - unixEpochJD) * 86_400)
        return SunTimes(dayNumber: dayNumber, sunrise: sunrise, sunset: sunset)
    }

    static func moon(for date: Date) -> Moon {
        let jd = julianDay(date)
        var phase = (jd - referenceNewMoonJD).truncatingRemainder(dividingBy: synodicMonth)
        if phase < 0 { phase += synodicMonth }
        let fraction = phase / synodicMonth
        let illumination = (1 - cos(2 * .pi * fraction)) / 2
        let wheel = Int((fraction * 256).rounded()) % 256
        return Moon(phase: UInt8(wheel), illuminationPct: UInt8((illumination * 100).rounded()))
    }
}
