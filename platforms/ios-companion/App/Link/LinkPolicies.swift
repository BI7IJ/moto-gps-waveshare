import Foundation

/// Pacing rules copied verbatim from the MOTO GPS app's central so the sensor
/// app's writes behave identically on the same ESP32 receive queue.

enum BLEWritePumpAction: Equatable {
    case idle
    case wait(milliseconds: UInt64)
    case sendOne
}

enum BLEWritePumpPolicy {
    static func action(
        pendingFrameCount: Int,
        canSend: Bool,
        nowMs: UInt64,
        lastSendMs: UInt64,
        pacingMs: UInt64
    ) -> BLEWritePumpAction {
        guard pendingFrameCount > 0 else { return .idle }
        let nextAllowed = lastSendMs &+ pacingMs
        if lastSendMs != 0, nowMs < nextAllowed {
            return .wait(milliseconds: nextAllowed - nowMs)
        }
        return canSend ? .sendOne : .idle
    }
}

/// Only elapsed time between app events may leave the phone. Keep the system
/// uptime used for local watchdogs out of the BLE heartbeat payload.
struct BLESessionHeartbeatClock {
    private var session: (id: UInt32, startedAtMs: UInt64)?

    mutating func begin(sessionID: UInt32, nowMs: UInt64) {
        session = (sessionID, nowMs)
    }

    mutating func reset() { session = nil }

    func elapsedMs(sessionID: UInt32, nowMs: UInt64) -> UInt32? {
        guard let session, session.id == sessionID else { return nil }
        let elapsed = nowMs >= session.startedAtMs ? nowMs - session.startedAtMs : 0
        return UInt32(truncatingIfNeeded: elapsed)
    }
}

/// Each teardown gets one bounded deadline; cancelling it also invalidates a
/// timeout already queued on the main actor.
struct BLETransportTeardown {
    static let timeoutMs: UInt64 = 2_000
    private var generation: UInt64 = 0
    private(set) var pendingGeneration: UInt64?

    var isWaiting: Bool { pendingGeneration != nil }

    mutating func begin() -> UInt64? {
        guard !isWaiting else { return nil }
        generation &+= 1
        pendingGeneration = generation
        return generation
    }

    mutating func cancel() {
        pendingGeneration = nil
    }

    mutating func consumeTimeout(generation: UInt64) -> Bool {
        guard pendingGeneration == generation else { return false }
        pendingGeneration = nil
        return true
    }
}

enum SensorCommandDisposition: UInt8 {
    case accepted = 0
    case unsupported = 1
    case invalidState = 2
    case failed = 3
    case duplicate = 4
}

/// What the user sees for the link. Mirrors the MOTO GPS app's states.
enum PeripheralConnection: Equatable {
    case idle
    case bluetoothUnavailable
    case scanning
    case connecting(name: String)
    case connected(name: String)
    case failed(message: String)

    var label: String {
        switch self {
        case .idle: return "未连接"
        case .bluetoothUnavailable: return "蓝牙不可用"
        case .scanning: return "正在搜索圆屏…"
        case .connecting: return "正在握手…"
        case .connected(let name): return "已连接 \(name)"
        case .failed(let message): return "连接失败：\(message)"
        }
    }

    var isConnected: Bool {
        if case .connected = self { return true }
        return false
    }
}
