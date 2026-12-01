import SwiftUI

struct StatusRow: View {
    let title: String
    let value: String
    var detail: String? = nil

    var body: some View {
        HStack(alignment: .firstTextBaseline) {
            Text(title)
                .foregroundStyle(.secondary)
            Spacer(minLength: 12)
            VStack(alignment: .trailing, spacing: 2) {
                Text(value)
                    .font(.body.monospacedDigit())
                    .multilineTextAlignment(.trailing)
                if let detail {
                    Text(detail)
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }
            }
        }
        .accessibilityElement(children: .combine)
    }
}

struct ContentView: View {
    @ObservedObject var model: AppModel

    private var connectionColor: Color {
        switch model.connection {
        case .connected: return .green
        case .scanning, .connecting: return .orange
        case .failed: return .red
        case .idle, .bluetoothUnavailable: return .gray
        }
    }

    var body: some View {
        NavigationStack {
            List {
                Section {
                    HStack(spacing: 12) {
                        Circle()
                            .fill(connectionColor)
                            .frame(width: 12, height: 12)
                        VStack(alignment: .leading, spacing: 2) {
                            Text(model.connection.label)
                                .font(.headline)
                            Text(model.connection.isConnected ? "数据会实时推送到圆屏" : "圆屏在范围内会自动连接")
                                .font(.caption)
                                .foregroundStyle(.secondary)
                        }
                    }
                    StatusRow(title: "圆屏当前页", value: model.devicePageLabel)
                    StatusRow(
                        title: "已发送",
                        value: "\(model.sentFrames) 帧",
                        detail: model.lastSentAt.map { "最后发送 \($0.formatted(date: .omitted, time: .standard))" }
                    )
                } header: {
                    Text("连接")
                }

                Section {
                    Toggle("向圆屏发送数据", isOn: $model.streamingEnabled)
                    if model.locationDenied {
                        Label("定位权限被拒绝，请在系统设置中允许「外设数据流」使用定位", systemImage: "exclamationmark.triangle.fill")
                            .foregroundStyle(.orange)
                            .font(.footnote)
                    }
                    Picker("发送频率", selection: $model.sendInterval) {
                        ForEach(LocationSensorHub.allowedIntervals, id: \.self) { interval in
                            Text(String(format: "%.0f 秒一次", interval))
                                .tag(interval)
                        }
                    }
                    Picker("支架朝向", selection: $model.mountOrientation) {
                        ForEach(MountOrientation.allCases) { orientation in
                            Text(orientation.label)
                                .tag(orientation)
                        }
                    }
                } header: {
                    Text("数据流")
                } footer: {
                    Text("行驶中用 GPS 航迹定方向；静止时用手机罗盘，罗盘以手机顶部为前方，所以支架朝向要选对。")
                }

                Section {
                    if let sample = model.sample {
                        StatusRow(
                            title: "坐标",
                            value: String(format: "%.5f, %.5f", sample.latitude, sample.longitude),
                            detail: sample.hasFix
                                ? String(format: "水平精度 %.0f m", sample.horizontalAccuracy)
                                : String(format: "尚无有效定位（精度 %.0f m）", sample.horizontalAccuracy)
                        )
                        StatusRow(
                            title: "速度",
                            value: sample.speedMps.map { String(format: "%.1f km/h", $0 * 3.6) } ?? "—"
                        )
                        StatusRow(
                            title: "航向",
                            value: sample.headingDeg.map { String(format: "%.0f°", $0) } ?? "—",
                            detail: sample.headingSource == .none
                                ? nil
                                : String(format: "%@ · 精度 %.0f°", sample.headingSource.label, sample.headingAccuracyDeg)
                        )
                        if let altitude = model.altitude {
                            StatusRow(
                                title: "海拔",
                                value: String(format: "%d m", altitude.altitudeM),
                                detail: String(format: "爬升 %d m · 下降 %d m", altitude.ascentM, altitude.descentM)
                            )
                        }
                        StatusRow(
                            title: "海拔精度",
                            value: sample.verticalAccuracy >= 0
                                ? String(format: "± %.0f m", sample.verticalAccuracy)
                                : "—"
                        )
                    } else {
                        Text("正在等待定位…")
                            .foregroundStyle(.secondary)
                    }
                } header: {
                    Text("手机传感器")
                }

                Section {
                    Text("打开 App 即开始工作，锁屏后继续运行。圆屏会显示蓝色的定位指示条；关闭「向圆屏发送数据」可完全停止。")
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                }
            }
            .navigationTitle("外设数据流")
        }
    }
}
