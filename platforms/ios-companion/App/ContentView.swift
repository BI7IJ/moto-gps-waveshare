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

private func fmt(_ value: Double?, _ format: String) -> String {
    guard let value, value.isFinite else { return "—" }
    return String(format: format, value)
}

private func fmt(_ value: Int?, _ suffix: String = "") -> String {
    guard let value else { return "—" }
    return "\(value)\(suffix)"
}

private func fmt(_ value: Double?, _ format: String, unit: String) -> String {
    guard let value, value.isFinite else { return "—" }
    return String(format: format, value) + " " + unit
}

private func fmt(_ vector: Vec3?, _ format: String, unit: String) -> String {
    guard let vector else { return "—" }
    return String(format: "[\(format) \(format) \(format)] %@", vector.x, vector.y, vector.z, unit)
}

private func timeString(_ date: Date?) -> String {
    guard let date else { return "—" }
    let formatter = DateFormatter()
    formatter.dateFormat = "HH:mm"
    return formatter.string(from: date)
}

private func moonName(_ phase: UInt8) -> String {
    switch phase {
    case 0..<16, 240...255: return "新月"
    case 16...48: return "峨眉月"
    case 49...79: return "上弦月"
    case 80...112: return "盈凸月"
    case 113...144: return "满月"
    case 145...176: return "亏凸月"
    case 177...208: return "下弦月"
    default: return "残月"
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
                    if let environment = model.environment, let rssi = environment.rssiDbm {
                        StatusRow(
                            title: "蓝牙链路",
                            value: "\(rssi) dBm",
                            detail: environment.linkQualityPct.map { "质量 \($0)%" }
                        )
                    }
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
                    Toggle("发送原始运动与融合姿态", isOn: $model.motionStreamEnabled)
                    Picker("运动帧频率", selection: $model.motionRateHz) {
                        ForEach(MotionSensorHub.allowedRatesHz, id: \.self) { rate in
                            Text(String(format: "%.0f Hz", rate))
                                .tag(rate)
                        }
                    }
                    .disabled(!model.motionStreamEnabled)
                } header: {
                    Text("数据流")
                } footer: {
                    Text("行驶中用 GPS 航迹定方向；静止时用手机罗盘，罗盘以手机顶部为前方，所以支架朝向要选对。运动帧频率越高，蓝牙流量和耗电越大。")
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
                                title: "GPS 海拔",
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
                    Text("骑行动态")
                }

                Section {
                    if let fix = model.fixDetail {
                        StatusRow(title: "定位来源", value: fix.source.label,
                                  detail: String(format: "定位时间 %@", fix.timestamp.formatted(date: .omitted, time: .standard)))
                        StatusRow(title: "真航向", value: fmt(fix.trueHeadingDeg, "%.1f°"),
                                  detail: fmt(fix.headingAccuracyDeg, "精度 %.0f°"))
                        StatusRow(title: "磁航向", value: fmt(fix.magneticHeadingDeg, "%.1f°"))
                        StatusRow(title: "三轴磁场", value: fmt(fix.magneticField, "%.1f", unit: "µT"))
                        StatusRow(title: "航迹角", value: fmt(fix.courseDeg, "%.1f°"),
                                  detail: fmt(fix.courseAccuracyDeg, "精度 ±%.1f°"))
                        StatusRow(title: "速度精度", value: fmt(fix.speedAccuracyMps, "± %.1f m/s"))
                        StatusRow(title: "垂直精度", value: fmt(fix.verticalAccuracyM, "± %.0f m"))
                        StatusRow(title: "楼层", value: fmt(fix.floor))
                    } else {
                        Text("正在等待定位…")
                            .foregroundStyle(.secondary)
                    }
                } header: {
                    Text("定位详情")
                } footer: {
                    Text("iOS 不直接告诉 App 定位来自 GNSS、Wi-Fi 还是基站，这里的来源是按水平精度推断的；「模拟」「外接配件」两项是系统明确给出的。楼层只在支持室内定位的场所有值。")
                }

                Section {
                    StatusRow(title: "加速度", value: fmt(model.rawMotion?.acceleration, "%.3f", unit: "g"))
                    StatusRow(title: "陀螺仪", value: fmt(model.rawMotion?.rotation, "%.1f", unit: "°/s"))
                    StatusRow(title: "磁力计", value: fmt(model.rawMotion?.magnetometer, "%.1f", unit: "µT"))
                } header: {
                    Text("原始运动")
                }

                Section {
                    if let fused = model.fusedMotion {
                        StatusRow(title: "姿态 (roll/pitch/yaw)",
                                  value: String(format: "%.1f° / %.1f° / %.1f°", fused.roll ?? 0, fused.pitch ?? 0, fused.yaw ?? 0))
                        if let q = fused.quaternion {
                            StatusRow(title: "四元数 (w x y z)",
                                      value: String(format: "%.4f %.4f %.4f %.4f", q.w, q.x, q.y, q.z))
                        }
                        StatusRow(title: "旋转速率", value: fmt(fused.rotationRate, "%.1f", unit: "°/s"))
                        StatusRow(title: "重力", value: fmt(fused.gravity, "%.3f", unit: "g"))
                        StatusRow(title: "用户加速度", value: fmt(fused.userAcceleration, "%.3f", unit: "g"))
                    } else {
                        Text("正在等待运动数据…")
                            .foregroundStyle(.secondary)
                    }
                } header: {
                    Text("融合姿态")
                }

                Section {
                    StatusRow(title: "气压", value: fmt(model.barometer?.pressureKPa, "%.2f", unit: "kPa"))
                    StatusRow(title: "相对海拔", value: fmt(model.barometer?.relativeAltitudeM, "%.1f", unit: "m"),
                              detail: "自本次会话开始计")
                    StatusRow(title: "绝对海拔", value: fmt(model.barometer?.absoluteAltitudeM, "%.1f", unit: "m"),
                              detail: "iPhone 12 及以后才有")
                } header: {
                    Text("气压计")
                }

                Section {
                    StatusRow(title: "步数", value: fmt(model.pedometer?.steps))
                    StatusRow(title: "距离", value: fmt(model.pedometer?.distanceM, "%.0f", unit: "m"))
                    StatusRow(title: "爬楼 / 下楼", value: model.pedometer.map { "\($0.floorsAscended ?? 0) / \($0.floorsDescended ?? 0) 层" } ?? "—")
                    StatusRow(title: "步频", value: fmt(model.pedometer?.cadenceSpm, "%.0f", unit: "步/分"))
                    StatusRow(title: "步速", value: fmt(model.pedometer?.paceSecPerM, "%.2f", unit: "s/m"))
                } header: {
                    Text("计步")
                } footer: {
                    Text("骑行时步数基本不变，这是正常的；需要「运动与健身」权限。")
                }

                Section {
                    if let activity = model.activity {
                        StatusRow(title: "活动", value: activity.kind.label,
                                  detail: String(format: "置信度 %d%%", activity.confidencePct))
                        StatusRow(title: "摔倒检测", value: activity.fallDetected ? "⚠️ 已触发" : "未触发",
                                  detail: activity.eventTime.map { "事件时间 \($0.formatted(date: .omitted, time: .standard))" })
                        StatusRow(title: "冲击检测", value: activity.crashDetected ? "⚠️ 已触发" : "未触发")
                    } else {
                        Text("正在等待活动识别…")
                            .foregroundStyle(.secondary)
                    }
                } header: {
                    Text("活动与冲击")
                } footer: {
                    Text("iOS 不向第三方 App 开放系统级的摔倒/车祸检测（那是 Apple Watch 和系统自身的功能）。这里的检测是 App 用加速度计自己做的：超过 4 g 的撞击记为冲击，先失重再撞击记为摔倒，每次事件后 60 秒内不重复报警。")
                }

                Section {
                    if let environment = model.environment {
                        StatusRow(title: "日出", value: timeString(environment.sunTimes?.sunrise))
                        StatusRow(title: "日落", value: timeString(environment.sunTimes?.sunset))
                        StatusRow(title: "月相", value: moonName(environment.moon.phase),
                                  detail: String(format: "照亮 %d%%", environment.moon.illuminationPct))
                    } else {
                        Text("等待有效定位后计算…")
                            .foregroundStyle(.secondary)
                    }
                } header: {
                    Text("日月")
                } footer: {
                    Text("日出日落按当前坐标在手机本地计算，不联网；月相按平均朔望月推算。")
                }

                Section {
                    ForEach(AppModel.SensorFamily.allCases) { family in
                        StatusRow(title: family.label, value: fmt(model.sentByFamily[family] ?? 0, " 帧"))
                    }
                } header: {
                    Text("各数据流发送帧数")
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
