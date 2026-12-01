# 外设数据流（PeripheralDataFlow）

独立的 iPhone App：把手机能提供的 **全部骑行相关传感数据** 持续推送给 ESP32 圆屏（Moto GPS），
包括 GPS 定位细节、罗盘与三轴磁场、三轴加速度/陀螺仪/磁力计、融合姿态、气压与海拔、计步、活动识别、
冲击/摔倒检测、蓝牙链路质量、日出日落与月相。
不联网、不需要网关或高德 Key，骑行时不打开导航 App 也能让圆屏的罗盘页、天气页、海拔页数据正确。

架构按"采集层 / 链路层 / 设备协议层"拆分，后续接入别的 ESP32 设备时只需新增一个协议层（ObjC++ 编解码桥），
采集层（定位、Core Motion、天文计算）和链路层（握手、心跳、重连、后台恢复）直接复用。

## 目录

```
platforms/ios-companion/
  project.yml                      XcodeGen 描述（iOS 17+，target: PeripheralDataFlow）
  App/
    PeripheralDataFlowApp.swift    入口
    AppModel.swift                 状态与接线（采集 → 编码 → 发送）
    ContentView.swift              单页状态界面 + 设置
    Sensors/LocationSensorHub.swift  CoreLocation 位置/速度/航迹/精度/楼层/来源 + CLHeading 真磁航向与三轴磁场
    Sensors/MotionSensorHub.swift    CoreMotion：原始三轴、融合姿态、气压计、计步、活动识别、冲击/摔倒启发式检测
    Sensors/CelestialCalculator.swift 日出日落（NOAA）与月相，本地计算不联网
    Sensors/AltitudeTracker.swift    海拔中值滤波 + 爬升/下降死区（与 MOTO GPS App 同源）
    Link/PeripheralLink.swift      CoreBluetooth 中心：扫描、加密 v1 握手、心跳、写入节流、状态恢复、重连退避
    Link/LinkPolicies.swift        写入节流/心跳时钟/拆除超时等纯逻辑（与 MOTO GPS App 同源）
    Link/MotoSensorProtocolBridge.h/.mm  shared/ble_protocol 的 ObjC++ 桥（仅会话消息 + 空闲传感帧）
    Info.plist / PrivacyInfo.xcprivacy
```

依赖：`../ios` 里的 `MotoNavigationCore` Swift 包（只用其中的 `BLEHandshakeGate` 握手状态机）、
`shared/ble_protocol/src/ble_protocol.cpp`。

## 发送的内容

| 消息 | 内容 | 频率 | 圆屏用途 |
|---|---|---|---|
| `RiderTelemetry 0x17` | WGS-84 坐标、水平精度、速度、航向、航向来源、航向精度 | 每 1 秒（可设 2 秒） | 罗盘页航向/速度；天气页按手机坐标取城市 |
| `AltitudeState 0x15` | GPS 海拔、累计爬升、累计下降 | 每 1 秒 | 海拔页 |
| `SensorFix 0x18` | 海拔、垂直精度、速度精度、航迹角及其精度、楼层、定位来源（推断）、定位时间、真/磁航向、航向精度、三轴磁场 | 随 0x17 | 串口日志，供后续页面 |
| `MotionRaw 0x19` | 三轴加速度 (mg)、三轴陀螺 (0.1°/s)、三轴磁力计 (0.1 µT) | 1–20 Hz 可设，默认 5 Hz | 同上 |
| `MotionFused 0x1A` | roll/pitch/yaw、四元数、旋转速率、重力、用户加速度 | 同上 | 同上 |
| `BarometerState 0x1B` | 气压 (Pa)、相对海拔、绝对海拔（iPhone 12+） | 约 1 Hz | 同上 |
| `PedometerState 0x1C` | 步数、距离、爬楼/下楼、步频、步速 | 约 1 Hz | 同上 |
| `ActivityState 0x1D` | 活动类型 + 置信度、摔倒/冲击事件、检测器可用性 | 变化时 | 串口 `IMPACT EVENT` 警告 |
| `EnvironmentState 0x1E` | 日出/日落、月相与照亮比、BLE RSSI、链路质量 | RSSI 每 5 秒；日月按需 | 同上 |

会话消息（`ConnectionStatus`、`Heartbeat`、`Ack`）由链路层自动维护；圆屏按键上报的 `PageSelected` 会被应答并显示在界面上。
圆屏收到这些帧后缓存最新值并打串口日志，任一族超过 5 秒没有新帧会记一条 `sensor <族> stale`。

### iOS 的硬限制（如实说明）

- **定位来源**：iOS 不告诉 App 定位来自 GNSS、Wi-Fi 还是基站。App 按水平精度推断（≤25 m GNSS，≤200 m Wi-Fi，其余基站）；「模拟」「外接配件」两项是系统明确给出的。
- **楼层**：只有支持室内定位的场馆才有值，户外骑行基本为空。
- **绝对海拔**：`CMAltimeter` 仅 iPhone 12 及以后支持；相对海拔从会话开始计。
- **摔倒/车祸检测**：系统级检测不向第三方 App 开放。App 用加速度计自研：>4 g 撞击记冲击，失重后撞击记摔倒，60 秒冷却。它是启发式，不是医疗/安全级检测。
- **活动识别**：摩托骑行通常被归为「驾车」或「骑行」，由系统分类器决定。

### 航向取值规则

- 车速 ≥ 5.4 km/h（1.5 m/s）且 GPS 航迹有效：用 **GPS 航迹**，不受磁场干扰。
- 静止或慢速：用 **手机罗盘**（优先真北，其次磁北），并按"支架朝向"设置旋转到车头方向；罗盘精度差于 45° 时不发航向，圆屏保持本机陀螺。
- 圆屏侧：手机航向作为绝对基准锚定本机 125 Hz 陀螺；导航 App 开始导航后导航帧自动接管。

## 权限与后台

- 定位（使用期间）+ 蓝牙 + 运动与健身（计步、活动识别、气压计需要）。`UIBackgroundModes` 含 `location` 与 `bluetooth-central`，锁屏继续工作，状态栏显示蓝色定位条。
- `pausesLocationUpdatesAutomatically = false`，被系统杀掉后 CoreBluetooth 可凭 restoration id 拉起并恢复连接。
- 数据只在本机和圆屏之间传输，不保存、不上传。

## 构建 IPA

需要 macOS + Xcode 16 + XcodeGen：

```sh
scripts/ios/build_companion_ipa.sh          # 输出 build/sideload-companion/*.ipa + SHA256SUMS.txt
```

或推送后由 GitHub Actions（`.github/workflows/ios-companion-sideload.yml`）产出 Artifact。
IPA 未签名，按 [IOS_SIDELOAD.md](IOS_SIDELOAD.md) 用 SideStore 自行签名安装（与 MOTO GPS 同一套步骤）。

## 验收

1. 安装后打开 App，允许定位与蓝牙；界面应显示"已连接 MOTO GPS"，坐标/速度/航向开始刷新，"已发送"计数每秒加一。
2. 圆屏串口应出现 `phone_nav: telemetry: WGS-84 ... speed=... heading=...` 与 `wifi_weather: phone position cached`。
3. 罗盘页航向随车头转动、速度与手机一致；天气页城市为当前位置；海拔页有读数。
4. 锁屏 1 分钟再解锁：计数仍在增长，圆屏无"telemetry stale"。
5. 关闭"向圆屏发送数据"：圆屏 5 秒后显示 `telemetry stale`，速度归零。
