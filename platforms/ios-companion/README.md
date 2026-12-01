# 外设数据流（PeripheralDataFlow）

独立的 iPhone App，只做一件事：把手机的 **GPS 定位、速度、航向、海拔** 持续推送给 ESP32 圆屏（Moto GPS）。
不联网、不需要网关或高德 Key，骑行时不打开导航 App 也能让圆屏的罗盘页、天气页、海拔页数据正确。

架构按"采集层 / 链路层 / 设备协议层"拆分，后续接入别的 ESP32 设备时只需新增一个协议层（ObjC++ 编解码桥），
采集层（位置、航向、海拔）和链路层（握手、心跳、重连、后台恢复）直接复用。

## 目录

```
platforms/ios-companion/
  project.yml                      XcodeGen 描述（iOS 17+，target: PeripheralDataFlow）
  App/
    PeripheralDataFlowApp.swift    入口
    AppModel.swift                 状态与接线（采集 → 编码 → 发送）
    ContentView.swift              单页状态界面 + 设置
    Sensors/LocationSensorHub.swift  CoreLocation 位置/速度/航迹 + 罗盘，按频率产出采样
    Sensors/AltitudeTracker.swift    海拔中值滤波 + 爬升/下降死区（与 MOTO GPS App 同源）
    Link/PeripheralLink.swift      CoreBluetooth 中心：扫描、加密 v1 握手、心跳、写入节流、状态恢复、重连退避
    Link/LinkPolicies.swift        写入节流/心跳时钟/拆除超时等纯逻辑（与 MOTO GPS App 同源）
    Link/MotoSensorProtocolBridge.h/.mm  shared/ble_protocol 的 ObjC++ 桥（仅会话消息 + 空闲传感帧）
    Info.plist / PrivacyInfo.xcprivacy
```

依赖：`../ios` 里的 `MotoNavigationCore` Swift 包（只用其中的 `BLEHandshakeGate` 握手状态机）、
`shared/ble_protocol/src/ble_protocol.cpp`。

## 发送的内容

| 消息 | 频率 | 圆屏用途 |
|---|---|---|
| `RiderTelemetry 0x17`：WGS-84 坐标、水平精度、速度、航向、航向来源、航向精度 | 每 1 秒（可设 2 秒） | 罗盘页航向/速度；天气页按手机坐标取城市 |
| `AltitudeState 0x15`：海拔、累计爬升、累计下降 | 每 1 秒 | 海拔页 |

会话消息（`ConnectionStatus`、`Heartbeat`、`Ack`）由链路层自动维护；圆屏按键上报的 `PageSelected` 会被应答并显示在界面上。

### 航向取值规则

- 车速 ≥ 5.4 km/h（1.5 m/s）且 GPS 航迹有效：用 **GPS 航迹**，不受磁场干扰。
- 静止或慢速：用 **手机罗盘**（优先真北，其次磁北），并按"支架朝向"设置旋转到车头方向；罗盘精度差于 45° 时不发航向，圆屏保持本机陀螺。
- 圆屏侧：手机航向作为绝对基准锚定本机 125 Hz 陀螺；导航 App 开始导航后导航帧自动接管。

## 权限与后台

- 定位（使用期间）+ 蓝牙。`UIBackgroundModes` 含 `location` 与 `bluetooth-central`，锁屏继续工作，状态栏显示蓝色定位条。
- `pausesLocationUpdatesAutomatically = false`，被系统杀掉后 CoreBluetooth 可凭 restoration id 拉起并恢复连接。
- 数据只在本机和圆屏之间传输，不保存、不上传。

## 构建 IPA

需要 macOS + Xcode 16 + XcodeGen：

```sh
scripts/ios/build_companion_ipa.sh          # 输出 build/sideload-companion/*.ipa + SHA256SUMS.txt
```

或推送后由 GitHub Actions（`.github/workflows/ios-companion-sideload.yml`）产出 Artifact。
IPA 未签名，按 [IOS_SIDELOAD.md](../../docs/IOS_SIDELOAD.md) 用 SideStore 自行签名安装。

## 验收

1. 安装后打开 App，允许定位与蓝牙；界面应显示"已连接 MOTO GPS"，坐标/速度/航向开始刷新，"已发送"计数每秒加一。
2. 圆屏串口应出现 `phone_nav: telemetry: WGS-84 ... speed=... heading=...` 与 `wifi_weather: phone position cached`。
3. 罗盘页航向随车头转动、速度与手机一致；天气页城市为当前位置；海拔页有读数。
4. 锁屏 1 分钟再解锁：计数仍在增长，圆屏无"telemetry stale"。
5. 关闭"向圆屏发送数据"：圆屏 5 秒后显示 `telemetry stale`，速度归零。
