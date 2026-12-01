# 交接说明（2026-12-01 定稿）

这一版是 Moto GPS 表盘的定稿：WiFi 四次握手修复、天气页双环仪表、罗盘页航空仪表改版。本文把“东西在哪、怎么编译、怎么刷机”固定下来，避免下次重新摸索。

## 1. 文件位置

| 内容 | 路径 |
|---|---|
| 工程根目录 | `D:\esp\projects\moto-gps` |
| 定稿固件 | `platforms\esp32\build\moto_gps_esp32.bin`（3,228,480 B，含 2026-12-01 全部变更） |
| 启动器 | `platforms\esp32\build\bootloader\bootloader.bin` |
| 分区表 | `platforms\esp32\build\partition_table\partition-table.bin` |
| 天气页说明 | `docs\weather-page.md` |
| WiFi 说明 | `docs\wifi-join-redesign.md` |
| 诊断固件（源码） | `D:\esp\projects\wifi_probe`（构建产物已清，需要时重编） |
| ESP-IDF | `D:\esp\esp-idf`，工具链 `D:\esp\.espressif` |

## 2. 编译

在 **PowerShell** 里执行（不要用 bash，bash 会因为 MSYSTEM 被 idf_tools 拒绝）：

```powershell
$env:IDF_PATH='D:\esp\esp-idf'
$env:IDF_TOOLS_PATH='D:\esp\.espressif'
$env:PATH='D:\esp\.espressif\tools\ninja\1.12.1;D:\esp\.espressif\tools\xtensa-esp-elf\esp-14.2.0_20260121\xtensa-esp-elf\bin;' + $env:PATH
& 'D:\esp\.espressif\tools\ninja\1.12.1\ninja.exe' -C 'D:\esp\projects\moto-gps\platforms\esp32\build'
```

- 正常增量：**1 分 40 秒**左右
- 改了 `CMakeLists.txt` 或 `sdkconfig`：会触发 CMake 重配置，**6 分钟**
- 改了 `config/lv_conf.h`：会重编整个 LVGL（813 个目标，**约 70 分钟**），尽量别动

如果 ninja 卡在等管道、不再推进：删掉 `build\build.ninja.tmp*`、`touch build\build.ninja`，再跑一次即可跳过重配置。

## 3. 刷机

```bash
cd /d/esp/projects/moto-gps/platforms/esp32/build
/d/esp/.espressif/python_env/idf5.5_py3.12_env/Scripts/python.exe \
  /d/esp/esp-idf/components/esptool_py/esptool/esptool.py \
  --chip esp32s3 -p COM3 -b 460800 \
  --before default_reset --after hard_reset \
  write_flash 0x10000 moto_gps_esp32.bin
```

**只刷 app**（日常改界面用这个）。如果刷过别的工程（例如 `wifi_probe`），分区表会被覆盖成 1 MB，必须三件一起刷：

```
0x0     bootloader/bootloader.bin
0x8000  partition_table/partition-table.bin
0x10000 moto_gps_esp32.bin
```

## 4. 串口日志

```bash
cd /d/esp/projects/moto-gps/tools
/d/esp/.espressif/python_env/idf5.5_py3.12_env/Scripts/python.exe -u wifi_capture.py 600 COM3
```

日志写到 `wifi_capture.log`。**注意这个文件会包含明文 WiFi 密码，不要提交、不要外传。**

## 5. 定稿状态

| 项目 | 实测值 |
|---|---|
| 导航页 | 25.0 fps，render 约 24 ms |
| 天气页 | 静止不重绘；数据每 15 分钟刷新，`岳阳 晴 16 C, 湿度 66%, 风 6 m/s` |
| 罗盘页 | 转动约 8.5 fps（全屏 canvas 重绘的固有成本，手感已确认可接受） |
| 内部堆 | 16~26 KiB，最低 7 KiB |
| 自动连接 | NVS 已保存 `BI7IJ-2.4`，开机自动联网 |

## 6. 已知限制

1. **城市名**：28 px 字库只含 322 个地名常用字（全国地级市名去重）。极端地名字会显示空框，补 `scripts/generate_fonts.sh` 的 `cities` 变量即可。
2. **罗盘页帧率**：8.5 fps 是 466×466 全屏重绘的上限。要更高只能改成分块对象方案（刻度从每 5° 降到每 10°），当前未做。
3. **文字不旋转**：罗盘的数字/字母随位置旋转但文字保持正立（LVGL 不支持文字旋转），与参考照片的“印在盘上”略有差异。
4. **天气接口**：定位用高德 IP 接口，天气用 open-meteo。前者需要 `CONFIG_MOTO_AMAP_KEY`；后者免费无需 key。

## 7. 备份

打包件上传至华为家庭存储：`\\192.168.1.32\家庭共享\_workbuddy\2026-12-01\`

## 8. 定稿后变更（2026-12-01）

| 时间 | 变更 | 固件 / 验证 |
|---|---|---|
| 12:15 | 天气页风速单位修复：请求追加 `wind_speed_unit=ms`，日志同时打印风速与风级 | 3,210,192 B；串口实测 `wind 3 m/s, force 2` |
| 12:35 | BOOT 键功能化：GPIO0 低有效，30–800 ms 短按前进一页并循环；长按不翻页，长按与双击动作待定；滑动翻页逻辑抽成 `moto_nav_ui_step_page()` 共用 | 3,211,184 B；启动日志 `BOOT ready: GPIO0 active low, short press turns page`；12:47 老板确认短按翻页功能正常 |
| 15:35 | 天气页定位兜底：高德返回 OK 但字段全空时改用 ip-api.com 取城市与坐标 | 3,212,128 B；串口 `fallback IP lookup: 郴州 25.8435,113.0538` → `郴州 晴 27 C, humidity 50%, wind 3 m/s` |
| 15:50 | 罗盘页导航帧兜底：手机连上但 8 s 无 NavigationSnapshot 时自动启用内置 demo 路线供速度与航向；真实帧到达自动让位；`moto_demo` 栈 6144→12288 B | 3,212,544 B；串口 `no nav frame for 8005 ms; using demo fallback`，45 s 无栈溢出与重启 |
| 16:06 | BOOT 翻页栈溢出修复：`moto_boot` 栈 2048→12288 B（PSRAM）；短按回调继承完整导航投影调用链，2 KiB 溢出导致操作即重启 | 3,212,544 B；4 次短按（120–180 ms）全部识别，无栈溢出、无 `Rebooting` |
| 16:20 | 翻页被拉回修复：`fill_demo_snapshot()` 不再写死 `display_page=Navigation`，保留 `page_changed()` 写入的用户选页；demo 只供速度与航向，不夺页面控制权 | 3,212,560 B；BOOT 与滑动翻页均正常并保持，老板现场验收通过 |
| 16:44 | demo 改为手动开启：`update_demo()` 不再因 8 s 无帧自动进入演示模式，罗盘页无真实帧时保持等待态（屏幕上原本没有退出入口，自动进入后退不出来）；天气页定位改为手机 GPS 优先——BLE 的 `MapScene.view_origin`/`RouteGeometry` 起点注入天气模块，10 分钟 TTL，断连即清除，高德 regeo 取城市名，无坐标才回退 IP 定位 | 3,213,600 B；手机连上 6.3 s 至 40 s 全程无 `using demo fallback`，无栈溢出与重启；天气页城市显示待老板开导航后现场确认 |
| 17:40 | 空闲 GPS 上报：BLE 协议新增 `LocationFix`（0x16，WGS-84 + 精度）；iOS 端 `DeviceLocationReporter` 在设备已连接且未导航时每 5 分钟报一次粗定位；设备 `consume_location()` 注入天气模块，逆地理编码前经 `shared/coordinates` 转 GCJ-02（该库首次链接进固件） | 3,216,864 B；刷机后 BLE 握手/心跳正常（旧 App 不发该消息，向后兼容），无崩溃。**端到端需重新构建 iOS App**；预编译 IPA v0.3.1 不发 `LocationFix`，未重建前天气页仍回退 IP 定位 |
| 19:40 | 空闲传感流：BLE 协议新增 `RiderTelemetry`（0x17：WGS-84 坐标、精度、速度、航向、航向来源、航向精度）；设备 `consume_telemetry()` 在无导航时用手机航向锚定陀螺融合（磁力航向静止也锚定，`MotionHeadingFusion::anchor` 新增 `absolute_heading`）、取手机速度、把坐标喂天气页；优先级 导航帧(带目的地) > 传感帧 > 纯陀螺；5 s 无帧清速度并记 `telemetry stale`；导航 App 空闲快照不再清零传感数据。新建独立 iPhone App「外设数据流」`platforms/ios-companion/`（1 Hz 发 0x17 + 0x15，锁屏后台，支架朝向校准） | 3,218,720 B；PC 端 bleak 探针 `scripts/tools/moto_ble_telemetry_probe.py` 真机端到端：握手 → `telemetry: ... speed=36.0kph heading=90.0 course` → `... heading=180.0 magnetic` → 心跳保持、传感停发后 `telemetry stale: no sensor frame for 5000 ms`，无崩溃。iOS App 本机无法编译，需 macOS/Actions 出 IPA |
| 21:20 | 全量传感流：BLE 协议新增 7 组帧 `SensorFix 0x18`（海拔/各精度/航迹角/楼层/定位来源/时间戳/真磁航向/三轴磁场）、`MotionRaw 0x19`（三轴加速度 mg/陀螺 0.1°/s/磁力计 0.1µT）、`MotionFused 0x1A`（rpy/四元数/旋转速率/重力/用户加速度）、`BarometerState 0x1B`（Pa/相对/绝对海拔）、`PedometerState 0x1C`、`ActivityState 0x1D`（活动+置信度+摔倒/冲击）、`EnvironmentState 0x1E`（日出日落/月相/RSSI/链路质量）；Writer/Reader 新增 `s16`。设备 `consume_sensor_*` 缓存各族最新帧并节流打日志（raw/fused 1 行/秒，其余每帧），逐族 5 s 超时记 `sensor <族> stale`，断连清空；不影响罗盘/天气/海拔页。iOS「外设数据流」0.2.0：`MotionSensorHub`（CoreMotion 全量 + 加速度启发式冲击/摔倒检测）、`CelestialCalculator`（NOAA 日出日落 + 月相，本地）、`FixDetail`（楼层/来源推断/精度/真磁航向/三轴磁场）、RSSI 每 5 s；新增 `NSMotionUsageDescription`；安装文档 `platforms/ios-companion/IOS_SIDELOAD.md`（SideStore，与 MOTO GPS 同步骤） | 3,228,480 B；PC 探针 `moto_ble_telemetry_probe.py` 真机端到端：7 族帧全部解码落日志，各族 stale 判定正确，无崩溃。**iOS 未经编译（本机 Windows），IPA 待出包** |

对应源码：`platforms/esp32/main/app_main.cpp`、`board_port_waveshare_1_75c.cpp`、`board_port.h`、`phone_nav_bridge.cpp/.h`、`wifi_weather.cpp/.h`、`shared/nav_ui/src/moto_nav_ui.cpp`、`shared/nav_ui/include/moto_nav_ui.h`。
验证日志：`D:\工作AGENT\2026-12-01-11-38-57\.embeddedskills\logs\serial\boot-key-2026-12-01.log`、`weather-fallback-2026-12-01.log`、`nav-frame-fallback-2026-12-01.log`、`operational-restart-raw-2026-12-01.log`、`boot-stack-fix-2026-12-01.log`、`page-turn-fix-raw-2026-12-01.log`、`demo-optin-phone-position-2026-12-01.log`。

注意：设备内置演示路线仅在显式调用 `set_demo_active(true)` 时启用（当前 UI 没有该入口，等于默认关闭）；罗盘页无真实导航帧时显示等待态，不再自动进入"演示模式"。天气页城市优先取手机推来的 GCJ-02 坐标，手机断开或坐标超过 10 分钟后回退 IP 定位，此时城市可能显示为热点出口所在地。
