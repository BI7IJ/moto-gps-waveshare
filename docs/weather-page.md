# 天气页：双环仪表（2026-12-01 定稿）

466×466 圆屏，模仿机械式温湿度计的布局：外环温度、下半内环湿度，中间当前温度，两侧今日最低/最高，顶部城市与天气现象加风速。

```
              岳阳
          晴      6 m/s

      -5°      16°      23°

              66%

        已连接 · 00:10
```

## 1. 几何（360 设计基准，px() 缩放到 466）

| 元素 | 参数 |
|---|---|
| 圆心 | (180, 180) |
| 温度环半径 / 线宽 | 144 / 11 |
| 温度量程 / 开口 | −30~60 ℃ / 240°（150°→30°，跨 12 点） |
| 湿度环圆心 / 半径 / 线宽 | (180, 235) / 60 / 8 |
| 湿度量程 / 开口 | 0~100 % / 160°（10°→170°，跨 6 点） |
| 温度刻度 | 每 10 ℃ 一根，线 152→160，数字半径 169 |
| 湿度刻度 | 每 20 % 一根，线 67→73，数字半径 81 |

色带：

- 温度：寒冷（−20~10 ℃，蓝 `#2F5FBF`）、舒适（16~26 ℃，绿 `#3E9B57`）、炎热（30~45 ℃，红棕 `#B4553C`）
- 湿度：干燥（0~35 %）、舒适（40~70 %）、潮湿（75~100 %），同三色
- 两段间隙（10~16 ℃、26~30 ℃）用 0.5° 步进的短弧做 RGB 线性插值，形成渐变；LVGL 的画弧不支持渐变，只能这样模拟

文字：

| 元素 | 字号 | 颜色 | 位置 |
|---|---|---|---|
| 城市 | 中文 28 | `kSoft` | 中心 y−101 |
| 天气现象 | 中文 28 | `kAmber` | 中心 y−62，与风速同一 flex 行，间距 30 |
| 风速 | montserrat 24 | `kSoft` | 同上 |
| 当前温度 | montserrat 48 | `kWhite` | 中心 y−14 |
| 最低温 | montserrat 28 | `#4E8FE0` | 中心 x−78 |
| 最高温 | montserrat 28 | `#E08A3C` | 中心 x+78 |
| 湿度 | montserrat 28 | `kSoft` | 中心 y+58 |
| 状态行 | 中文 16 | `kQuiet` | 底部 −30 |

## 2. 数据来源

- **定位优先级**：
  1. **手机 GPS（首选）**，两条来源，都经 `phone_nav_bridge` 调用 `wifi_weather_set_phone_position()` 缓存坐标（TTL 10 分钟，手机断连即清除）：
     - **空闲时**：手机 App 连上设备且未在导航时，每 5 分钟通过 BLE `LocationFix`（0x16）推送一次 WGS-84 粗定位（公里级精度），由 `consume_location()` 接收。**需要 iOS App 为含该消息的版本（2026-12-01 之后的源码构建）；预编译 IPA v0.3.1 不发此消息。**
     - **空闲时（主路径，2026-12-01 起）**：独立 iPhone App「外设数据流」每秒通过 BLE `RiderTelemetry`（0x17）推送 WGS-84 坐标（精度 ≤ 500 m 才算有效），由 `consume_telemetry()` 接收并刷新同一缓存；导航 App 开始导航后该帧自动让位。圆屏串口可见 `phone_nav: telemetry: WGS-84 ...`
     - **导航时**：`MapScene.view_origin` 或 `RouteGeometry` 起点（GCJ-02）。
     `resolve_location()` 用该坐标请求天气（WGS-84；GCJ-02 来源直接近似使用），并用高德 `v3/geocode/regeo` 取中文城市名（WGS-84 来源先经 `shared/coordinates` 转 GCJ-02）。设备本身无 GNSS，这是唯一能反映骑行者真实位置的数据源——热点出口 IP 常常落在运营商网关城市（手机上在岳阳，出口却在郴州）。城市名反查失败不影响天气请求，只是保留上一次城市名。
  2. **高德 IP**：无手机坐标时 `https://restapi.amap.com/v3/ip` —— 拿城市名和 `rectangle`（经纬度矩形，取中心点）
  3. **兜底**：`http://ip-api.com/json/?lang=zh-CN&fields=status,country,regionName,city,lat,lon` —— 高德在手机热点出口下会返回 `status=1, info=OK` 但 `province/city/adcode/rectangle` 全是空数组，此时 `resolve_location_fallback()` 改用该接口取中文城市名和数值经纬度。高德请求失败、响应非法、或有城市名但无有效坐标时同样走兜底。免费接口仅 HTTP，且必须带 User-Agent（`moto-gps/1.0`）
- **天气**：open-meteo `https://api.open-meteo.com/v1/forecast` —— 免费、无需 key
  - `current=temperature_2m,relative_humidity_2m,weather_code,wind_speed_10m`
  - `daily=temperature_2m_max,temperature_2m_min&timezone=Asia/Shanghai&forecast_days=1`
  - `wind_speed_unit=ms` —— 必须显式指定，否则 API 默认返回 km/h，而界面按 m/s 标注
- 高德实况接口已不再使用：它只有风力等级，没有 m/s 风速，也没有今日最高最低温
- WMO 天气代码在 `wmo_condition()` 里映射成中文短语，映射表必须与 `scripts/generate_fonts.sh` 的天气词汇一致（否则会渲染成空框）

## 3. 三个必须记住的坑

### 3.1 canvas 一次性绘制，不要用成堆的 lv_arc

第一版用 10 个 `lv_arc` 画环和色带，每帧渲染要 290 ms，帧率从 25 fps 掉到 **0.2 fps**。原因：每个 arc 每帧都要把整段角度重新做抗锯齿和蒙版计算，八个叠加就是八倍。

改成：把整个静态表盘**一次性画进一块 PSRAM canvas**（466×466 RGB565，434 KB，走 `lv_malloc` → LVGL 的 2 MB PSRAM 池），页面上只留 canvas + 两个移动的白点 + 六个文字 label。静止时 0 fps（无重绘），切页瞬间一帧全屏贴图约 90 ms。

需要 `CONFIG LV_USE_CANVAS 1`（`config/lv_conf.h`）。

### 3.2 跨 0° 的弧必须拆成两段

`lv_draw_arc` 把角度直接交给角度蒙版，要求 `start < end`。温度轨道是 150°→30°（跨 0°），传进去会被判成空弧，**整条弧一个像素都不画**。表现是色带都在、唯独外圈轨道消失。

拆成 `150 → 359.9` 和 `0 → 30` 两段即可，接缝在 3 点钟方向、宽 0.1°，肉眼不可见。

### 3.3 `lv_draw_label` 必须设 `dsc.text`

刻度数字第一版全部空白：`lv_draw_label_dsc_init()` 只初始化结构，字体、颜色、对齐都设了，唯独漏了 `dsc.text = text;`。画弧和画线用的是别的 dsc，所以只有文字缺失，很容易误判成坐标算错。

## 4. HTTP 客户端

高德换成 open-meteo 后踩了两个缓冲坑：

| 参数 | 原值 | 现值 | 后果 |
|---|---|---|---|
| `buffer_size_tx` | 256 | **1024** | 太小装不下请求行 + Host/User-Agent/Accept，请求发不完整，服务器不回，**表现为连接超时**而不是缓冲错误 |
| `buffer_size`（rx） | 1024 | **2048** | Cloudflare 的响应头比高德长，1 KiB 解析溢出 |

`buffer_size_tx` 这个最容易误判：日志只报 `Connection timed out before data was ready`，看不出是缓冲不足。

所有请求（高德、兜底、open-meteo）统一带 `User-Agent: moto-gps/1.0`。ip-api.com 免费接口没有 User-Agent 会直接拒绝，高德和 open-meteo 对此无要求。

## 5. 字库

`moto_font_cn_28` 需要同时承载：天气词汇、页面自带文字（当前温度/湿度/风力/东南西北）、连接页标题、以及**任意城市名**。

全 GB2312 6763 字在 28 px 下是 8 MB 源文件、约 5 MB 位图，会撑爆 8 MB 应用分区。实际做法是只取**全国主要城市名去重后的 322 个汉字**（`scripts/generate_fonts.sh` 的 `cities` 变量），生成 936 KB 源文件、位图约 300 KB，镜像从 3.02 MB 涨到 3.21 MB。

代价：如果天气接口返回的城市名含有这 322 字之外的字（罕见地名字），会渲染成空框。要覆盖更多可以往 `cities` 里补。

## 6. 实测

- 天气：`岳阳 晴 23 C, humidity 59%, wind 3 m/s, force 2`（open-meteo 实时风速，2026-12-01 12:15 串口日志）
- 定位兜底：`IP lookup rejected: OK; using fallback` → `fallback IP lookup: 郴州 25.8435,113.0538` → `郴州 晴 27 C, humidity 50%, wind 3 m/s, force 2`（2026-12-01 15:35，手机热点 `BI7IJiPhone` 出口，高德返回空字段后兜底生效）。注意 IP 定位到的是热点出口所在地，可能与设备实际位置不同
- 内部堆 26 KiB，静止 0 fps、操作时 25 fps
- 刷机：`esptool write_flash 0x10000 moto_gps_esp32.bin`，3,212,128 B，`Hash of data verified`
