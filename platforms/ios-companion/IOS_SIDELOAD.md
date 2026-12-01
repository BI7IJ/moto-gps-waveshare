# 用 IPA 安装「外设数据流」到 iPhone

与安装 MOTO GPS 是**同一套步骤**：拿到未签名 IPA → 在 SideStore 里导入、用自己的 Apple 账号签名安装 → 信任开发者、开启开发者模式 → 授予权限。
需要 iOS 17 或更新版本。IPA 不是 App Store / TestFlight 包，不能直接点开安装。

> **IPA 还没有产出。** 出包必须有 macOS（Xcode 16 + XcodeGen），当前开发机是 Windows。
> 两条路：① 允许把仓库推到 GitHub，由 Actions（`.github/workflows/ios-companion-sideload.yml`）产出 Artifact `PeripheralDataFlow-unsigned-IPA`；
> ② 在 Mac 上执行 `scripts/ios/build_companion_ipa.sh`，产物在 `build/sideload-companion/`。
> 拿到 `PeripheralDataFlow-0.2.0-2-unsigned.ipa` 和 `SHA256SUMS.txt` 后再按下面步骤操作。

## 第 1 步：准备 SideStore（已装过 MOTO GPS 的直接跳到第 2 步）

1. 按 [SideStore 官方安装教程](https://docs.sidestore.io/docs/installation/install)安装 SideStore。首次准备需要电脑，Windows 即可，不需要 Mac。
2. 免费 Apple 账号有 **3 个 App 的上限**和约 **7 天**的签名有效期；MOTO GPS 已占 1 个名额，「外设数据流」再占 1 个。到期后在 SideStore 里刷新签名即可。
3. 不要把 Apple 账号密码、签名证书或配对文件提供给任何人。

## 第 2 步：导入 IPA 并签名

1. 把 IPA 下载到 iPhone 的「文件」App（AirDrop、iCloud 或数据线都可以）。
2. 可选：用「文件」打开 `SHA256SUMS.txt`，与 IPA 的 SHA-256 核对（命令行：`shasum -a 256 PeripheralDataFlow-0.2.0-2-unsigned.ipa`）。
3. 打开 SideStore → **My Apps** → 右上角 **+** → 选中 IPA → 用你自己的账号签名并安装。

## 第 3 步：首次启动与权限

1. 桌面出现「外设数据流」。首次打开若提示"不受信任的开发者"，到 **设置 → 通用 → VPN 与设备管理** 信任该账号。
2. iOS 16+ 需要 **设置 → 隐私与安全性 → 开发者模式** 打开，重启后生效（MOTO GPS 已开过则跳过）。
3. 启动 App 后依次允许：
   - **蓝牙**：连接圆屏；
   - **定位 → 使用 App 期间**（锁屏后台依赖 `location` 后台模式 + 蓝牙后台模式，无需「始终」）；
   - **运动与健身**：加速度、陀螺仪、气压计、计步、活动识别都依赖它。拒绝后定位/航向仍可用，但运动类数据为空。

## 第 4 步：验证

1. 给圆屏上电，App 顶部状态从「扫描中」变为「已连接」，界面各分组出现数值。
2. 「连接」分组里「已发送」持续增加，「各数据流发送帧数」里 9 个族都在涨。
3. 「蓝牙链路」有 RSSI 数值（每 5 秒刷新）。
4. 把手机横过来，「原始运动」里的加速度和「融合姿态」里的 roll/pitch 跟着变；快速甩动手机，「活动与冲击」的冲击检测会短暂显示「已触发」。
5. 需要确认圆屏收到了什么，用串口线连圆屏看日志：`phone_nav: sensor fix: …`、`motion raw: …`、`motion fused: …`、`barometer: …`、`pedometer: …`、`activity: …`、`environment: …` 七种行应持续出现；关掉 App 的发送开关 5 秒后出现 `sensor <族> stale`。

## 常见问题

- **状态一直「扫描中」**：圆屏被别的设备（电脑、之前的手机）配对占住了。在圆屏上恢复出厂或删除配对后重试；PC 端用 bleak 调试过的话务必解除配对。
- **步数、气压一直是「—」**：检查「设置 → 隐私 → 运动与健身」里是否允许了本 App。
- **绝对海拔是「—」**：正常，iPhone 12 以前的机型没有这个能力。
- **楼层是「—」**：正常，户外没有室内定位。
- **耗电偏快**：把「运动帧频率」从 5 Hz 降到 1 Hz，或关掉「发送原始运动与融合姿态」。
- **LiveContainer**：与 MOTO GPS 一样，尚未验证容器内的蓝牙与后台定位，按 SideStore 独立安装的路径使用。

## 设置项说明

| 设置 | 作用 |
|---|---|
| 向圆屏发送数据 | 总开关；关闭后停止定位与运动采集（蓝色定位条消失），蓝牙扫描保留 |
| 发送频率 | 0x17 / 0x15 / 0x18 的周期，1 秒或 2 秒 |
| 支架朝向 | 手机在车把上的安装方向，用于把罗盘航向旋转到车头方向 |
| 发送原始运动与融合姿态 | 关闭后 0x19 / 0x1A 不再上链路，界面仍显示 |
| 运动帧频率 | 0x19 / 0x1A 的采样与发送频率，1 / 5 / 10 / 20 Hz |

## 自己构建 IPA

有完整 Xcode 16 和 XcodeGen 的 Mac 上，从仓库根目录运行：

```sh
scripts/ios/build_companion_ipa.sh
```

脚本生成 Release 的 iPhone arm64 程序，关闭开发者签名，不需要作者的 Team、证书或描述文件；
校验 IPA 包结构、未加密可执行文件、定位/蓝牙/运动权限、后台模式和开源声明，并生成 SHA-256 校验文件。
仓库的 **iOS companion sideload build** GitHub Actions 执行同一脚本。

构建成功只说明能编译、包结构正确，不替代 SideStore 真机安装、蓝牙、锁屏后台和实车验证。
