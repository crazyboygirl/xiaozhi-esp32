# N16R8 四驱小车板（小智 AI + 语音控车）

这块自定义板让 ESP32-S3 N16R8 课程板在跑小智 AI 语音对话的同时，通过串口控制 MOTOR_4CH 四路电机驱动板，实现「说一句话，小车动」。

> ⚠️ **验证状态**：代码按上游 `main` 分支 2026-12-16 版本 API 编写，板型已通过 `build.py --list-boards` 识别。**尚未安装 ESP-IDF 编译，也未上板实测**。首次编译/上板请按下方检查点逐项确认。

## 1. 硬件清单

- ESP32-S3 N16R8 课程板（16MB Flash + 8MB PSRAM）
- INMP441 I2S 数字麦克风 ×1
- MAX98357A I2S 功放 ×1 + 4Ω 喇叭 ×1
- SSD1306 0.96" OLED（128×64，I2C 地址 0x3C）×1
- MOTOR_4CH 四路 AT8236 驱动板 ×1 + 520 编码器电机 ×4 + 电池
- 杜邦线若干

## 2. 接线（断电操作，上电前核对极性）

| 模块 | 模块脚 | ESP32-S3 脚 |
|---|---|---|
| INMP441 | WS / SCK / SD | GPIO4 / GPIO5 / GPIO6 |
| INMP441 | L/R | GND（选左声道） |
| MAX98357A | DIN / BCLK / LRC | GPIO7 / GPIO15 / GPIO16 |
| MAX98357A | SPK+ / SPK− | 只接喇叭两端，**不接地不接GPIO** |
| OLED SSD1306 | SDA / SCL | GPIO41 / GPIO42 |
| MOTOR_4CH | RX ← S3 TX | GPIO17 |
| MOTOR_4CH | TX → S3 RX | GPIO18 |
| MOTOR_4CH | GND | 与 S3 共地 |
| MOTOR_4CH | UART 口的 5V | **不接** |
| 板载 | KEY0 / LED0 | GPIO40 / GPIO1 |

- MAX98357A 的 VIN 建议接 5V；3.3V 在大音量时可能拉垮电源，VDD 旁并一个 ≥470µF 电容更稳。
- 已避开 N16R8 的 Flash(GPIO26–32) 和 Octal PSRAM(GPIO33–37) 占用脚。
- 电机线序/极性按你之前 MOTOR_4CH 的接法（A 左前、B 右前、C 左后、D 右后，四路同正=前进）。本板用闭环 `$Car` 帧，速度限幅 30%。

## 3. 搭建环境（首次，一次性）

固件要求 **ESP-IDF ≥ 6.0.1**（本项目当前 main 分支已迁到 IDF 6，不支持 5.x）。

```bash
mkdir -p ~/esp && cd ~/esp
git clone -b release/v6.1 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf && ./install.sh esp32s3
. ./export.sh          # 每次新终端都要执行这一句
idf.py --version       # 确认 ≥6.0.1
```

## 4. 编译与烧录

```bash
cd /Users/zhangzhiyang/zzywork/xiaozhi-esp32
. ~/esp/esp-idf/export.sh

# 方式 A：用官方脚本（会写入板型/语言/唤醒词配置）
python scripts/build.py n16r8-4wd-car --language zh-CN

# 方式 B：手动
idf.py set-target esp32s3
idf.py menuconfig    # 在 Board Type 里选 "ESP32-S3 N16R8 四驱小车"
idf.py build
idf.py -p /dev/cu.usbmodemXXXX flash monitor   # 端口换成你的实际串口
```

**检查点（编译阶段）**：
- 若报 `driver/xxx.h not found`：执行 `idf.py fullclean` 后重建（IDF6 驱动头有变动）。
- 若报 no_audio_codec / Property 相关签名错：说明你的固件版本比 2026-12-16 旧或更新，把报错原文发我，我按你本地版本调整。
- 首次编译会下载 xiaozhi-fonts 等组件，需要联网。

## 5. 首次开机与配网

1. 烧录后上电，OLED 应显示小智待机界面/二维码。
2. 按 KEY0（GPIO40）进入配网（首次启动短按即进配网），用手机连设备热点填 WiFi（**密码不用发给我**）。
3. 到小智后台（xiaozhi.me 控制台）绑定设备，确认设备在线。
4. 配网成功后，短按 KEY0 开始/结束对话。

**检查点（运行阶段）**：
- 串口日志出现 `Car UART1 ready ...` 和 `MOTOR_4CH init sent ...` → 串口与电机板初始化成功。
- 日志出现 `Add tool: self.car.move` / `self.car.stop` → MCP 工具注册成功（大模型能看到控车工具）。
- 若 OLED 黑屏：确认 SDA/SCL 是 41/42、地址 0x3C；日志会有 `SSD1306 init failed`。
- 若喇叭无声：确认 MAX98357A 接线和 5V 供电；本板 15/16 接功放，个别模块异常可换脚并同步改 `config.h`。

## 6. 语音控车验证

对设备说：
- 「前进」/「往前走」 → 调用 `self.car.move(direction=forward, speed=30)`
- 「后退」 → `self.car.move(direction=back, speed=30)`
- 「向左转」/「左转」/「向左跑」 → `self.car.move(direction=left, speed=30)`（边走边向左前方弧线跑约 2 秒，不原地打转）
- 「向右转」/「右转」/「向右跑」 → `self.car.move(direction=right, speed=30)`（边走边向右前方弧线跑约 2 秒）
- 「原地转圈」/「原地打转」 → `self.car.move(direction=spin_left, speed=30)`（真正的原地打转；「原地右转」→ `spin_right`）
- 「停车」/「停下」 → 调用 `self.car.stop`
- 语音要求行驶超过 2 秒（如「往前走 10 秒」）→ 仍只按上限跑 2 秒，并回复「目前没有躲避障碍物功能，一次指令，最多行驶2秒。」
- 蓝牙 / 串口控车 `l` / `r` 与语音一致：弧线跑 2 秒自动停（`f`/`b` 直行/后退）。

**控车可调参数**（默认值在 `main/car_tuning.h`，运行时可改，存 NVS "car"，几秒内生效、重启保持）：
- `run_ms`：单次指令行驶/转向时长（默认 2000，范围 500–30000）
- `speed_pct`：默认速度（默认 30，范围 1–100）
- `max_pct`：速度上限（默认 30，范围 1–100）
- `arc_inner_pct`：转弯时内侧轮速度占外侧轮的百分比（默认 50，范围 0–100；越小转弯越急，100=直行）
- 改法 ①：配网门户 → 高级设置 →「控车参数」；②：USB 串口控制台 `cfg` 查看，`cfg run 2000` / `cfg speed 30` / `cfg max 30` / `cfg arc 50` 修改，`cfg reset` 恢复默认。

**唤醒词**：`ni hao yu zhou`→「你好宇宙」和 `hai yu zhou`→「hi，宇宙」两个都可用（内部命令拼音/显示名见 `main/audio/wake_words/custom_wake_word.cc` 的 `kExtraWakeWords`）。

**安全机制**：
- 速度限幅 `max_pct`（默认 30%），实测方向正确后再调大。
- 看门狗：3 秒没有新运动指令自动停车（每次前进只走约 3 秒）。要一直走就持续下指令，或把 `CAR_WDT_MS` 调大。
- 上电第一时间发全 0 停车帧。

## 7. 需要你确认/实测的点

1. **编译**：本机没装 ESP-IDF，代码未经编译。首次编译的报错原文发我。
2. **电机方向**：上板后架空车轮，说「前进」，看四轮是否一致向前。若某轮反向，先别发极性指令，告诉我哪几路反了（手册和例程的极性指令拼写有冲突，需实测）。
3. **编码器线数**：代码按你确认的 11 线、1:30 写入 `$MOTOR_PARAM:7,11,30!`。
4. **小智后台**：确认你的账号所用模型支持 function call/MCP 工具调用，否则大模型看不到 `self.car.*`。

## 8. 改代码后重新烧录

只改板级代码（`.cc`/`config.h`）时：

```bash
. ~/esp/esp-idf/export.sh
idf.py build
idf.py -p /dev/cu.usbmodemXXXX flash monitor
```

板型已在 Kconfig/CMakeLists 登记，改代码无需重新 menuconfig。
