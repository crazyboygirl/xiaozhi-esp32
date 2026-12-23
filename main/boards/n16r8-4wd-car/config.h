#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

// ---------------------------------------------------------------------------
//  板型：ESP32-S3 N16R8 —— 单板方案（小智语音 + 控车 全在一颗 S3 上）
//  音频：INMP441（I2S 麦克风）+ MAX98357A（I2S 功放），Simplex 双 I2S
//  显示：SSD1306 0.91" OLED (128x32) @ I2C0
//  电机：UART1 直连 MOTOR_4CH 驱动板（内置方向校验 + 重试 + 3 秒自动停）
//
//  ⚠ 引脚选择避开了 N16R8 的 Flash(GPIO26-32) 与八线 PSRAM(GPIO33-37) 占用脚。
//    如果你用的不是这块课程板，请按实际接线改这里，不要照抄。
// ---------------------------------------------------------------------------

// 音频采样率
#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

// INMP441 -> 麦克风（I2S RX）
#define AUDIO_I2S_MIC_GPIO_WS   GPIO_NUM_4    // INMP441 WS  (LRCLK)
#define AUDIO_I2S_MIC_GPIO_SCK  GPIO_NUM_5    // INMP441 SCK (BCLK)
#define AUDIO_I2S_MIC_GPIO_DIN  GPIO_NUM_6    // INMP441 SD  (数据输出)

// MAX98357A -> 功放（I2S TX）
#define AUDIO_I2S_SPK_GPIO_DOUT GPIO_NUM_7    // MAX98357A DIN
#define AUDIO_I2S_SPK_GPIO_BCLK GPIO_NUM_15   // MAX98357A BCLK
#define AUDIO_I2S_SPK_GPIO_LRCK GPIO_NUM_16   // MAX98357A LRC

// OLED SSD1306 @ I2C0
#define DISPLAY_SDA_PIN GPIO_NUM_41
#define DISPLAY_SCL_PIN GPIO_NUM_42
#define DISPLAY_WIDTH   128
#define DISPLAY_HEIGHT  32   // 0.91 寸 4 针 OLED：128x32（SSD1306）
#define DISPLAY_MIRROR_X false
#define DISPLAY_MIRROR_Y false

// 按键与 LED（V001 N16R8 课程板：KEY0=GPIO40 按下低电平；LED0=GPIO1 低电平亮）
// 普通 ESP32-S3-DevKitC-1：板载 BOOT 键=GPIO0（按下低电平），RST 键=EN。
// 两路按键同时监听：无论板子是课程板还是普通 DevKitC-1，短按/长按都能生效。
#define BOOT_BUTTON_GPIO    GPIO_NUM_40
#define ESP_BOOT_KEY_GPIO   GPIO_NUM_0
#define BOOT_LONG_PRESS_CONFIG_MS 3000   // 长按 BOOT 键 3 秒：任何状态下进入 Wi-Fi 配网模式
#define BUILTIN_LED_GPIO GPIO_NUM_1    // 板载 LED0，低电平亮（.cc 里 GpioLed 传 output_invert=1）

// 外接轻触按键 ×3（另一端接 GND，使用芯片内部上拉，按下为低电平）
//   音量+ / 音量-：短按 ±10，长按分别到 100 / 0（静音）
//   聊天键：短按切换「小智聊天」总开关（关闭后不拾音/不响应唤醒词，状态存 NVS 重启保持）
// 引脚选择为 N16R8 空闲脚（避开 Flash 26-32 / Octal PSRAM 33-37 / 已用 0,1,4-7,15-18,40-42）
#define VOLUME_UP_BUTTON_GPIO    GPIO_NUM_10
#define VOLUME_DOWN_BUTTON_GPIO  GPIO_NUM_38
#define CHAT_TOGGLE_BUTTON_GPIO  GPIO_NUM_2

// ---------------------------------------------------------------------------
//  异步日志 / 状态上报（Web 监控服务 car-monitor，端口 9833）
//  由独立低优先级任务 report_tx 发送，主任务只入队（不阻塞）；
//  Wi-Fi 未连接 / 发送失败直接丢弃本批，不影响语音和控车。
//
//  ⚠ 上报地址可运行时配置（无需重烧）：
//     长按 BOOT 3 秒进入配网模式 -> 连热点 Xiaozhi-XXXX -> 打开 http://192.168.4.1
//     -> 「高级设置」里的「监控上报」填写完整地址（如 http://1.2.3.4:9833/api/report
//        或 https://域名/api/report），保存后约 2 秒生效。
//     留空则使用下面 REPORT_SERVER_URL 的内置默认值（当前是局域网电脑 192.168.3.8）。
//     配置存于 NVS：namespace "wifi"，key "report_url"（迁移云服务器时改这里即可）。
// ---------------------------------------------------------------------------
#define REPORT_ENABLE         1
#define REPORT_SERVER_URL     "http://192.168.3.8:9833/api/report"
#define REPORT_QUEUE_LEN      64    // 上报事件队列长度（实时发送，断网时暂存；满了丢最旧一条）
#define REPORT_BATCH_MAX      8     // 单次 HTTP POST 最多合并条数
#define REPORT_STATUS_SNAPSHOT_PERIOD_MS 120000 // 状态快照（小智板/驱动板 status）上报间隔：每 2 分钟一次
#define REPORT_STATUS_PERIOD_MS  5000   // 驱动板状态轮询间隔（断链检测 5 秒响应；driver/status 快照每 2 分钟入队）
#define REPORT_RETRY_BACKOFF_MS  2000   // 发送失败后的退避时间（避免服务器不可达时频繁重试阻塞队列）

// ---------------------------------------------------------------------------
//  电机驱动板 MOTOR_4CH —— UART1（115200 8N1，无换行，$ 开头 ! 结尾）
//  接线：S3 GPIO17(TX) -> 驱动板 RX（黄座丝印 RX）
//        S3 GPIO18(RX) <- 驱动板 TX（黄座丝印 TX）
//        GND <-> GND
//        ⚠ 驱动板黄座的 5V 不要接！驱动板由 12V 电池供电，必须打开电源开关
// ---------------------------------------------------------------------------
#define CAR_UART_PORT        UART_NUM_1
#define CAR_UART_TX_PIN      GPIO_NUM_17
#define CAR_UART_RX_PIN      GPIO_NUM_18
#define CAR_UART_BAUD        115200

// ---------------------------------------------------------------------------
//  电机 / 编码器参数（2026-12-22 换新电机：520，额定 330 rpm，减速比 1:30）
// ---------------------------------------------------------------------------
#define CAR_MOTOR_TYPE       0    // 0=520  1=TT  2=310（330rpm/1:30 为 520 规格）
#define CAR_RATED_RPM        330  // 额定转速（仅记录/显示用；速度仍由闭环 $Car 驱动）
#define CAR_WHEEL_D_CM       7    // 实测轮径 6.5cm；协议 $MOTOR_PARAM 只收整数 cm，四舍五入填 7（×10 实值见下）
#define CAR_WHEEL_D_CM_X10   65   // 轮径实际值 ×10（6.5cm），仅用于换算/显示，不进协议
#define CAR_ENC_LINES        11   // 编码器 11 线（2026-12-22 已确认）
#define CAR_GEAR_RATIO       30   // 减速比 1:30

// 每路编码器极性：目标为正时 encoder_20ms 的符号。
// A 路已实测为 -1（+0.25 → 约 -66 counts/20ms）；同向接线时 B/C/D 也是 -1。
// 若某路一直“方向相反”校验失败：先检查电机线 A/B 或换向接线，再改对应值。
#define CAR_ENC_POL_A        (-1)
#define CAR_ENC_POL_B        (-1)
#define CAR_ENC_POL_C        (-1)
#define CAR_ENC_POL_D        (-1)

// 方向校验掩码：bit0..3 = A/B/C/D。
// 当前台架只接了 A 口电机 → 临时 0x01（只校验 A 路）；
// 四轮装齐后改回 0x0F（四轮全校验）再重新编译烧录。0x01
#define CAR_VERIFY_MASK      0x0F

#endif // _BOARD_CONFIG_H_
