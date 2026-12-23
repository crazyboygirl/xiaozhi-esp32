// ============================================================================
//  板型：ESP32-S3 N16R8 —— 单板方案（小智语音 + 控车 全在这块板上）
//  功能：小智语音对话 + MCP 工具通过 UART1 直接控制 MOTOR_4CH 四路驱动板
//
//  接线：
//    INMP441  -> WS=GPIO4  SCK=GPIO5  DIN=GPIO6   （3.3V, L/R 接地选左声道）
//    MAX98357A-> DIN=GPIO7 BCLK=GPIO15 LRC=GPIO16 （VIN 建议 5V, SPK+/- 接喇叭）
//    OLED SSD1306 -> SDA=GPIO41 SCL=GPIO42 (I2C0, 0x3C, 128x32)
//    MOTOR_4CH UART1 -> S3 TX=GPIO17 接驱动板黄座 RX；S3 RX=GPIO18 接驱动板 TX；GND 共地
//                      ⚠ 驱动板 5V 不接；驱动板电源开关要打开
//    BOOT 键(KEY0) -> GPIO40（按下低电平），LED0 -> GPIO1（低电平亮）
//
//  安全机制：
//    1) 方向校验 + 重试：发运动帧后轮询 encoder_20ms（连续 2 次同号且 |counts|>=20 才算稳定），
//       某路方向与极性表不符 / 没转起来 → 发 0 帧停车 → 450ms 后整帧重发，最多 8 次，失败则停车
//    2) 换向保护：目标符号与上次相反时，先发 0 帧、等 40ms 再发新目标（驱动板必须见到 0 帧才换向）
//    3) 自动停车：校验通过后最多跑 car_run_ms_（默认 3000ms，可在配网门户/串口 cfg 调）；期间每 500ms 重发同目标喂狗
//    4) 所有串口/UART 操作都在 car_ctrl 任务里串行执行；MCP 回调只投递目标，不直接碰串口
//    5) BLE 控车（离线可用）：手机连 "XiaoZhi-Car-XXXX" 写文本指令，与语音共用同一
//       RequestTarget 队列和 car_ctrl 状态机（方向校验/3 秒自动停/断连自动停）；Wi-Fi 与 BLE 共存
//    6) 串口控车（本地调试）：USB 调试口(UART0)接收单行文本指令（f/b/l/r/s/?/ping/help），
//       与语音、BLE 共用同一 RequestTarget 队列和 car_ctrl 状态机
// ============================================================================
#include "wifi_board.h"
#include "wifi_manager.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "car_tuning.h"   // 控车默认可调参数（运行时由 NVS "car" 覆盖）
#include "mcp_server.h"
#include "led/gpio_led.h"
#include "settings.h"
#include "system_info.h"
#include "assets/lang_config.h"
#include "car_ble.h"

#include <esp_log.h>
#include <esp_mac.h>
#include <esp_timer.h>
#include <esp_http_client.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/uart.h>
#include <driver/temperature_sensor.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#if CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
#include "esp_crt_bundle.h"
#endif
#include <cstdio>
#include <cstring>
#include <cctype>
#include <cmath>
#include <string>
#include <unistd.h>

#define TAG "N16R8CarBoard"

// ----------------------------- 安全/时序参数 ---------------------------------
// 可调的控车参数（时长/默认速度/速度上限/转向内外比）见 car_tuning.h，
// 运行时由 NVS "car" 覆盖并缓存在 car_* 成员里（ReloadCarCfg() 刷新）。
static constexpr uint32_t CAR_FEED_MS            = 500;   // 运行中重发同目标喂狗间隔
static constexpr uint32_t CAR_IDLE_STOP_MS       = 1000;  // 空闲时重发停车帧的间隔（驱动板保持最后速度，防丢帧）
static constexpr uint32_t ZERO_FRAME_HOLD_MS     = 40;    // 0 帧与目标帧之间的间隔（>驱动板 20ms 周期）
static constexpr int      VERIFY_MAX_TRY         = 8;
static constexpr int      VERIFY_MIN_COUNTS      = 20;
static constexpr uint32_t VERIFY_STEP_MS         = 110;
static constexpr uint32_t VERIFY_SETTLE_MS       = 260;   // 起步前 260ms 跳过采样（避开驱动板 PID 反冲抖动）
static constexpr uint32_t VERIFY_WINDOW_MS       = 1400;
static constexpr uint32_t VERIFY_RETRY_PAUSE_MS  = 450;
static constexpr uint32_t LINK_RETRY_MS          = 5000;  // 未握手成功时，静止下每 5 秒重试一次 MOTOR_4CH 握手

// 状态上报 / 驱动板状态轮询参数
static constexpr uint32_t URL_REFRESH_MS         = 2000;  // 配网页面修改上报地址后，多久检查一次并生效
static constexpr uint32_t DRV_QUERY_TIMEOUT_MS   = 60;    // 轮询驱动板状态时单条查询超时（正常约 20ms 应答）
static constexpr uint8_t  DRV_FAIL_MAX           = 3;     // 连续 N 个周期轮询全部失败 → 判定驱动板链路断开

static const char *const CH_NAME[4] = {"A左前", "B右前", "C左后", "D右后"};

// 驱动板电机类型编号 -> 名称（仅用于日志/状态显示）
static const char* MotorTypeName(int type) {
    switch (type) {
        case 1:  return "TT";
        case 2:  return "310";
        default: return "520";
    }
}

class N16R8CarBoard : public WifiBoard {
private:
    Button boot_button_;
    Button esp_boot_button_;   // 普通 DevKitC-1 板载 BOOT（GPIO0），与 boot_button_ 绑定相同行为
    Button volume_up_button_;    // 音量+（GPIO2）
    Button volume_down_button_;  // 音量-（GPIO8）
    Button chat_toggle_button_;  // 聊天总开关（GPIO9）
    i2c_master_bus_handle_t display_i2c_bus_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;

    const int8_t enc_pol_[4] = {CAR_ENC_POL_A, CAR_ENC_POL_B, CAR_ENC_POL_C, CAR_ENC_POL_D};

    TaskHandle_t car_task_ = nullptr;
    TaskHandle_t ser_task_ = nullptr;   // 串口控车任务（监听 USB 调试口 UART0 的输入）

    // ---- 异步日志上报：独立 report_tx 任务 + 队列（主任务只入队，绝不阻塞）----
    struct ReportEvent {
        char     board[8];      // xiaozhi / driver
        char     kind[16];      // state/status/click/longpress/mcp/boot/tx/dir/handshake/link/stop/...
        char     level[4];      // I / W / E
        char     text[320];     // 状态快照（k=v; k=v）约 250 字符，留足余量
        uint32_t uptime_ms;
    };
    QueueHandle_t report_q_ = nullptr;
    TaskHandle_t  report_task_ = nullptr;

    // 上报地址：NVS(wifi/report_url) 优先，否则用 REPORT_SERVER_URL。
    // 仅 report_tx 任务读写（主任务只入队，不碰这个字段）
    char report_url_[256] = REPORT_SERVER_URL;
    temperature_sensor_handle_t temp_sensor_ = nullptr;   // 仅 report_tx 任务访问

    // ---- MCP 回调 -> car_ctrl 任务 的请求投递（自旋锁保护）----
    portMUX_TYPE req_mux_ = portMUX_INITIALIZER_UNLOCKED;
    float    req_target_[4] = {0, 0, 0, 0};
    uint32_t req_seq_ = 0;

    // ---- 控车可调参数缓存（NVS "car" 优先，默认值见 car_tuning.h）----
    // 由 car_ctrl 任务每 2 秒 ReloadCarCfg() 刷新；串口 cfg 改完立即刷新。
    // 其它任务（MCP 回调、BLE、串口）只读这些 int，32 位对齐读写是原子的。
    volatile int car_run_ms_        = CAR_DEFAULT_RUN_MS;         // 单次行驶/转向时长
    volatile int car_speed_pct_     = CAR_DEFAULT_SPEED_PCT;      // 默认速度（未指定速度时）
    volatile int car_max_pct_       = CAR_DEFAULT_MAX_PCT;        // 速度上限
    volatile int car_arc_inner_pct_ = CAR_DEFAULT_ARC_INNER_PCT;  // 转向内侧轮比例（%）
    volatile int car_trim_pct_[4]   = {CAR_DEFAULT_TRIM_PCT, CAR_DEFAULT_TRIM_PCT,
                                       CAR_DEFAULT_TRIM_PCT, CAR_DEFAULT_TRIM_PCT};  // 四轮配平 A/B/C/D（%）
    uint32_t car_cfg_check_ms_ = 0;   // 上次检查 NVS 控车参数的时刻（仅 car_ctrl 任务）

    // ---- 以下状态只由 car_ctrl 任务访问 ----
    enum class CarState { kIdle, kVerifying, kRunning };
    CarState state_ = CarState::kIdle;

    // 驱动板链路状态：启动握手失败后，静止时每 LINK_RETRY_MS 自动重试
    bool     link_ok_ = false;
    uint32_t link_retry_ms_ = 0;
    uint8_t  link_fail_cnt_ = 0;

    float last_car_[4] = {0, 0, 0, 0};       // 上次发给驱动板的帧（换向时插 0 帧用）
    float verified_target_[4] = {0, 0, 0, 0};// 已通过方向校验的目标
    uint32_t run_start_ms_ = 0;
    uint32_t last_feed_ms_ = 0;
    uint32_t last_idle_stop_ms_ = 0;   // 上次发送空闲停车帧的时刻
    bool     wheel_diag_done_ = false;   // 本轮运行是否已上报过一次四轮转速诊断

    // 方向校验状态
    float    verify_target_[4] = {0, 0, 0, 0};
    int8_t   verify_expect_[4] = {0, 0, 0, 0};
    uint8_t  verify_need_mask_ = 0;
    int      verify_attempt_ = 0;
    bool     verify_waiting_ = false;
    uint32_t verify_t0_ = 0;
    uint32_t verify_pause_ms_ = 0;
    uint32_t verify_last_read_ms_ = 0;
    int8_t   verify_prev_sign_[4] = {0, 0, 0, 0};
    uint8_t  verify_same_[4] = {0, 0, 0, 0};
    bool     verify_passed_[4] = {false, false, false, false};
    int      verify_sample_[4] = {0, 0, 0, 0};

    // 驱动板状态缓存（只由 car_ctrl 任务访问，查询结果由小智板代为上报）
    uint32_t drv_last_poll_ms_ = 0;        // 上次轮询驱动板（电池/编码器，5 秒一次）的时刻
    uint32_t drv_last_stat_ms_ = 0;        // 上次入队 driver/status 快照的时刻（每 2 分钟一次）
    int      drv_bat_mv_ = -1;            // 电池电压 mV（-1 = 尚未读到）
    int      drv_enc_[4] = {0, 0, 0, 0};  // 最近一次 encoder_20ms（counts/20ms）
    bool     drv_enc_valid_ = false;
    uint32_t drv_rtt_ms_ = 0;             // 最近一次状态查询的应答耗时
    uint32_t drv_timeout_cnt_ = 0;        // 累计查询失败次数（battery / encoder）
    uint8_t  drv_fail_streak_ = 0;        // 连续“两条查询都失败”的周期数

    static uint32_t NowMs() {
        return (uint32_t)(esp_timer_get_time() / 1000);
    }

    static bool SameTarget(const float a[4], const float b[4]) {
        for (int i = 0; i < 4; i++)
            if (fabsf(a[i] - b[i]) > 0.005f) return false;
        return true;
    }

    static bool AllZero(const float t[4]) {
        for (int i = 0; i < 4; i++)
            if (t[i] != 0.0f) return false;
        return true;
    }

    // -----------------------------------------------------------------------
    //  异步日志上报（报告给局域网 Web 服务 /api/report）
    //  ReportEnqueue 只做内存拷贝+入队（不等待、不联网），由 report_tx 任务发送
    // -----------------------------------------------------------------------
    void ReportEnqueue(const char* board, const char* kind, const char* level, const char* text) {
#if REPORT_ENABLE
        if (!report_q_) return;
        ReportEvent ev = {};
        snprintf(ev.board, sizeof(ev.board), "%s", board);
        snprintf(ev.kind, sizeof(ev.kind), "%s", kind);
        snprintf(ev.level, sizeof(ev.level), "%s", level);
        snprintf(ev.text, sizeof(ev.text), "%s", text);
        ev.uptime_ms = NowMs();
        if (xQueueSend(report_q_, &ev, 0) != pdTRUE) {
            // 队列满：丢弃最旧一条，绝不阻塞调用者
            ReportEvent drop;
            xQueueReceive(report_q_, &drop, 0);
            xQueueSend(report_q_, &ev, 0);
        }
#endif
    }

    static void JsonEscape(const char* in, char* out, size_t cap) {
        size_t o = 0;
        for (const char* p = in; *p && o + 3 < cap; p++) {
            unsigned char c = (unsigned char)*p;
            if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = (char)c; }
            else if (c == '\n') { out[o++] = '\\'; out[o++] = 'n'; }
            else if (c == '\r') { out[o++] = '\\'; out[o++] = 'r'; }
            else if (c == '\t') { out[o++] = '\\'; out[o++] = 't'; }
            else if (c < 0x20) { out[o++] = ' '; }
            else { out[o++] = (char)c; }
        }
        out[o] = '\0';
    }

    // 仅 report_tx 任务内调用；一次性 POST 一批事件。成功（HTTP 2xx）返回 true，失败丢弃本批返回 false
    bool ReportSendBatch(const ReportEvent* evs, int n) {
        if (n <= 0) return true;
        if (!WifiManager::GetInstance().IsConnected()) return false;   // 未联网：不算成功

        static char body[8192];
        static char t[700];
        int off = snprintf(body, sizeof(body), "{\"items\":[");
        for (int i = 0; i < n; i++) {
            JsonEscape(evs[i].text, t, sizeof(t));
            int w = snprintf(body + off, sizeof(body) - off,
                             "%s{\"board\":\"%s\",\"kind\":\"%s\",\"level\":\"%s\",\"text\":\"%s\",\"uptime_ms\":%u}",
                             i ? "," : "", evs[i].board, evs[i].kind, evs[i].level, t,
                             (unsigned)evs[i].uptime_ms);
            if (w < 0 || w >= (int)(sizeof(body) - off)) break;
            off += w;
        }
        off += snprintf(body + off, sizeof(body) - off, "]}");

        esp_http_client_config_t cfg = {};
        cfg.url = report_url_;
        cfg.method = HTTP_METHOD_POST;
        cfg.timeout_ms = 1500;
        cfg.buffer_size = 1024;
        cfg.buffer_size_tx = 4096;
#if CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
        cfg.crt_bundle_attach = esp_crt_bundle_attach;   // 支持 https 云服务器地址
#endif
        esp_http_client_handle_t c = esp_http_client_init(&cfg);
        if (!c) return false;
        esp_http_client_set_header(c, "Content-Type", "application/json");
        esp_http_client_set_post_field(c, body, off);
        esp_err_t err = esp_http_client_perform(c);
        bool ok = false;
        if (err != ESP_OK) {
            ESP_LOGD(TAG, "[report] 发送失败(丢批 %d 条): %s", n, esp_err_to_name(err));
        } else {
            int code = esp_http_client_get_status_code(c);
            ok = (code >= 200 && code < 300);
            ESP_LOGD(TAG, "[report] 已上报 %d 条 -> HTTP %d (%s)", n, code, report_url_);
        }
        esp_http_client_cleanup(c);
        return ok;
    }

    // 刷新上报地址：NVS(wifi/report_url) 优先，其次 REPORT_SERVER_URL。
    // 仅在 report_tx 任务调用；变化时上报一条日志便于排查。
    void RefreshReportUrl() {
        Settings settings("wifi", false);
        std::string custom = settings.GetString("report_url", "");
        const char* use = REPORT_SERVER_URL;
        bool is_custom = false;
        bool valid = custom.size() < sizeof(report_url_) &&
                     (custom.rfind("http://", 0) == 0 || custom.rfind("https://", 0) == 0);
        if (valid) {
            use = custom.c_str();
            is_custom = true;
        }
        if (strncmp(report_url_, use, sizeof(report_url_)) != 0) {
            snprintf(report_url_, sizeof(report_url_), "%s", use);
            char msg[300];
            snprintf(msg, sizeof(msg), "上报地址 -> %s（%s）", report_url_,
                     is_custom ? "配网页面自定义" : "固件内置默认");
            ReportEnqueue("xiaozhi", "log", "I", msg);
        }
    }

    static const char* ResetReasonName() {
        switch (esp_reset_reason()) {
            case ESP_RST_POWERON:   return "poweron";
            case ESP_RST_SW:        return "sw";
            case ESP_RST_PANIC:     return "panic";
            case ESP_RST_INT_WDT:   return "int_wdt";
            case ESP_RST_TASK_WDT:  return "task_wdt";
            case ESP_RST_WDT:       return "wdt";
            case ESP_RST_BROWNOUT:  return "brownout";
            case ESP_RST_DEEPSLEEP: return "deepsleep";
            default:                return "other";
        }
    }

    // 小智板状态快照（仅 report_tx 任务调用）
    void ReportXiaozhiStatus() {
#if REPORT_ENABLE
        static char sbuf[512];
        auto& wifi = WifiManager::GetInstance();
        bool conn = wifi.IsConnected();
        std::string ssid = conn ? wifi.GetSsid() : "";
        if (ssid.empty()) ssid = "-";
        for (auto& c : ssid) {
            if (c == ';' || c == '\n' || c == '\r') c = '_';
        }
        std::string ip = conn ? wifi.GetIpAddress() : "";
        if (ip.empty()) ip = "-";
        int rssi = conn ? wifi.GetRssi() : 0;
        int channel = conn ? wifi.GetChannel() : 0;

        char ts[16];
        float celsius = 0;
        if (temp_sensor_ && temperature_sensor_get_celsius(temp_sensor_, &celsius) == ESP_OK) {
            snprintf(ts, sizeof(ts), "%.1fC", celsius);
        } else {
            snprintf(ts, sizeof(ts), "na");
        }

        size_t mem_total = heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        size_t mem_free  = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        size_t mem_min   = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        size_t ps_total  = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
        size_t ps_free   = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
        size_t flash_mb  = SystemInfo::GetFlashSize() / (1024 * 1024);
        uint32_t up_s    = NowMs() / 1000;
        DeviceState st   = Application::GetInstance().GetDeviceState();

        snprintf(sbuf, sizeof(sbuf),
                 "wifi=%d; ssid=%s; rssi=%d; ch=%d; ip=%s; "
                 "mem_total=%uKB; mem_free=%uKB; mem_min=%uKB; "
                 "psram_total=%uKB; psram_free=%uKB; flash=%uMB; "
                 "temp=%s; cpu=%dMHz; uptime=%us; reset=%s; state=%s",
                 conn ? 1 : 0, ssid.c_str(), rssi, channel, ip.c_str(),
                 (unsigned)(mem_total / 1024), (unsigned)(mem_free / 1024),
                 (unsigned)(mem_min / 1024), (unsigned)(ps_total / 1024),
                 (unsigned)(ps_free / 1024), (unsigned)flash_mb, ts,
                 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ, (unsigned)up_s,
                 ResetReasonName(), StateName(st));
        ReportEnqueue("xiaozhi", "status", "I", sbuf);
#endif
    }

    static const char* StateName(DeviceState s) {
        switch (s) {
            case kDeviceStateUnknown:         return "unknown";
            case kDeviceStateStarting:        return "starting";
            case kDeviceStateWifiConfiguring: return "wifi_configuring";
            case kDeviceStateIdle:            return "idle";
            case kDeviceStateConnecting:      return "connecting";
            case kDeviceStateListening:       return "listening";
            case kDeviceStateSpeaking:        return "speaking";
            case kDeviceStateNotifying:       return "notifying";
            case kDeviceStateUpgrading:       return "upgrading";
            case kDeviceStateActivating:      return "activating";
            case kDeviceStateAudioTesting:    return "audio_testing";
            case kDeviceStateFatalError:      return "fatal";
            default:                          return "?";
        }
    }

    void ReportTask() {
#if REPORT_ENABLE
        // 仅 report_tx 单任务访问，放 static 避免大栈帧（编译限制 frame <= 1536）
        static ReportEvent batch[REPORT_BATCH_MAX];
        static ReportEvent first;
        static ReportEvent more;

        // 片上温度传感器（失败不影响其它状态）
        temperature_sensor_config_t ts_cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
        if (temperature_sensor_install(&ts_cfg, &temp_sensor_) != ESP_OK) {
            temp_sensor_ = nullptr;
        } else if (temperature_sensor_enable(temp_sensor_) != ESP_OK) {
            temperature_sensor_uninstall(temp_sensor_);
            temp_sensor_ = nullptr;
        }

        RefreshReportUrl();
        uint32_t last_url_ms = NowMs();
        bool was_connected = false;
        DeviceState last_state = kDeviceStateUnknown;
        uint32_t last_poll = 0;
        uint32_t last_snapshot_ms = NowMs() - REPORT_STATUS_SNAPSHOT_PERIOD_MS; // 连网后立即补报一次快照
        uint32_t retry_after_ms = 0;                                            // 发送失败后的退避截止时刻
        for (;;) {
            uint32_t now = NowMs();
            if (now - last_url_ms >= URL_REFRESH_MS) {
                last_url_ms = now;
                RefreshReportUrl();
            }
            if (now - last_poll >= 200) {
                last_poll = now;
                DeviceState st = Application::GetInstance().GetDeviceState();
                if (st != last_state) {
                    char t[64];
                    snprintf(t, sizeof(t), "%s -> %s", StateName(last_state), StateName(st));
                    last_state = st;
                    ReportEnqueue("xiaozhi", "state", "I", t);
                }
            }
            bool conn = WifiManager::GetInstance().IsConnected();
            if (conn && !was_connected) {
                char t[64];
                snprintf(t, sizeof(t), "网络连接 -> %s", StateName(last_state));
                ReportEnqueue("xiaozhi", "state", "I", t);
                last_snapshot_ms = now - REPORT_STATUS_SNAPSHOT_PERIOD_MS;   // 刚连上网络先补报一次快照
                retry_after_ms = 0;
            }
            was_connected = conn;

            if (conn) {
                // 1) 状态快照：每 REPORT_STATUS_SNAPSHOT_PERIOD_MS（2 分钟）上报一次
                if ((uint32_t)(now - last_snapshot_ms) >= REPORT_STATUS_SNAPSHOT_PERIOD_MS) {
                    last_snapshot_ms = now;
                    ReportXiaozhiStatus();
                }
                // 2) 运行 / 操作记录：实时上传。队列里有事件就立刻分批 POST（每批最多 8 条）；
                //    某批失败则丢弃该批并退避 2 秒，剩余事件留在队列稍后重发。
                //    未联网时不取队列（启动/断网阶段的事件先留在队列，联网后立即补传）。
                if ((int32_t)(now - retry_after_ms) >= 0) {
                    bool ok = true;
                    while (ok && xQueueReceive(report_q_, &first, 0) == pdTRUE) {
                        batch[0] = first;
                        int n = 1;
                        while (n < REPORT_BATCH_MAX && xQueueReceive(report_q_, &more, 0) == pdTRUE) {
                            batch[n++] = more;
                        }
                        ok = ReportSendBatch(batch, n);
                    }
                    if (!ok) retry_after_ms = NowMs() + REPORT_RETRY_BACKOFF_MS;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
#endif
    }

    static void ReportTaskEntry(void* arg) {
        static_cast<N16R8CarBoard*>(arg)->ReportTask();
    }

    // -----------------------------------------------------------------------
    //  UART1 <-> MOTOR_4CH 底层收发（仅在 car_ctrl 任务或初始化阶段调用）
    // -----------------------------------------------------------------------
    void InitializeCarUart() {
        uart_config_t cfg = {};
        cfg.baud_rate = CAR_UART_BAUD;
        cfg.data_bits = UART_DATA_8_BITS;
        cfg.parity    = UART_PARITY_DISABLE;
        cfg.stop_bits = UART_STOP_BITS_1;
        cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        cfg.source_clk = UART_SCLK_DEFAULT;

        ESP_ERROR_CHECK(uart_param_config(CAR_UART_PORT, &cfg));
        ESP_ERROR_CHECK(uart_set_pin(CAR_UART_PORT, CAR_UART_TX_PIN, CAR_UART_RX_PIN,
                                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
        if (!uart_is_driver_installed(CAR_UART_PORT)) {
            ESP_ERROR_CHECK(uart_driver_install(CAR_UART_PORT, 512, 256, 0, nullptr, 0));
        }
        ESP_LOGI(TAG, "MOTOR_4CH UART%d ready: TX=%d RX=%d @%d",
                 (int)CAR_UART_PORT, (int)CAR_UART_TX_PIN, (int)CAR_UART_RX_PIN, CAR_UART_BAUD);
    }

    void DrainRx() {
        uint8_t tmp[32];
        while (uart_read_bytes(CAR_UART_PORT, tmp, sizeof(tmp), 0) > 0) {}
    }

    // 从 UART1 收一帧：丢掉 '$'，读到 '!' 结束，返回帧内容（不含首尾）
    bool ReadFrame(char* out, size_t cap, uint32_t timeout_ms) {
        uint32_t t0 = NowMs();
        size_t n = 0;
        while (NowMs() - t0 < timeout_ms) {
            uint8_t ch;
            int r = uart_read_bytes(CAR_UART_PORT, &ch, 1, pdMS_TO_TICKS(10));
            if (r <= 0) continue;
            if (ch == '$') {
                n = 0;
            } else if (ch == '!') {
                out[n] = '\0';
                return n > 0;
            } else if (n + 1 < cap) {
                out[n++] = (char)ch;
            }
        }
        return false;
    }

    // 发一条请求并等以 prefix 开头的回复，payload 为 prefix 之后的部分
    bool Query(const char* req, const char* prefix, char* payload,
               size_t cap, uint32_t timeout_ms) {
        DrainRx();
        uart_write_bytes(CAR_UART_PORT, req, strlen(req));
        char frame[96];
        uint32_t t0 = NowMs();
        size_t plen = strlen(prefix);
        while (true) {
            uint32_t elapsed = NowMs() - t0;
            if (elapsed >= timeout_ms) break;
            if (ReadFrame(frame, sizeof(frame), timeout_ms - elapsed)) {
                if (strncmp(frame, prefix, plen) == 0) {
                    strncpy(payload, frame + plen, cap - 1);
                    payload[cap - 1] = '\0';
                    return true;
                }
            }
        }
        return false;
    }

    // 读一次四路 encoder_20ms（counts/20ms），解析成功返回 true
    bool ReadEnc(int c[4]) {
        char p[80];
        if (!Query("$MOTOR_4CH_READ:encoder_20ms!", "MOTOR_4CH_Encoder_20ms:",
                   p, sizeof(p), 120)) {
            ESP_LOGW(TAG, "[enc] 无应答（检查 TX/RX 交叉、GND、驱动板电源开关）");
            return false;
        }
        if (sscanf(p, "%d,%d,%d,%d", &c[0], &c[1], &c[2], &c[3]) != 4) return false;
        for (int i = 0; i < 4; i++) drv_enc_[i] = c[i];
        drv_enc_valid_ = true;
        return true;
    }

    // 轮询驱动板状态（仅在 car_ctrl 任务、Idle 且已握手时调用）：
    // 依次查询电池电压与四路 encoder_20ms，任一失败计入超时；
    // 每个周期最多占用串口约 2×60ms，查询间若来了新控车请求会立即让出。
    void PollDriverStatus(uint32_t seen_seq) {
        char p[96];
        bool bat_ok = Query("$MOTOR_4CH_READ:battery!", "MOTOR_4CH_Battery:",
                            p, sizeof(p), DRV_QUERY_TIMEOUT_MS);
        int mv = 0;
        if (bat_ok && sscanf(p, "%d", &mv) == 1 && mv > 0) {
            drv_bat_mv_ = mv;
        } else {
            bat_ok = false;
        }

        // 有新的控车请求 -> 先把串口让给控车，这一轮不算失败
        uint32_t seq;
        taskENTER_CRITICAL(&req_mux_);
        seq = req_seq_;
        taskEXIT_CRITICAL(&req_mux_);
        if (seq != seen_seq) {
            if (!bat_ok) drv_timeout_cnt_++;
            return;
        }

        uint32_t t1 = NowMs();
        bool enc_ok = Query("$MOTOR_4CH_READ:encoder_20ms!", "MOTOR_4CH_Encoder_20ms:",
                            p, sizeof(p), DRV_QUERY_TIMEOUT_MS);
        int c[4];
        if (enc_ok && sscanf(p, "%d,%d,%d,%d", &c[0], &c[1], &c[2], &c[3]) == 4) {
            for (int i = 0; i < 4; i++) drv_enc_[i] = c[i];
            drv_enc_valid_ = true;
            drv_rtt_ms_ = NowMs() - t1;
        } else {
            enc_ok = false;
        }
        if (!bat_ok) drv_timeout_cnt_++;
        if (!enc_ok) drv_timeout_cnt_++;

        if (bat_ok || enc_ok) {
            drv_fail_streak_ = 0;
            return;
        }
        drv_fail_streak_++;
        if (drv_fail_streak_ >= DRV_FAIL_MAX) {
            drv_fail_streak_ = 0;
            link_ok_ = false;
            link_retry_ms_ = NowMs();
            ESP_LOGW(TAG, "[link] 驱动板状态轮询连续 %u 次无应答 -> 标记链路断开，转回周期重试握手",
                     (unsigned)DRV_FAIL_MAX);
            ReportEnqueue("driver", "link", "W", "驱动板状态轮询连续 3 次无应答，链路断开（将自动重试握手）");
        }
    }

    // 组装并上报驱动板状态快照（board=driver, kind=status）。
    // 驱动板本身没有 Wi-Fi / 内存 / 温度传感器，这里上报它实际能读到的运行状态：
    // 链路、电池电压、四路编码器与转速、通信延迟/超时、当前控车状态与电机参数。
    void ReportDriverStatus() {
        char buf[256];
        const char* st = (state_ == CarState::kIdle) ? "idle"
                       : (state_ == CarState::kRunning) ? "running" : "verifying";
        if (link_ok_ && drv_enc_valid_) {
            int rpm[4];
            for (int i = 0; i < 4; i++) {
                // 每转计数 = 4 倍频 × 编码器线数 × 减速比；20ms 计数 ×50 = counts/s
                rpm[i] = (int)lroundf(drv_enc_[i] * 60.0f * 50.0f /
                                      (4.0f * CAR_ENC_LINES * CAR_GEAR_RATIO));
            }
            snprintf(buf, sizeof(buf),
                     "link=1; bat_mv=%d; enc=%d,%d,%d,%d; rpm=%d,%d,%d,%d; rtt=%ums; "
                     "timeouts=%u; fail=%u; state=%s; motor=%s; wheel=%d; lines=%d; gear=%d",
                     drv_bat_mv_,
                     drv_enc_[0], drv_enc_[1], drv_enc_[2], drv_enc_[3],
                     rpm[0], rpm[1], rpm[2], rpm[3],
                     (unsigned)drv_rtt_ms_, (unsigned)drv_timeout_cnt_,
                     (unsigned)drv_fail_streak_, st, MotorTypeName(CAR_MOTOR_TYPE),
                     CAR_WHEEL_D_CM, CAR_ENC_LINES, CAR_GEAR_RATIO);
        } else {
            snprintf(buf, sizeof(buf),
                     "link=%d; bat_mv=%d; enc=na; rpm=na; rtt=%ums; "
                     "timeouts=%u; fail=%u; state=%s; motor=%s; wheel=%d; lines=%d; gear=%d",
                     link_ok_ ? 1 : 0, drv_bat_mv_, (unsigned)drv_rtt_ms_,
                     (unsigned)drv_timeout_cnt_, (unsigned)drv_fail_streak_, st,
                     MotorTypeName(CAR_MOTOR_TYPE),
                     CAR_WHEEL_D_CM, CAR_ENC_LINES, CAR_GEAR_RATIO);
        }
        ReportEnqueue("driver", "status", "I", buf);
    }

    // 给 BLE 状态查询（"?"）用的短状态，<= 20 字节（随 5 秒轮询刷新）
    void UpdateBleStatus() {
        const char* st = (state_ == CarState::kIdle) ? "idle"
                       : (state_ == CarState::kRunning) ? "running" : "verifying";
        char bs[24];
        snprintf(bs, sizeof(bs), "%s link=%d", st, link_ok_ ? 1 : 0);
        car_ble_set_status(bs);
    }

    // 四轮配平：每路目标速度乘以 trim%（100=不修正），用于抵消电机/机械个体差异导致的跑偏
    void TrimTarget(const float in[4], float out[4]) {
        for (int i = 0; i < 4; i++) {
            int t = car_trim_pct_[i];
            out[i] = (t == 100) ? in[i] : in[i] * (t / 100.0f);
        }
    }

    // 原始发帧（不动 last_car_）
    void SendCarRaw(float a, float b, float c, float d) {
        float in[4] = {a, b, c, d};
        float v[4];
        TrimTarget(in, v);
        char buf[64];
        snprintf(buf, sizeof(buf), "$Car:%.2f,%.2f,%.2f,%.2f!", v[0], v[1], v[2], v[3]);
        uart_write_bytes(CAR_UART_PORT, buf, strlen(buf));
        ESP_LOGI(TAG, "[tx] %s", buf);
    }

    // 发闭环速度帧；若某路方向与上次相反，先发 0 帧停 40ms 再发目标
    void SendCar(float a, float b, float c, float d) {
        float v[4] = {a, b, c, d};
        bool changed = !SameTarget(v, last_car_);   // 运行中 500ms 重发同目标不重复上报
        bool reverse = false;
        for (int i = 0; i < 4; i++)
            if (last_car_[i] * v[i] < 0.0f) reverse = true;
        if (reverse) {
            SendCarRaw(0, 0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(ZERO_FRAME_HOLD_MS));
        }
        SendCarRaw(a, b, c, d);
        if (changed) {
            float tv[4];
            TrimTarget(v, tv);
            char tx[72];
            snprintf(tx, sizeof(tx), "$Car:%.2f,%.2f,%.2f,%.2f!", tv[0], tv[1], tv[2], tv[3]);
            ReportEnqueue("driver", "tx", "I", tx);
        }
        for (int i = 0; i < 4; i++) last_car_[i] = v[i];
    }

    // 单次握手：发 SET:0(520)，驱动板真实应答是 `$MOTOR_4CH_SET_OK:0!`（带 :电机类型），
    // 所以这里只比较前缀 "MOTOR_4CH_SET_OK" 的 16 个字符（sizeof-1），
    // 绝不能用 17：那会把字面量的结尾 '\0' 也算进去，和应答第 17 个字符 ':' 比较必然失败。
    // 返回是否收到驱动板应答。调用期间最多阻塞 300ms。
    // 诊断：把 300ms 内 RX(GPIO18) 收到的原始字节记录下来，便于判断是“完全没收到”
    // 还是“收到但内容不对/波特率不对/回环”。
    bool CarHandshakeOnce() {
        DrainRx();
        char set_req[32];
        snprintf(set_req, sizeof(set_req), "$MOTOR_4CH_SET:%d!", CAR_MOTOR_TYPE);
        uart_write_bytes(CAR_UART_PORT, set_req, strlen(set_req));

        uint8_t raw[64];
        int rn = 0;
        char frame[96];
        size_t fn = 0;
        bool ack = false;
        uint32_t t0 = NowMs();
        while (NowMs() - t0 < 300) {
            uint8_t ch;
            int r = uart_read_bytes(CAR_UART_PORT, &ch, 1, pdMS_TO_TICKS(10));
            if (r <= 0) continue;
            if (rn < (int)sizeof(raw)) raw[rn++] = ch;
            if (ch == '$') {
                fn = 0;
            } else if (ch == '!') {
                frame[fn] = '\0';
                if (strncmp(frame, "MOTOR_4CH_SET_OK", 16) == 0) { ack = true; break; }
                fn = 0;
            } else if (fn + 1 < sizeof(frame)) {
                frame[fn++] = (char)ch;
            }
        }

        // 诊断日志：不管成没成，都把收到的原始字节打出来
        if (!ack) {
            if (rn == 0) {
                ESP_LOGW(TAG, "[hs-diag] 300ms 内 RX(GPIO18) 收到 0 字节：驱动板完全没回（查驱动板 TX→GPIO18、GND、供电）");
                ReportEnqueue("driver", "link", "W", "握手无应答：RX18 收到 0 字节");
            } else {
                // 判断是否是本机回显（17 与 18 短路/接反）
                bool echo = false;
                for (int i = 0; i + 12 <= rn; i++) {
                    if (memcmp(raw + i, "MOTOR_4CH_SET", 13) == 0) { echo = true; break; }
                }
                char hex[3 * 24 + 4];
                int hp = 0;
                for (int i = 0; i < rn && i < 16; i++) {
                    hp += snprintf(hex + hp, sizeof(hex) - hp, "%02X ", raw[i]);
                }
                ESP_LOGW(TAG, "[hs-diag] RX18 收到 %d 字节%s：%s", rn,
                         echo ? "（检测到自身回显！GPIO17/18 可能短路或接反）" : "", hex);
                char rep[200];
                snprintf(rep, sizeof(rep), "握手无应答：RX18 收到 %d 字节%s [%s]", rn,
                         echo ? "（自身回显）" : "", hex);
                ReportEnqueue("driver", "link", echo ? "E" : "W", rep);
            }
        }

        if (ack) {
            char param[48];
            snprintf(param, sizeof(param), "$MOTOR_PARAM:%d,%d,%d!",
                     CAR_WHEEL_D_CM, CAR_ENC_LINES, CAR_GEAR_RATIO);
            uart_write_bytes(CAR_UART_PORT, param, strlen(param));
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        SendCarRaw(0, 0, 0, 0);
        for (int i = 0; i < 4; i++) last_car_[i] = 0.0f;
        return ack;
    }

    // 上电握手：按 config.h 设置电机类型、轮径/线数/减速比，再发停车帧
    void CarHandshake() {
        link_ok_ = CarHandshakeOnce();
        ESP_LOGI(TAG, "MOTOR_4CH_SET:%d(%s) -> %s", CAR_MOTOR_TYPE, MotorTypeName(CAR_MOTOR_TYPE),
                 link_ok_ ? "OK" : "无应答(查接线/电源开关)");
        if (link_ok_) {
            char rep[128];
            snprintf(rep, sizeof(rep), "MOTOR_4CH_SET 握手成功（%s / %d线 / 1:%d / %drpm）",
                     MotorTypeName(CAR_MOTOR_TYPE), CAR_ENC_LINES, CAR_GEAR_RATIO, CAR_RATED_RPM);
            ReportEnqueue("driver", "handshake", "I", rep);
        } else {
            ReportEnqueue("driver", "handshake", "W", "MOTOR_4CH_SET 无应答（查接线/电源开关）");
        }
        ESP_LOGI(TAG, "MOTOR_4CH init sent (%s / %d lines / 1:%d / %d rpm), car stopped",
                 MotorTypeName(CAR_MOTOR_TYPE), CAR_ENC_LINES, CAR_GEAR_RATIO, CAR_RATED_RPM);
        link_retry_ms_ = NowMs();
        drv_last_poll_ms_ = NowMs() - REPORT_STATUS_PERIOD_MS;   // 握手成功后尽快轮询一次驱动板
        drv_last_stat_ms_ = NowMs() - REPORT_STATUS_SNAPSHOT_PERIOD_MS;   // 并立即上报一次 driver/status 快照
        drv_fail_streak_ = 0;
    }

    // -----------------------------------------------------------------------
    //  请求投递（MCP 回调只调这里，不直接碰串口）
    // -----------------------------------------------------------------------
    void RequestTarget(const float t[4]) {
        taskENTER_CRITICAL(&req_mux_);
        for (int i = 0; i < 4; i++) req_target_[i] = t[i];
        req_seq_++;
        taskEXIT_CRITICAL(&req_mux_);
    }

    void CarStop() {
        float z[4] = {0, 0, 0, 0};
        RequestTarget(z);
    }

    static int ClampInt(int v, int lo, int hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }

    // 读取控车可调参数：NVS "car" 优先，缺失项用 car_tuning.h 的默认值，并夹到合法范围。
    // 值有变化且 log_change 时打日志 + 上报一条 driver/cfg（方便看板确认）。
    void ReloadCarCfg(bool log_change) {
        int run_ms = CAR_DEFAULT_RUN_MS;
        int speed = CAR_DEFAULT_SPEED_PCT;
        int max_pct = CAR_DEFAULT_MAX_PCT;
        int arc = CAR_DEFAULT_ARC_INNER_PCT;
        int trim[4] = {CAR_DEFAULT_TRIM_PCT, CAR_DEFAULT_TRIM_PCT,
                       CAR_DEFAULT_TRIM_PCT, CAR_DEFAULT_TRIM_PCT};
        {
            Settings cfg(CAR_CFG_NVS_NS, false);
            run_ms = ClampInt(cfg.GetInt(CAR_CFG_KEY_RUN_MS, CAR_DEFAULT_RUN_MS),
                              CAR_RUN_MS_MIN, CAR_RUN_MS_MAX);
            speed = ClampInt(cfg.GetInt(CAR_CFG_KEY_SPEED_PCT, CAR_DEFAULT_SPEED_PCT),
                             CAR_SPEED_PCT_MIN, CAR_SPEED_PCT_MAX);
            max_pct = ClampInt(cfg.GetInt(CAR_CFG_KEY_MAX_PCT, CAR_DEFAULT_MAX_PCT),
                               CAR_MAX_PCT_MIN, CAR_MAX_PCT_MAX);
            arc = ClampInt(cfg.GetInt(CAR_CFG_KEY_ARC_INNER, CAR_DEFAULT_ARC_INNER_PCT),
                           CAR_ARC_INNER_MIN, CAR_ARC_INNER_MAX);
            static const char* const kTrimKeys[4] = {CAR_CFG_KEY_TRIM_A, CAR_CFG_KEY_TRIM_B,
                                                     CAR_CFG_KEY_TRIM_C, CAR_CFG_KEY_TRIM_D};
            for (int i = 0; i < 4; i++) {
                trim[i] = ClampInt(cfg.GetInt(kTrimKeys[i], CAR_DEFAULT_TRIM_PCT),
                                   CAR_TRIM_PCT_MIN, CAR_TRIM_PCT_MAX);
            }
        }
        if (speed > max_pct) speed = max_pct;
        bool changed = (run_ms != car_run_ms_) || (speed != car_speed_pct_) ||
                       (max_pct != car_max_pct_) || (arc != car_arc_inner_pct_);
        for (int i = 0; i < 4; i++) {
            if (trim[i] != car_trim_pct_[i]) changed = true;
        }
        car_run_ms_ = run_ms;
        car_speed_pct_ = speed;
        car_max_pct_ = max_pct;
        car_arc_inner_pct_ = arc;
        for (int i = 0; i < 4; i++) car_trim_pct_[i] = trim[i];
        if (changed && log_change) {
            char rep[160];
            snprintf(rep, sizeof(rep),
                     "控车参数：时长 %d ms / 默认速度 %d%% / 上限 %d%% / 转向内侧比 %d%% / 四轮配平 A%d B%d C%d D%d%%",
                     run_ms, speed, max_pct, arc, trim[0], trim[1], trim[2], trim[3]);
            ESP_LOGI(TAG, "%s", rep);
            ReportEnqueue("driver", "cfg", "I", rep);
        }
    }

    // dir: 'f'/'b'/'l'/'r'，pct 0-100（受 car_max_pct_ 限幅）；
    // 其中 'l'/'r' 是原地打转，供语音“原地转圈”/单轮调试等使用
    void CarMove(char dir, int pct) {
        if (pct < 0) pct = 0;
        int max_pct = car_max_pct_;
        if (pct > max_pct) pct = max_pct;
        if (pct == 0) {
            CarStop();
            return;
        }
        float v = pct / 100.0f;
        float t[4];
        switch (dir) {
            case 'f': t[0] =  v; t[1] =  v; t[2] =  v; t[3] =  v; break; // 前进
            case 'b': t[0] = -v; t[1] = -v; t[2] = -v; t[3] = -v; break; // 后退
            case 'l': t[0] = -v; t[1] =  v; t[2] = -v; t[3] =  v; break; // 原地左转圈：左轮倒、右轮进
            case 'r': t[0] =  v; t[1] = -v; t[2] =  v; t[3] = -v; break; // 原地右转圈：左轮进、右轮倒
            default:  CarStop(); return;
        }
        RequestTarget(t);
    }

    // 行进中转向（弧线，跑 car_run_ms_ 自动停）：'l' 向左跑、'r' 向右跑
    // 外侧轮全速前进；内侧轮按 car_arc_inner_pct_% 给（默认 0=内侧停转，负数=内侧反转）
    void CarArcTurn(char dir, int pct) {
        if (pct < 0) pct = 0;
        int max_pct = car_max_pct_;
        if (pct > max_pct) pct = max_pct;
        if (pct == 0) {
            CarStop();
            return;
        }
        float v = pct / 100.0f;
        float inner = v * (car_arc_inner_pct_ / 100.0f);
        float t[4];
        if (dir == 'l') {
            t[0] = inner; t[1] = v; t[2] = inner; t[3] = v;   // 左轮慢、右轮快 → 向左前方跑
        } else if (dir == 'r') {
            t[0] = v; t[1] = inner; t[2] = v; t[3] = inner;   // 右轮慢、左轮快 → 向右前方跑
        } else {
            CarStop();
            return;
        }
        RequestTarget(t);
    }

    // 单轮调试：idx 0=A 1=B 2=C 3=D，signed_pct 正=正转、负=反转（绝对值 1-上限）
    // 仍走 RequestTarget -> car_ctrl 状态机：方向校验（掩码内通道）、自动停、看门狗全部照旧
    void CarMoveWheel(int idx, int signed_pct) {
        if (idx < 0 || idx > 3) return;
        if (signed_pct == 0) {
            CarStop();
            return;
        }
        int mag = signed_pct < 0 ? -signed_pct : signed_pct;
        int max_pct = car_max_pct_;
        if (mag > max_pct) mag = max_pct;
        float v = (signed_pct < 0 ? -mag : mag) / 100.0f;
        float t[4] = {0, 0, 0, 0};
        t[idx] = v;
        RequestTarget(t);
    }

    // 左右方向统一入口（蓝牙/串口）：'l'/'r' 为弧线转弯（跑 car_run_ms_ 后自动停），
    // 与语音“向左转/向右转”一致；'f'/'b' 直行/后退；其它走 CarMove
    void CarDrive(char dir, int pct) {
        if (dir == 'l' || dir == 'r') {
            CarArcTurn(dir, pct);
        } else {
            CarMove(dir, pct);
        }
    }

    // -----------------------------------------------------------------------
    //  BLE 控车（离线可用）：手机通过 Nordic UART Service 写文本指令
    //  指令：f/b/l/r [1-30] | s | ? | ping | help；回调在 NimBLE 任务上下文执行，
    //  只做入队/投递，不直接碰 UART。
    // -----------------------------------------------------------------------
    static void CarBleCmdCb(char dir, int pct, void* ctx) {
        static_cast<N16R8CarBoard*>(ctx)->OnBleCmd(dir, pct);
    }
    static void CarBleConnCb(bool connected, void* ctx) {
        static_cast<N16R8CarBoard*>(ctx)->OnBleConn(connected);
    }

    void OnBleCmd(char dir, int pct) {
        char rep[96];
        snprintf(rep, sizeof(rep), "蓝牙控车 %c %d%%", dir, pct);
        ReportEnqueue("xiaozhi", "ble", "I", rep);
        ESP_LOGI(TAG, "[ble] 收到控车指令：%c %d%%", dir, pct);
        if (dir == 's') {
            CarStop();
        } else {
            // l/r 走 CarDrive -> CarArcTurn：向左/向右弧线跑 car_run_ms_ 后自动停（与语音一致）
            CarDrive(dir, pct);
        }
    }

    void OnBleConn(bool connected) {
        if (connected) {
            ESP_LOGI(TAG, "[ble] 手机蓝牙已连接");
            ReportEnqueue("xiaozhi", "ble", "I", "手机蓝牙已连接");
        } else {
            ESP_LOGI(TAG, "[ble] 手机蓝牙断开 → 自动停车");
            ReportEnqueue("xiaozhi", "ble", "W", "手机蓝牙断开 → 自动停车");
            CarStop();
        }
    }

    void InitializeBle() {
        uint8_t mac[6] = {0};
        esp_read_mac(mac, ESP_MAC_BT);
        char name[24];
        snprintf(name, sizeof(name), "XiaoZhi-Car-%02X%02X", mac[4], mac[5]);
        if (car_ble_start(name, &N16R8CarBoard::CarBleCmdCb, &N16R8CarBoard::CarBleConnCb, this)) {
            ESP_LOGI(TAG, "[ble] BLE 控车已启动：%s（可离线），服务 NUS，写 RX=指令 / TX=通知回复", name);
            ReportEnqueue("xiaozhi", "ble", "I", "BLE 控车已启动（离线可用）");
        } else {
            ESP_LOGE(TAG, "[ble] BLE 启动失败（语音控车不受影响）");
            ReportEnqueue("xiaozhi", "ble", "E", "BLE 启动失败");
        }
    }

    // -----------------------------------------------------------------------
    //  串口控车（本地调试）：监听 USB 调试口 UART0（stdin）的输入行
    //    指令：f/b/l/r [1-30] | s / stop | ? / status | ping | help
    //    与 BLE 同一套文本协议，直接投递到同一个 CarMove()/CarStop()，
    //    所以方向校验、3 秒自动停、看门狗、上报全部照旧生效。
    // -----------------------------------------------------------------------
    static void SerialReply(const char* s) {
        std::fprintf(stdout, "[ser] %s\n", s);
        std::fflush(stdout);
    }

    // 串口 cfg 命令：查看/修改控车可调参数（写 NVS "car"，立即生效、重启保持）
    //   cfg                     查看当前值
    //   cfg run <500-30000>     单次行驶/转向时长（ms）
    //   cfg speed <1-100>       默认速度（%）
    //   cfg max <1-100>         速度上限（%）
    //   cfg arc <-100-100>      转向时内侧轮速度比例（%）
    //   cfg trim a|b|c|d <50-150>  四轮配平（A左前 B右前 C左后 D右后，100=不修正）
    //   cfg reset               删除全部自定义项，恢复 car_tuning.h 默认值
    void HandleSerialCfg(const char* args) {
        while (*args == ' ') args++;
        char rep[160];
        if (*args == '\0') {
            snprintf(rep, sizeof(rep), "CFG run=%d speed=%d max=%d arc=%d trim=%d,%d,%d,%d",
                     (int)car_run_ms_, (int)car_speed_pct_,
                     (int)car_max_pct_, (int)car_arc_inner_pct_,
                     (int)car_trim_pct_[0], (int)car_trim_pct_[1],
                     (int)car_trim_pct_[2], (int)car_trim_pct_[3]);
            SerialReply(rep);
            return;
        }
        if (!std::strcmp(args, "reset")) {
            Settings cfg(CAR_CFG_NVS_NS, true);
            cfg.EraseKey(CAR_CFG_KEY_RUN_MS);
            cfg.EraseKey(CAR_CFG_KEY_SPEED_PCT);
            cfg.EraseKey(CAR_CFG_KEY_MAX_PCT);
            cfg.EraseKey(CAR_CFG_KEY_ARC_INNER);
            cfg.EraseKey(CAR_CFG_KEY_TRIM_A);
            cfg.EraseKey(CAR_CFG_KEY_TRIM_B);
            cfg.EraseKey(CAR_CFG_KEY_TRIM_C);
            cfg.EraseKey(CAR_CFG_KEY_TRIM_D);
            ReloadCarCfg(true);
            SerialReply("OK cfg reset");
            return;
        }
        // cfg trim a|b|c|d <50-150>
        char ch = 0;
        int tv = 0;
        if (std::sscanf(args, "trim %c %d", &ch, &tv) == 2) {
            ch = (char)std::tolower((unsigned char)ch);
            int idx = (ch == 'a') ? 0 : (ch == 'b') ? 1 : (ch == 'c') ? 2 : (ch == 'd') ? 3 : -1;
            if (idx < 0) {
                SerialReply("ERR trim channel must be a|b|c|d");
                return;
            }
            if (tv < CAR_TRIM_PCT_MIN || tv > CAR_TRIM_PCT_MAX) {
                snprintf(rep, sizeof(rep), "ERR trim must be %d-%d", CAR_TRIM_PCT_MIN, CAR_TRIM_PCT_MAX);
                SerialReply(rep);
                return;
            }
            static const char* const kTrimKeys[4] = {CAR_CFG_KEY_TRIM_A, CAR_CFG_KEY_TRIM_B,
                                                     CAR_CFG_KEY_TRIM_C, CAR_CFG_KEY_TRIM_D};
            {
                Settings cfg(CAR_CFG_NVS_NS, true);
                cfg.SetInt(kTrimKeys[idx], tv);
            }
            ReloadCarCfg(true);
            snprintf(rep, sizeof(rep), "OK cfg trim %c=%d | trim=%d,%d,%d,%d",
                     ch, tv, (int)car_trim_pct_[0], (int)car_trim_pct_[1],
                     (int)car_trim_pct_[2], (int)car_trim_pct_[3]);
            SerialReply(rep);
            return;
        }
        char key[16] = {0};
        int val = 0;
        if (std::sscanf(args, "%15s %d", key, &val) != 2) {
            SerialReply("ERR use: cfg | cfg run|speed|max|arc <value> | cfg trim a|b|c|d <value> | cfg reset");
            return;
        }
        const char* nvs_key = nullptr;
        int lo = 0, hi = 0;
        if (!std::strcmp(key, "run") || !std::strcmp(key, "run_ms") || !std::strcmp(key, "time")) {
            nvs_key = CAR_CFG_KEY_RUN_MS;       lo = CAR_RUN_MS_MIN;      hi = CAR_RUN_MS_MAX;
        } else if (!std::strcmp(key, "speed") || !std::strcmp(key, "speed_pct")) {
            nvs_key = CAR_CFG_KEY_SPEED_PCT;    lo = CAR_SPEED_PCT_MIN;   hi = CAR_SPEED_PCT_MAX;
        } else if (!std::strcmp(key, "max") || !std::strcmp(key, "max_pct")) {
            nvs_key = CAR_CFG_KEY_MAX_PCT;      lo = CAR_MAX_PCT_MIN;     hi = CAR_MAX_PCT_MAX;
        } else if (!std::strcmp(key, "arc") || !std::strcmp(key, "arc_inner")) {
            nvs_key = CAR_CFG_KEY_ARC_INNER;    lo = CAR_ARC_INNER_MIN;   hi = CAR_ARC_INNER_MAX;
        } else {
            snprintf(rep, sizeof(rep), "ERR unknown key %s", key);
            SerialReply(rep);
            return;
        }
        if (val < lo || val > hi) {
            snprintf(rep, sizeof(rep), "ERR %s must be %d-%d", key, lo, hi);
            SerialReply(rep);
            return;
        }
        {
            Settings cfg(CAR_CFG_NVS_NS, true);
            cfg.SetInt(nvs_key, val);
        }
        ReloadCarCfg(true);
        snprintf(rep, sizeof(rep), "OK cfg %s=%d | run=%d speed=%d max=%d arc=%d trim=%d,%d,%d,%d",
                 key, val, (int)car_run_ms_, (int)car_speed_pct_,
                 (int)car_max_pct_, (int)car_arc_inner_pct_,
                 (int)car_trim_pct_[0], (int)car_trim_pct_[1],
                 (int)car_trim_pct_[2], (int)car_trim_pct_[3]);
        SerialReply(rep);
    }

    void HandleSerialLine(const char* raw) {
        char s[64];
        int n = 0;
        for (const char* p = raw; *p && n < (int)sizeof(s) - 1; p++) {
            s[n++] = (char)std::tolower((unsigned char)*p);
        }
        s[n] = '\0';
        char* t = s;
        while (*t && std::isspace((unsigned char)*t)) t++;
        char* e = t + std::strlen(t);
        while (e > t && std::isspace((unsigned char)e[-1])) *--e = '\0';
        if (!*t) return;

        if (!std::strcmp(t, "?") || !std::strcmp(t, "status")) {
            char r[64];
            snprintf(r, sizeof(r), "ST %s", car_ble_get_status());
            SerialReply(r);
            return;
        }
        if (!std::strcmp(t, "ping")) { SerialReply("PONG"); return; }
        if (!std::strcmp(t, "help")) { SerialReply("f b l r [pct] w[a-d] [±pct] s ? ping cfg"); return; }
        if (!std::strncmp(t, "cfg", 3) && (t[3] == '\0' || t[3] == ' ')) {
            HandleSerialCfg(t + 3);
            return;
        }

        // 单轮调试指令：wa 20 / wa -20 / wa+20 / wa-20 / w a 20
        // A=0 左前, B=1 右前, C=2 左后, D=3 右后；与 b(back) 区分靠前缀 w
        if (t[0] == 'w') {
            const char* p = t + 1;
            while (*p == ' ') p++;
            if (*p && p[0] >= 'a' && p[0] <= 'd' &&
                (p[1] == '\0' || p[1] == ' ' || p[1] == '=' ||
                 p[1] == '+' || p[1] == '-' || std::isdigit((unsigned char)p[1]))) {
                int wi = p[0] - 'a';
                const char* q = p + 1;
                while (*q == ' ' || *q == '=') q++;
                int sign = 1;
                if (*q == '+') q++;
                else if (*q == '-') { sign = -1; q++; }
                if (!std::isdigit((unsigned char)*q)) {
                    SerialReply("ERR use: wa-wd [±1-30]");
                    return;
                }
                int val = atoi(q);
                int max_pct = car_max_pct_;
                if (val > max_pct) val = max_pct;
                int signed_pct = (val == 0) ? 0 : sign * val;
                char rr[24];
                snprintf(rr, sizeof(rr), "OK w%c %+d", 'a' + wi, signed_pct);
                SerialReply(rr);
                char rep[64];
                snprintf(rep, sizeof(rep), "串口控车 单轮 %c %+d%%", 'A' + wi, signed_pct);
                ReportEnqueue("xiaozhi", "ser", "I", rep);
                ESP_LOGI(TAG, "[ser] 收到单轮指令：%c %+d%%", 'A' + wi, signed_pct);
                CarMoveWheel(wi, signed_pct);
                return;
            }
        }

        char dir = 0;
        const char* rest = nullptr;
        if (!std::strcmp(t, "s") || !std::strcmp(t, "stop")) {
            dir = 's'; rest = "";
        } else if (!std::strncmp(t, "forward", 7)) { dir = 'f'; rest = t + 7; }
        else if (!std::strncmp(t, "back", 4))      { dir = 'b'; rest = t + 4; }
        else if (!std::strncmp(t, "left", 4))      { dir = 'l'; rest = t + 4; }
        else if (!std::strncmp(t, "right", 5))     { dir = 'r'; rest = t + 5; }
        else if ((t[0] == 'f' || t[0] == 'b' || t[0] == 'l' || t[0] == 'r') &&
                 (t[1] == '\0' || t[1] == ' ' || t[1] == '=' || std::isdigit((unsigned char)t[1]))) {
            dir = t[0]; rest = t + 1;
        } else {
            SerialReply("ERR use: f/b/l/r [1-30] s ?");
            return;
        }

        if (dir == 's') {
            SerialReply("OK s");
            ESP_LOGI(TAG, "[ser] 收到控车指令：停车");
            ReportEnqueue("xiaozhi", "ser", "I", "串口控车 停车");
            CarStop();
            return;
        }

        while (*rest && (std::isspace((unsigned char)*rest) || *rest == '=')) rest++;
        int pct = car_speed_pct_;
        if (*rest) {
            if (!std::isdigit((unsigned char)*rest)) {
                SerialReply("ERR speed 1-30");
                return;
            }
            int v = atoi(rest);
            if (v <= 0) {
                SerialReply("OK s");
                ESP_LOGI(TAG, "[ser] 收到控车指令：停车");
                ReportEnqueue("xiaozhi", "ser", "I", "串口控车 停车");
                CarStop();
                return;
            }
            int max_pct = car_max_pct_;
            pct = v > max_pct ? max_pct : v;
        }
        char r[24];
        snprintf(r, sizeof(r), "OK %c %d", dir, pct);
        SerialReply(r);
        char rep[64];
        snprintf(rep, sizeof(rep), "串口控车 %c %d%%", dir, pct);
        ReportEnqueue("xiaozhi", "ser", "I", rep);
        ESP_LOGI(TAG, "[ser] 收到控车指令：%c %d%%", dir, pct);
        // l/r 走 CarDrive -> CarArcTurn：弧线跑 car_run_ms_ 后自动停（与语音一致）
        CarDrive(dir, pct);
    }

    void SerialTaskLoop() {
        char line[80];
        int len = 0;
        while (true) {
            uint8_t ch = 0;
            ssize_t n = read(STDIN_FILENO, &ch, 1);
            if (n == 1) {
                if (ch == '\r' || ch == '\n') {
                    if (len > 0) {
                        line[len] = '\0';
                        HandleSerialLine(line);
                        len = 0;
                    }
                } else if (ch == 0x08 || ch == 0x7f) {   // 退格
                    if (len > 0) len--;
                } else if (len < (int)sizeof(line) - 1) {
                    line[len++] = (char)ch;
                }
            } else {
                vTaskDelay(pdMS_TO_TICKS(15));
            }
        }
    }

    static void SerialTaskEntry(void* arg) {
        static_cast<N16R8CarBoard*>(arg)->SerialTaskLoop();
    }

    void InitializeSerialConsole() {
        BaseType_t ok = xTaskCreate(&N16R8CarBoard::SerialTaskEntry, "ser_ctrl",
                                    4096, this, 2, &ser_task_);
        if (ok == pdPASS) {
            ESP_LOGI(TAG, "[ser] 串口控车已启动（UART0/USB 调试口）：f/b/l/r [1-30]  wa-wd [±1-30]  s  ?  ping");
        } else {
            ESP_LOGE(TAG, "[ser] 创建 ser_ctrl 任务失败");
        }
    }

    // -----------------------------------------------------------------------
    //  car_ctrl 任务：状态机（停车 / 方向校验重试 / 已验证运行）
    // -----------------------------------------------------------------------
    void ResetVerifySampling() {
        for (int i = 0; i < 4; i++) {
            verify_prev_sign_[i] = 0;
            verify_same_[i] = 0;
            verify_passed_[i] = false;
            verify_sample_[i] = 0;
        }
        verify_last_read_ms_ = 0;
        verify_t0_ = NowMs();
    }

    void LogExpect() {
        char line[128];
        int off = 0;
        for (int i = 0; i < 4; i++) {
            if (!(verify_need_mask_ & (1 << i))) continue;
            off += snprintf(line + off, sizeof(line) - off, "%s=期望%s ",
                            CH_NAME[i], verify_expect_[i] < 0 ? "负" : "正");
            if (off >= (int)sizeof(line) - 1) break;
        }
        ESP_LOGI(TAG, "[dir] %s", line);
    }

    void VerifySendAttempt() {
        ResetVerifySampling();
        SendCar(verify_target_[0], verify_target_[1], verify_target_[2], verify_target_[3]);
        if (verify_attempt_ == 1) {
            ESP_LOGI(TAG, "[dir] 目标 A=%.2f B=%.2f C=%.2f D=%.2f（第1/%d次）",
                     verify_target_[0], verify_target_[1], verify_target_[2], verify_target_[3],
                     VERIFY_MAX_TRY);
        } else {
            ESP_LOGI(TAG, "[dir] 第%d/%d次重发", verify_attempt_, VERIFY_MAX_TRY);
        }
        LogExpect();
    }

    void StartVerification(const float t[4]) {
        for (int i = 0; i < 4; i++) verify_target_[i] = t[i];
        wheel_diag_done_ = false;
        uint8_t need = 0;
        for (int i = 0; i < 4; i++) {
            if ((CAR_VERIFY_MASK & (1 << i)) && t[i] != 0.0f) {
                verify_expect_[i] = (int8_t)(t[i] > 0 ? enc_pol_[i] : -enc_pol_[i]);
                need |= (1 << i);
            } else {
                verify_expect_[i] = 0;
            }
        }
        verify_need_mask_ = need;
        verify_attempt_ = 1;
        verify_waiting_ = false;
        {
            char rep[96];
            snprintf(rep, sizeof(rep), "开始运动：目标 A=%.2f B=%.2f C=%.2f D=%.2f",
                     t[0], t[1], t[2], t[3]);
            ReportEnqueue("driver", "run", "I", rep);
        }

        // 掩码为 0 或目标路都不在校验范围：不校验直接跑
        if (need == 0) {
            SendCar(t[0], t[1], t[2], t[3]);
            for (int i = 0; i < 4; i++) verified_target_[i] = t[i];
            state_ = CarState::kRunning;
            run_start_ms_ = NowMs();
            last_feed_ms_ = run_start_ms_;
            ESP_LOGI(TAG, "[dir] 校验掩码=0，不校验直接运行");
            return;
        }

        state_ = CarState::kVerifying;
        VerifySendAttempt();
    }

    void VerifyFail(const char* why) {
        char detail[160];
        int off = snprintf(detail, sizeof(detail), "[dir] 第%d次失败：%s [", verify_attempt_, why);
        for (int i = 0; i < 4 && off < (int)sizeof(detail) - 1; i++) {
            if (!(verify_need_mask_ & (1 << i))) continue;
            off += snprintf(detail + off, sizeof(detail) - off, "%s 样本%+d(期望%s) ",
                            CH_NAME[i], verify_sample_[i],
                            verify_expect_[i] < 0 ? "负" : "正");
        }
        ESP_LOGW(TAG, "%s]", detail);
        ReportEnqueue("driver", "dir", "W", detail);

        SendCar(0, 0, 0, 0);   // 停车（last_car_ 归零）

        if (verify_attempt_ >= VERIFY_MAX_TRY) {
            state_ = CarState::kIdle;
            verify_waiting_ = false;
            ESP_LOGE(TAG, "[dir] 连续 %d 次未通过方向校验，已停车（查编码器/电机线或极性表 CAR_ENC_POL_*）",
                     VERIFY_MAX_TRY);
            return;
        }
        verify_attempt_++;
        verify_waiting_ = true;
        verify_pause_ms_ = NowMs();
    }

    void VerifySuccess() {
        for (int i = 0; i < 4; i++) verified_target_[i] = verify_target_[i];
        state_ = CarState::kRunning;
        verify_waiting_ = false;
        run_start_ms_ = NowMs();
        last_feed_ms_ = run_start_ms_;
        char line[128];
        int off = snprintf(line, sizeof(line), "[dir] 第%d次 OK：[", verify_attempt_);
        for (int i = 0; i < 4 && off < (int)sizeof(line) - 1; i++) {
            if (!(verify_need_mask_ & (1 << i))) continue;
            off += snprintf(line + off, sizeof(line) - off, "%s=%+d ", CH_NAME[i], verify_sample_[i]);
        }
        ESP_LOGI(TAG, "%s] 方向正确，保持运行", line);
        ReportEnqueue("driver", "dir", "I", line);
    }

    void TickVerifying() {
        uint32_t now = NowMs();

        if (verify_waiting_) {
            if (now - verify_pause_ms_ < VERIFY_RETRY_PAUSE_MS) return;
            verify_waiting_ = false;
            VerifySendAttempt();
            return;
        }

        if (now - verify_t0_ > VERIFY_WINDOW_MS) {
            VerifyFail("窗口超时（有轮未达到稳定转速）");
            return;
        }
        // 跳过驱动板起步瞬态（PID 反冲期），避免低速起步时误判“方向相反”
        if (now - verify_t0_ < VERIFY_SETTLE_MS) return;
        if (verify_last_read_ms_ != 0 && now - verify_last_read_ms_ < VERIFY_STEP_MS) return;
        verify_last_read_ms_ = now;

        int cnt[4];
        if (!ReadEnc(cnt)) return;

        for (int i = 0; i < 4; i++) {
            if (!(verify_need_mask_ & (1 << i)) || verify_passed_[i]) continue;
            int v = cnt[i];
            if (abs(v) < VERIFY_MIN_COUNTS) {   // 太小视为抖动（起步瞬间曾见 +21/+24）
                verify_same_[i] = 0;
                verify_prev_sign_[i] = 0;
                continue;
            }
            int sgn = (v > 0) ? 1 : -1;
            if (sgn == verify_prev_sign_[i]) verify_same_[i]++;
            else { verify_prev_sign_[i] = (int8_t)sgn; verify_same_[i] = 1; }
            verify_sample_[i] = v;
            if (verify_same_[i] >= 2) {          // 连续两次同号且足够大 → 该路已稳定
                if (sgn == verify_expect_[i]) {
                    verify_passed_[i] = true;
                } else {
                    char why[64];
                    snprintf(why, sizeof(why), "%s 方向相反", CH_NAME[i]);
                    VerifyFail(why);
                    return;
                }
            }
        }

        bool all = true;
        for (int i = 0; i < 4; i++)
            if ((verify_need_mask_ & (1 << i)) && !verify_passed_[i]) all = false;
        if (all) VerifySuccess();
    }

    // 抓一次四轮 20ms 编码器计数并上报看板（kind=wheel）。stage：运行中 / 停车前
    // 目标取 verified_target_（语音/蓝牙/串口控车统一走这里）
    void ReportWheelCounts(const char* stage) {
        int cnt[4];
        if (!ReadEnc(cnt)) return;
        ESP_LOGI(TAG, "[wheel] %s 20ms 计数 A=%d B=%d C=%d D=%d（目标 %.2f %.2f %.2f %.2f）",
                 stage, cnt[0], cnt[1], cnt[2], cnt[3],
                 verified_target_[0], verified_target_[1],
                 verified_target_[2], verified_target_[3]);
        char wr[144];
        snprintf(wr, sizeof(wr), "%s车轮计数 A=%d B=%d C=%d D=%d（目标 %.2f/%.2f/%.2f/%.2f）",
                 stage, cnt[0], cnt[1], cnt[2], cnt[3],
                 verified_target_[0], verified_target_[1],
                 verified_target_[2], verified_target_[3]);
        ReportEnqueue("driver", "wheel", "I", wr);
    }

    void TickRunning() {
        uint32_t now = NowMs();
        int run_ms = car_run_ms_;
        if (now - run_start_ms_ >= (uint32_t)run_ms) {
            ESP_LOGI(TAG, "运动到点（%d ms）→ 自动停车", run_ms);
            // 运行不足 800ms 或被提前叫停时，到点前补抓一次轮速计数
            if (!wheel_diag_done_) {
                wheel_diag_done_ = true;
                ReportWheelCounts("停车前");
            }
            SendCar(0, 0, 0, 0);
            char rep[96];
            snprintf(rep, sizeof(rep), "运动到点（%d ms）自动停车", run_ms);
            ReportEnqueue("driver", "stop", "I", rep);
            last_idle_stop_ms_ = now;
            state_ = CarState::kIdle;
            return;
        }
        if (now - last_feed_ms_ >= CAR_FEED_MS) {
            last_feed_ms_ = now;
            SendCar(verified_target_[0], verified_target_[1], verified_target_[2], verified_target_[3]);
        }
        // 运行约 800ms 时抓一次四轮 20ms 编码器计数，确认左右轮实际速度是否真的不同
        if (!wheel_diag_done_ && now - run_start_ms_ >= 800) {
            wheel_diag_done_ = true;
            ReportWheelCounts("运行中");
        }
    }

    // 空闲时静默重发停车帧（不改 last_car_ 之外的任何状态，不打日志避免刷屏）
    void SendIdleStop() {
        static const char kStopFrame[] = "$Car:0.00,0.00,0.00,0.00!";
        uart_write_bytes(CAR_UART_PORT, kStopFrame, sizeof(kStopFrame) - 1);
        for (int i = 0; i < 4; i++) last_car_[i] = 0.0f;
    }

    void StopNow(const char* why) {
        // 语音/蓝牙/按键提前叫停（运行不足 800ms）也补抓一次轮速计数，看板不缺记录
        if (state_ == CarState::kRunning && !wheel_diag_done_) {
            wheel_diag_done_ = true;
            ReportWheelCounts("停车前");
        }
        SendCar(0, 0, 0, 0);
        last_idle_stop_ms_ = NowMs();
        state_ = CarState::kIdle;
        verify_waiting_ = false;
        ESP_LOGI(TAG, "停车：%s", why);
        char rep[96];
        snprintf(rep, sizeof(rep), "停车：%s", why);
        ReportEnqueue("driver", "stop", "I", rep);
    }

    // 收到新目标请求
    void HandleNewRequest(const float req[4]) {
        if (AllZero(req)) {
            if (state_ != CarState::kIdle) StopNow("语音/蓝牙/按键停车");
            else SendCar(0, 0, 0, 0);
            return;
        }

        // 正在校验同一目标：不打断（别重启重试次数）
        if (state_ == CarState::kVerifying && SameTarget(req, verify_target_)) {
            ESP_LOGI(TAG, "[req] 同目标校验中，忽略重复请求");
            return;
        }

        // 已校验通过且目标不变：刷新 3 秒计时并重发喂狗
        if (state_ == CarState::kRunning && SameTarget(req, verified_target_)) {
            run_start_ms_ = NowMs();
            last_feed_ms_ = run_start_ms_;
            SendCar(verified_target_[0], verified_target_[1], verified_target_[2], verified_target_[3]);
            ESP_LOGI(TAG, "[req] 同目标续时，重新计 %d ms", (int)car_run_ms_);
            return;
        }

        // 新目标且当前在动/校验中：先 0 帧停车，留出 >20ms 周期再发新帧
        if (state_ != CarState::kIdle) {
            SendCar(0, 0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(ZERO_FRAME_HOLD_MS));
        }
        StartVerification(req);
    }

    void CarTaskLoop() {
        uint32_t last_seen_seq = 0;
        ReloadCarCfg(true);   // 启动先加载一次 NVS 控车参数
        car_cfg_check_ms_ = NowMs();
        for (;;) {
            // 每 2 秒复查一次 NVS：配网门户「控车参数」保存后几秒内自动生效
            if ((uint32_t)(NowMs() - car_cfg_check_ms_) >= URL_REFRESH_MS) {
                car_cfg_check_ms_ = NowMs();
                ReloadCarCfg(true);
            }
            float req[4];
            uint32_t seq;
            taskENTER_CRITICAL(&req_mux_);
            seq = req_seq_;
            for (int i = 0; i < 4; i++) req[i] = req_target_[i];
            taskEXIT_CRITICAL(&req_mux_);

            if (seq != last_seen_seq) {
                last_seen_seq = seq;
                HandleNewRequest(req);
            }

            switch (state_) {
                case CarState::kIdle: break;
                case CarState::kVerifying: TickVerifying(); break;
                case CarState::kRunning: TickRunning(); break;
            }

            // 空闲状态每秒补发一次停车帧：驱动板会保持最后一次速度直到收到新指令，
            // 补发可防止运动结束时的停车帧丢包/被干扰导致小车一直跑
            if (state_ == CarState::kIdle) {
                uint32_t now = NowMs();
                if ((uint32_t)(now - last_idle_stop_ms_) >= CAR_IDLE_STOP_MS) {
                    last_idle_stop_ms_ = now;
                    SendIdleStop();
                }
            }

            // 驱动板尚未握手成功：静止时每 LINK_RETRY_MS 自动重试一次握手
            if (!link_ok_ && state_ == CarState::kIdle &&
                (uint32_t)(NowMs() - link_retry_ms_) >= LINK_RETRY_MS) {
                link_retry_ms_ = NowMs();
                if (CarHandshakeOnce()) {
                    link_ok_ = true;
                    link_fail_cnt_ = 0;
                    drv_fail_streak_ = 0;
                    drv_last_poll_ms_ = NowMs() - REPORT_STATUS_PERIOD_MS;   // 链路恢复后马上轮询一次
                    drv_last_stat_ms_ = NowMs() - REPORT_STATUS_SNAPSHOT_PERIOD_MS;   // 并立即上报一次 driver/status 快照
                    ESP_LOGI(TAG, "[link] 周期重试握手成功：MOTOR_4CH_SET_OK，驱动板链路恢复（已重发参数+停车帧）");
                    ReportEnqueue("driver", "handshake", "I", "周期重试握手成功：MOTOR_4CH 链路恢复");
                } else {
                    link_fail_cnt_++;
                    ESP_LOGW(TAG, "[link] 周期重试握手仍无应答（第 %u 次，查 TX17→RX 交叉 / GND / 驱动板电源开关）",
                             (unsigned)link_fail_cnt_);
                    char rep[96];
                    snprintf(rep, sizeof(rep), "周期重试握手仍无应答（第 %u 次）", (unsigned)link_fail_cnt_);
                    ReportEnqueue("driver", "link", "W", rep);
                }
            }

            // 驱动板状态：每 5 秒轮询一次（电池/编码器 + 断链检测，供蓝牙查询与断链判断）；
            // driver/status 快照每 2 分钟（REPORT_STATUS_SNAPSHOT_PERIOD_MS）入队上报一次，
            // 入队后由 report_tx 实时发走，不等到下一分钟。
            uint32_t now_ms = NowMs();
            if ((uint32_t)(now_ms - drv_last_poll_ms_) >= REPORT_STATUS_PERIOD_MS) {
                drv_last_poll_ms_ = now_ms;
                if (link_ok_ && state_ == CarState::kIdle) {
                    PollDriverStatus(last_seen_seq);
                }
                UpdateBleStatus();
                if ((uint32_t)(now_ms - drv_last_stat_ms_) >= REPORT_STATUS_SNAPSHOT_PERIOD_MS) {
                    drv_last_stat_ms_ = now_ms;
                    ReportDriverStatus();
                }
            }

            // [btn-diag] 临时诊断：记录三个按键引脚的原始电平变化（空闲=1，按下=0）
            {
                static int last_u = -1, last_d = -1, last_c = -1;
                int u = gpio_get_level(VOLUME_UP_BUTTON_GPIO);
                int d = gpio_get_level(VOLUME_DOWN_BUTTON_GPIO);
                int c = gpio_get_level(CHAT_TOGGLE_BUTTON_GPIO);
                int b0 = gpio_get_level(ESP_BOOT_KEY_GPIO);
                int b40 = gpio_get_level(BOOT_BUTTON_GPIO);
                if (u != last_u || d != last_d || c != last_c) {
                    ESP_LOGI(TAG, "[btn-diag] UP(%d)=%d DOWN(%d)=%d CHAT(%d)=%d | BOOT0=%d KEY40=%d",
                             (int)VOLUME_UP_BUTTON_GPIO, u, (int)VOLUME_DOWN_BUTTON_GPIO, d,
                             (int)CHAT_TOGGLE_BUTTON_GPIO, c, b0, b40);
                    last_u = u;
                    last_d = d;
                    last_c = c;
                }
            }

            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    static void CarTaskEntry(void* arg) {
        static_cast<N16R8CarBoard*>(arg)->CarTaskLoop();
    }

    // -----------------------------------------------------------------------
    //  OLED SSD1306 @ I2C0
    // -----------------------------------------------------------------------
    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = { .enable_internal_pullup = 1 },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .scl_speed_hz = 400 * 1000,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .flags = { .dc_low_on_data = 0, .disable_control_phase = 0 },
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(display_i2c_bus_, &io_config, &panel_io_));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));

        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "SSD1306 init failed, use NoDisplay");
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));
        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT,
                                   DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    // 音量调整（±delta，限幅 0-100）；软件音量对 MAX98357A 生效并写入 NVS
    void AdjustVolume(int delta) {
        auto codec = GetAudioCodec();
        int volume = codec->output_volume() + delta;
        if (volume < 0) volume = 0;
        if (volume > 100) volume = 100;
        codec->SetOutputVolume(volume);
        char msg[32];
        snprintf(msg, sizeof(msg), "%s%d", Lang::Strings::VOLUME, volume);
        if (display_) {
            display_->ShowNotification(msg);
        }
        char rep[64];
        snprintf(rep, sizeof(rep), "音量键：音量 %d", volume);
        ReportEnqueue("xiaozhi", "click", "I", rep);
    }

    void InitializeButtons() {
        auto on_click = [this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                ReportEnqueue("xiaozhi", "click", "I", "短按 BOOT：进入 Wi-Fi 配网模式");
                EnterWifiConfigMode();
                return;
            }
            if (app.GetDeviceState() == kDeviceStateIdle && !app.IsChatEnabled()) {
                ReportEnqueue("xiaozhi", "click", "I", "短按 BOOT：小智聊天已关闭，忽略");
                if (display_) {
                    display_->ShowNotification("小智已关闭");
                }
                return;
            }
            ReportEnqueue("xiaozhi", "click", "I", "短按 BOOT：切换对话状态");
            app.ToggleChatState();
        };

        // 长按 BOOT 键 3 秒：任何状态下进入 Wi-Fi 配网模式（先发停车请求，避免轮子还在动）
        auto on_long_press = [this]() {
            ESP_LOGI(TAG, "BOOT 长按 %dms：请求进入配网模式", BOOT_LONG_PRESS_CONFIG_MS);
            ReportEnqueue("xiaozhi", "longpress", "I", "长按 BOOT 3 秒：请求进入 Wi-Fi 配网模式");
            CarStop();
            RequestEnterWifiConfigMode();
        };

        // KEY0(GPIO40，课程板) 与 BOOT(GPIO0，普通 DevKitC-1) 同时绑定
        boot_button_.OnClick(on_click);
        boot_button_.OnLongPress(on_long_press);
        esp_boot_button_.OnClick(on_click);
        esp_boot_button_.OnLongPress(on_long_press);

        // 音量+：短按 +10，长按 100
        volume_up_button_.OnClick([this]() {
            ESP_LOGI(TAG, "[btn] 音量+ 短按");
            AdjustVolume(+10);
        });
        volume_up_button_.OnLongPress([this]() {
            ESP_LOGI(TAG, "[btn] 音量+ 长按");
            GetAudioCodec()->SetOutputVolume(100);
            if (display_) {
                display_->ShowNotification(Lang::Strings::MAX_VOLUME);
            }
            ReportEnqueue("xiaozhi", "longpress", "I", "音量+ 长按：音量 100");
        });

        // 音量-：短按 -10，长按 0（静音）
        volume_down_button_.OnClick([this]() {
            ESP_LOGI(TAG, "[btn] 音量- 短按");
            AdjustVolume(-10);
        });
        volume_down_button_.OnLongPress([this]() {
            ESP_LOGI(TAG, "[btn] 音量- 长按");
            GetAudioCodec()->SetOutputVolume(0);
            if (display_) {
                display_->ShowNotification(Lang::Strings::MUTED);
            }
            ReportEnqueue("xiaozhi", "longpress", "I", "音量- 长按：静音 0");
        });

        // 聊天总开关：短按切换（关闭后不拾音、不响应唤醒词；状态存 NVS 重启保持）
        chat_toggle_button_.OnClick([this]() {
            ESP_LOGI(TAG, "[btn] 聊天开关 短按");
            auto& app = Application::GetInstance();
            const bool enable = !app.IsChatEnabled();
            app.SetChatEnabled(enable);
            ReportEnqueue("xiaozhi", "click", "I",
                          enable ? "聊天键：开启小智聊天" : "聊天键：关闭小智聊天");
        });
    }

    // 强制切配网的异步任务（给协议/音频一点收尾时间后再停网、开热点）
    static void ForceWifiConfigTask(void* arg) {
        auto* self = static_cast<N16R8CarBoard*>(arg);
        vTaskDelay(pdMS_TO_TICKS(300));
        esp_timer_stop(self->connect_timer_);
        WifiManager::GetInstance().StopStation();
        self->StartWifiConfigMode();
        vTaskDelete(nullptr);
    }

    // 长按进入配网：
    //   基类 EnterWifiConfigMode() 只接受 starting/idle/listening/speaking/notifying，
    //   在 connecting/activating 等状态会直接拒绝（只打 error 日志）。
    //   所以对不支持的状态，这里自行复位协议、停网后强制进入配网。
    void RequestEnterWifiConfigMode() {
        auto& app = Application::GetInstance();
        auto state = app.GetDeviceState();

        if (state == kDeviceStateWifiConfiguring || IsInWifiConfigMode()) {
            ESP_LOGI(TAG, "已在配网模式，忽略长按");
            return;
        }
        if (state == kDeviceStateUpgrading) {
            ESP_LOGW(TAG, "固件升级中，忽略长按配网");
            return;
        }
        if (state == kDeviceStateStarting || state == kDeviceStateIdle ||
            state == kDeviceStateSpeaking || state == kDeviceStateNotifying ||
            state == kDeviceStateListening) {
            ESP_LOGI(TAG, "BOOT 长按：EnterWifiConfigMode (state=%d)", (int)state);
            EnterWifiConfigMode();
            return;
        }

        ESP_LOGI(TAG, "BOOT 长按：当前状态 %d 不走基类入口，强制切换配网", (int)state);
        app.ResetProtocol();
        BaseType_t ok = xTaskCreate(&N16R8CarBoard::ForceWifiConfigTask, "wifi_cfg_force",
                                    4096, this, 2, nullptr);
        if (ok != pdPASS) {
            ESP_LOGE(TAG, "创建强制配网任务失败");
            // 创建任务失败时直接同步执行（不再延迟）
            esp_timer_stop(connect_timer_);
            WifiManager::GetInstance().StopStation();
            StartWifiConfigMode();
        }
    }

    // -----------------------------------------------------------------------
    //  MCP 工具：把小车能力暴露给大模型（只投递请求，不阻塞串口）
    // -----------------------------------------------------------------------
    void InitializeTools() {
        auto& mcp = McpServer::GetInstance();
        ReloadCarCfg(false);   // 注册工具前先读一次 NVS 控车参数

        // 当前“一次指令最多行驶”秒数文本（整数秒不带小数，如 2000 → "2"）
        auto sec_text = [](int ms) -> std::string {
            char b[24];
            if (ms % 1000 == 0) {
                snprintf(b, sizeof(b), "%d", ms / 1000);
            } else {
                snprintf(b, sizeof(b), "%.1f", ms / 1000.0);
            }
            return std::string(b);
        };
        const std::string max_sec = sec_text(car_run_ms_);
        const std::string move_desc =
            std::string("控制四驱小车行驶。direction 取值："
                        "forward=向前直行；back=向后退；"
                        "left=向左转弯（边走边向左前方弧线跑，约 ") + max_sec +
            " 秒后自动停）；"
            "right=向右转弯（边走边向右前方弧线跑，约 " + max_sec +
            " 秒后自动停）；"
            "spin_left=原地左转圈（原地打转）；spin_right=原地右转圈（原地打转）。"
            "用户说“向左转/左转/向左跑”用 left；说“向右转/右转/向右跑”用 right；"
            "用户说“原地转圈/原地打转/原地左转”用 spin_left；说“原地右转”用 spin_right。"
            "speed: 0-100 的速度百分比（代码上限 " + std::to_string((int)car_max_pct_) + "%）。"
            "duration: 可选，仅当用户明确说“走/跑/转 N 秒”时传入 N（秒），用于判断是否超限；"
            "实际一次指令最多只行驶 " + max_sec + " 秒。"
            "小车方向校验通过后自动行驶约 " + max_sec + " 秒后停止，需要继续行驶请再次调用。"
            "重要：一次语音指令最多只能行驶 " + max_sec + " 秒（小车没有避障功能）。"
            "如果用户要求的时长超过 " + max_sec + " 秒，照常调用本工具（小车会按上限行驶），"
            "并且必须把工具返回的那句话原样回复给用户。";
        mcp.AddTool("self.car.move", move_desc,
            PropertyList({
                Property("direction", kPropertyTypeString, std::string("forward")),
                Property("speed", kPropertyTypeInteger, (int)car_speed_pct_, 0, 100),
                Property("duration", kPropertyTypeInteger, 0, 0, 600),
            }),
            [this](const PropertyList& p) -> ReturnValue {
                std::string dir = p["direction"].value<std::string>();
                int pct = p["speed"].value<int>();
                int req_secs = p["duration"].value<int>();
                if (pct < 0) pct = 0;
                int max_pct = car_max_pct_;
                if (pct > max_pct) pct = max_pct;

                // 语音要求超过单次上限（默认 2 秒）：仍按上限行驶，并把固定提示语作为工具结果返回，
                // 由大模型原样说给用户听。
                int run_ms = car_run_ms_;
                std::string limit_reply;
                if (req_secs > 0 && req_secs * 1000 > run_ms) {
                    char msg[128];
                    if (run_ms % 1000 == 0) {
                        snprintf(msg, sizeof(msg), "目前没有躲避障碍物功能，一次指令，最多行驶%d秒。",
                                 run_ms / 1000);
                    } else {
                        snprintf(msg, sizeof(msg), "目前没有躲避障碍物功能，一次指令，最多行驶%.1f秒。",
                                 run_ms / 1000.0);
                    }
                    limit_reply = msg;
                    ESP_LOGI(TAG, "[mcp] 请求 %d 秒 > 上限 %d ms，回复：%s",
                             req_secs, run_ms, limit_reply.c_str());
                    char rep2[220];
                    snprintf(rep2, sizeof(rep2), "语音请求 %d 秒超上限 → 回复：%s",
                             req_secs, limit_reply.c_str());
                    ReportEnqueue("xiaozhi", "mcp", "W", rep2);
                }
                {
                    char rep[128];
                    snprintf(rep, sizeof(rep), "语音控车 move direction=%s speed=%d%% duration=%d",
                             dir.c_str(), pct, req_secs);
                    ReportEnqueue("xiaozhi", "mcp", "I", rep);
                }

                if (dir == "forward") {
                    CarMove('f', pct);
                } else if (dir == "back") {
                    CarMove('b', pct);
                } else if (dir == "left") {
                    CarArcTurn('l', pct);      // 向左弧线跑（时长 car_run_ms_）
                } else if (dir == "right") {
                    CarArcTurn('r', pct);      // 向右弧线跑（时长 car_run_ms_）
                } else if (dir == "spin_left" || dir == "spin" || dir == "circle") {
                    CarMove('l', pct);         // 原地左转圈（原地打转）
                } else if (dir == "spin_right") {
                    CarMove('r', pct);         // 原地右转圈（原地打转）
                } else {
                    CarStop();
                    return std::string("未知方向，已停车");
                }
                if (!limit_reply.empty()) {
                    return limit_reply;
                }
                return true;
            });

        mcp.AddTool("self.car.stop",
            "立即停止四驱小车。用户说停车/停/停下时调用。",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                ReportEnqueue("xiaozhi", "mcp", "I", "语音控车 stop：立即停车");
                CarStop();
                return true;
            });

        ESP_LOGI(TAG, "Car MCP tools registered (single-board direct UART mode)");
    }

public:
    N16R8CarBoard()
        : boot_button_(BOOT_BUTTON_GPIO, false, BOOT_LONG_PRESS_CONFIG_MS),
          esp_boot_button_(ESP_BOOT_KEY_GPIO, false, BOOT_LONG_PRESS_CONFIG_MS),
          volume_up_button_(VOLUME_UP_BUTTON_GPIO),
          volume_down_button_(VOLUME_DOWN_BUTTON_GPIO),
          chat_toggle_button_(CHAT_TOGGLE_BUTTON_GPIO) {
#if REPORT_ENABLE
        // 队列缓冲 1 分钟内的事件：优先放 PSRAM（省内部 SRAM，BLE 占了不少内部堆），失败再回落内部 RAM
#if CONFIG_SPIRAM
        report_q_ = xQueueCreateWithCaps(REPORT_QUEUE_LEN, sizeof(ReportEvent),
                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#endif
        if (!report_q_) {
            report_q_ = xQueueCreate(REPORT_QUEUE_LEN, sizeof(ReportEvent));
        }
#endif
        ReportEnqueue("xiaozhi", "boot", "I", "小智板启动：单板 N16R8（语音+控车）+ 异步上报");
        InitializeCarUart();
        CarHandshake();
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        InitializeButtons();
        InitializeTools();
        InitializeBle();
        InitializeSerialConsole();

        BaseType_t ok = xTaskCreate(&N16R8CarBoard::CarTaskEntry, "car_ctrl",
                                    6144, this, 5, &car_task_);
        if (ok != pdPASS) {
            ESP_LOGE(TAG, "创建 car_ctrl 任务失败");
        }
#if REPORT_ENABLE
        if (report_q_) {
            BaseType_t rok = xTaskCreate(&N16R8CarBoard::ReportTaskEntry, "report_tx",
                                         6144, this, 1, &report_task_);
            if (rok != pdPASS) {
                ESP_LOGE(TAG, "创建 report_tx 任务失败");
            }
        } else {
            ESP_LOGE(TAG, "创建上报队列失败，日志上报不可用");
        }
#endif
    }

    virtual AudioCodec* GetAudioCodec() override {
        static NoAudioCodecSimplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }

    virtual Led* GetLed() override {
        static GpioLed led(BUILTIN_LED_GPIO, 1);
        return &led;
    }
};

DECLARE_BOARD(N16R8CarBoard);
