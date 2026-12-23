#ifndef _CAR_BLE_H_
#define _CAR_BLE_H_

#include <stdbool.h>

// ---------------------------------------------------------------------------
//  小车 BLE 外设（NimBLE GATT Server，Nordic UART Service 风格）
//  手机无需联网：打开蓝牙 -> 连接 "XiaoZhi-Car-XXXX" ->
//    往 RX 特征写文本指令（如 "f 20"、"s"、"?"）-> TX 特征通知回复
//  指令：f/b/l/r [1-30]  前进/后退/左转/右转（速度%，默认 20，上限 30）
//        s / stop        停车
//        ? / status      查询状态（回 "ST <status>"）
//        ping            回 "PONG"
// ---------------------------------------------------------------------------
#ifdef __cplusplus
extern "C" {
#endif

// 控制指令回调（在 NimBLE 任务上下文调用）：
//   dir: 'f' / 'b' / 'l' / 'r' / 's'
//   pct: 0..30（已限幅）
typedef void (*car_ble_cmd_fn)(char dir, int pct, void* ctx);

// 连接状态回调：connected=true 已连接；false 已断开（调用方应自动停车）
typedef void (*car_ble_conn_fn)(bool connected, void* ctx);

// 启动 BLE 外设（幂等）。device_name 如 "XiaoZhi-Car-AB12"
bool car_ble_start(const char* device_name, car_ble_cmd_fn on_cmd, car_ble_conn_fn on_conn, void* ctx);

// 当前是否有手机连接
bool car_ble_is_connected(void);

// 更新状态快照（短文本 <= 40 字节），手机发 "?" 时回复 "ST <status>"
void car_ble_set_status(const char* status);

// 读取最近一次状态快照（供串口控制台的 "?" 查询复用）
const char* car_ble_get_status(void);

#ifdef __cplusplus
}
#endif

#endif // _CAR_BLE_H_
