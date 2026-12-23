#ifndef CAR_TUNING_H
#define CAR_TUNING_H

// ---------------------------------------------------------------------------
//  控车可调参数（默认值 + 取值范围 + NVS 键名）
//  运行时可通过两种方式修改（都会写入 NVS 命名空间 "car"，立即生效、重启保持）：
//    1) 配网门户 -> 高级设置 ->「控车参数」
//    2) USB 串口控制台： cfg / cfg run 3000 / cfg speed 30 / cfg max 30 / cfg arc 50 / cfg reset
//  这里的默认值只在 NVS 中没有对应项时生效。
// ---------------------------------------------------------------------------
#define CAR_CFG_NVS_NS          "car"
#define CAR_CFG_KEY_RUN_MS      "run_ms"        // 单次行驶/转向持续时长（毫秒）
#define CAR_CFG_KEY_SPEED_PCT   "speed_pct"     // 默认速度（%）
#define CAR_CFG_KEY_MAX_PCT     "max_pct"       // 速度上限（%）
#define CAR_CFG_KEY_ARC_INNER   "arc_inner_pct" // 转向时内侧轮 / 外侧轮 速度比例（%）
#define CAR_CFG_KEY_TRIM_A      "trim_a"        // 四轮配平：左前轮目标速度倍率（%）
#define CAR_CFG_KEY_TRIM_B      "trim_b"        // 四轮配平：右前轮目标速度倍率（%）
#define CAR_CFG_KEY_TRIM_C      "trim_c"        // 四轮配平：左后轮目标速度倍率（%）
#define CAR_CFG_KEY_TRIM_D      "trim_d"        // 四轮配平：右后轮目标速度倍率（%）

#define CAR_DEFAULT_RUN_MS        2000  // 默认一次指令最多跑 2 秒后自动停（无避障功能的安全上限）
#define CAR_DEFAULT_SPEED_PCT     30    // 默认速度 30%
#define CAR_DEFAULT_MAX_PCT       30    // 默认速度上限 30%
#define CAR_DEFAULT_ARC_INNER_PCT 0     // 默认内侧轮停转（外侧轮 30%）：驱动板对低速目标不降速，留比例差会走直线
                                       // 0=内侧停转（tank 转向）；负数=内侧反转，转弯更急（如 -30）；100=直行
#define CAR_DEFAULT_TRIM_PCT      100   // 四轮配平默认 100（不改速度）；跑偏时调慢轮加大、快轮减小

#define CAR_RUN_MS_MIN        500
#define CAR_RUN_MS_MAX        30000
#define CAR_SPEED_PCT_MIN     1
#define CAR_SPEED_PCT_MAX     100
#define CAR_MAX_PCT_MIN       1
#define CAR_MAX_PCT_MAX       100
#define CAR_ARC_INNER_MIN     (-100)
#define CAR_ARC_INNER_MAX     100
#define CAR_TRIM_PCT_MIN      50
#define CAR_TRIM_PCT_MAX      150

#endif // CAR_TUNING_H
