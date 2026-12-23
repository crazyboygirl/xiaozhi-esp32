#pragma once

// ============================================================
// 唤醒阈值固件默认配置（唯一修改处；配网页面可运行时覆盖并存 NVS "wake"）
//   平时唤醒阈值      : WAKE_DEFAULT_THRESH        (默认 0.20)
//   说话期间唤醒阈值  : WAKE_DEFAULT_STRICT_THRESH (默认 0.38)
// 两个阈值都是 MultiNet 检测阈值：数值越小越灵敏，范围 0.01~0.99。
// 注：sdkconfig 的 CONFIG_CUSTOM_WAKE_WORD_THRESHOLD 只用于生成语音资源包
//     index.json 的命令元数据；固件启动后统一以本文件为准，不再从 Kconfig/index.json 取阈值。
// ============================================================
#define WAKE_CFG_NVS_NS              "wake"
#define WAKE_CFG_KEY_THRESH          "thresh"         // 配网页字段：唤醒灵敏度（阈值）
#define WAKE_CFG_KEY_STRICT_THRESH   "strict_thresh"  // 配网页字段：说话时灵敏度（阈值）
#define WAKE_DEFAULT_THRESH          0.20f            // 平时唤醒阈值默认值
#define WAKE_DEFAULT_STRICT_THRESH   0.38f            // 说话期间唤醒阈值默认值
#define WAKE_THRESH_MIN              0.01f
#define WAKE_THRESH_MAX              0.99f
