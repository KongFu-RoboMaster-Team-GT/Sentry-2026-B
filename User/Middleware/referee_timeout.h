/**
 * @file referee_timeout.h
 * @brief 裁判系统掉线超时判定——固件与主机测试共享的唯一实现
 *
 * 只依赖 <stdint.h>。include 本头文件前，include 方必须已经提供：
 *   1. Referee_System_t 类型（含 Referee_Status / Last_Rx_Tick 字段）；
 *      固件见 dvc_referee.h，主机测试见 tests/stubs/dvc_referee.h。
 *   2. Referee_Status_ENABLE / Referee_Status_DISABLE 枚举。
 *   3. REFEREE_OFFLINE_TIMEOUT_MS 宏（未定义时此处给出默认 1000ms）。
 *
 * 为什么这样拆：主机测试不编译 dvc_referee.c，若把超时逻辑复制进测试
 * stub，测试覆盖的就是副本而非固件逻辑（曾出现逐字镜像、真实实现零覆盖）。
 * 抽出本头文件后，固件与测试共用同一份判定代码，测试注入自己的时间源。
 */

#ifndef REFEREE_TIMEOUT_H
#define REFEREE_TIMEOUT_H

#include <stdint.h>

#ifndef REFEREE_OFFLINE_TIMEOUT_MS
#define REFEREE_OFFLINE_TIMEOUT_MS 1000u
#endif

/* 唯一判定逻辑：ENABLE 且超过 REFEREE_OFFLINE_TIMEOUT_MS 无有效包即单向
 * 翻回 DISABLE；重新上线由收到新有效包时置回。两个 tick 先相减再比较，
 * now_tick 回绕时结果依然正确。ref == NULL 安全。 */
static inline void Referee_Timeout_Update_Ticked(Referee_System_t *ref, uint32_t now_tick) {
    if (ref == NULL) return;
    if (ref->Referee_Status == Referee_Status_ENABLE &&
        (uint32_t)(now_tick - ref->Last_Rx_Tick) > REFEREE_OFFLINE_TIMEOUT_MS) {
        ref->Referee_Status = Referee_Status_DISABLE;
    }
}

#endif /* REFEREE_TIMEOUT_H */
