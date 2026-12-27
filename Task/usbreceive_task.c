#include "usbreceive_task.h"
#include "dvc_referee.h"

void USBRECEIVE_TASK(void const *argument)
{
    for (;;) {
        uint8_t *reply; uint16_t len;
        pc_referee_status_t status;
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
        /* 掉线检测：数据停发也会走到这里（1ms 超时唤醒），保证状态及时翻转。 */
        Referee_Timeout_Update(&referee);
        taskENTER_CRITICAL();
        if (referee.Referee_Status == Referee_Status_ENABLE) {
            status.health = referee.Robot_Status.HP;
            status.fire_number = referee.Robot_Remaining_Ammo.Booster_17mm;
            status.heat = (float)referee.Robot_Power_Heat.shooter_17mm_barrel_heat;
            status.stop = referee.Game_Status.Stage_Enum != 4;
        } else {
            /* PC 协议布局固定不能加字段，用各自类型的非法哨兵值标记离线：
             * health/fire_number 正常恒 >=0，heat 正常恒 >=0。stop 置 1 是
             * 保守停射——裁判离线时热量/阶段数据冻结不可信。防止 PC 把
             * 冻结的旧值当真实值，与固件管控（已退默认）分叉误导操作手。 */
            status.health = -1;
            status.fire_number = -1;
            status.heat = -1.0f;
            status.stop = 1;
        }
        status.zone_is_ours = 0; /* Region/field not specified by host protocol. */
        taskEXIT_CRITICAL();
        pc_set_referee_status(&status);
        /* Bounded RX work and at most one TX attempt per wakeup. BUSY leaves
         * the reply queued; CDC owns a copy until transmit completes.
         * 应答队列的生产者(reply)与消费者(peek/pop)都在本任务里，天然串行，
         * 所以这里不需要临界区：关中断只会拉长 USB 发送的响应时间。 */
        pc_process_rx();
        if (pc_tx_peek(&reply, &len) && CDC_Transmit_FS(reply, len) == USBD_OK)
            pc_tx_pop();
    }
}
