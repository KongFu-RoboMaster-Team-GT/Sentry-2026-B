/* LOWER only. Independent rotation veto, no heater, DMA or calibration.
 * Never learn an offset while the chassis could already be turning. */
#include "control_config.h"
#include "nav_body_gyro.h"
#if BOARD_ROLE == BOARD_LOWER && (NAV_BENCH_3MPS || NAV_BRIDGE_VERIFIED)
#include "spi.h"
#include "cmsis_os.h"
#include "BMI088driver.h"
#include "BMI088reg.h"

volatile nav_body_diag_t nav_body_diag;

static uint8_t gyro_spi(uint8_t *tx, uint8_t *rx, uint16_t size)
{
    HAL_StatusTypeDef result;
    HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_RESET);
    result = HAL_SPI_TransmitReceive(&hspi1, tx, rx, size, 1u);
    HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);
    return result == HAL_OK;
}

static uint8_t gyro_configure(void)
{
    static const uint8_t settings[][2] = {
        {BMI088_GYRO_RANGE, BMI088_GYRO_2000},
        {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set},
        {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE},
        {BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_HIGH},
        {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3},
        {BMI088_GYRO_CTRL, BMI088_DRDY_ON}
    };
    uint8_t tx[2] = {BMI088_GYRO_CHIP_ID | 0x80u, 0}, rx[2];
    unsigned i;
    if (!gyro_spi(tx, rx, 2) || rx[1] != BMI088_GYRO_CHIP_ID_VALUE) return 0;
    for (i = 0; i < sizeof(settings)/sizeof(settings[0]); ++i)
    {
        tx[0] = settings[i][0]; tx[1] = settings[i][1];
        if (!gyro_spi(tx, rx, 2)) return 0;
        osDelay(2);
        tx[0] |= 0x80u;
        if (!gyro_spi(tx, rx, 2) || rx[1] != settings[i][1]) return 0;
    }
    return 1;
}

/* EXTI5 is latched in hardware, NVIC remains disabled on LOWER. An old
 * register value cannot keep this gate alive without data-ready edges. */
__attribute__((noinline)) static uint8_t nav_body_poll(void)
{
    uint8_t tx[9] = {BMI088_GYRO_CHIP_ID | 0x80u}, rx[9];
    uint32_t mask, now;
    float rate2 = 0.0f;
    unsigned i;
    if (!__HAL_GPIO_EXTI_GET_IT(INT1_GYRO_Pin)) return 1;
    __HAL_GPIO_EXTI_CLEAR_IT(INT1_GYRO_Pin);
    now = HAL_GetTick();
    if (!gyro_spi(tx, rx, sizeof(tx)) || rx[1] != BMI088_GYRO_CHIP_ID_VALUE ||
        HAL_GetTick() - now > 1u)
    {
        nav_body_diag.valid = 0;
        ++nav_body_diag.errors;
        return 0;
    }
    /* Use the full vector so this veto does not rely on a vertical Z axis. */
    for (i = 3; i < 9; i += 2)
    {
        float r = (int16_t)(rx[i] | ((uint16_t)rx[i+1] << 8)) * BMI088_GYRO_2000_SEN;
        rate2 += r*r;
    }
    mask = __get_PRIMASK();
    __disable_irq();
    if (!nav_body_diag.valid || now - nav_body_diag.last_ms > NAV_GYRO_AGE_MS)
        nav_body_diag.since_ms = now;
    nav_body_diag.rate2 = rate2;
    nav_body_diag.last_ms = now;
    ++nav_body_diag.samples;
    nav_body_diag.valid = rate2 <= NAV_MAX_BODY_RATE * NAV_MAX_BODY_RATE;
    if (!nav_body_diag.valid) ++nav_body_diag.rejected;
    nav_body_diag.stable = nav_body_diag.valid && now - nav_body_diag.since_ms >= NAV_RATE_WINDOW_MS;
    __set_PRIMASK(mask);
    return 1;
}

uint8_t nav_body_gyro_ok(uint32_t now)
{
    return nav_body_diag.valid && nav_body_diag.stable &&
           now - nav_body_diag.last_ms <= NAV_GYRO_AGE_MS;
}

void nav_body_gyro_task(void const *arg)
{
    GPIO_InitTypeDef input = {0};
    (void)arg;
    input.Pin = INT1_GYRO_Pin;
    input.Mode = GPIO_MODE_IT_RISING;
    input.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(INT1_GYRO_GPIO_Port, &input);
    /* SPI1 is unused by other LOWER tasks. Keep the control loop preemptible. */
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    for (;;)
    {
        nav_body_diag.valid = 0;
        osDelay(100);
        if (HAL_SPI_Init(&hspi1) != HAL_OK || !gyro_configure())
        {
            ++nav_body_diag.errors;
            continue;
        }
        osDelay(50);
        __HAL_GPIO_EXTI_CLEAR_IT(INT1_GYRO_Pin);
        while (nav_body_poll()) osDelay(1);
    }
}
#endif
