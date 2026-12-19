/* Adapted from stm32_mavlink/tests/imu. Exercise all three production drivers.
 * Simulate the ICM SPI bus, Bosch register transport, clock and RTOS. */
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "imu_api.h"
#include "bsp_config.h"
#include "imu_calib.h"
#include "imu_internal.h"
#include "imu_selftest.h"
#include "icm_acq.h"
#include "icm42688p.h"
#include "icm45686.h"
#include "common.h"
#include "bsp_platform.h"
#include "spi.h"
#include "task.h"
#include "cmsis_os.h"

#ifdef NDEBUG
#error "These tests require assertions."
#endif

SPI_HandleTypeDef hspi4 = {SPI4};
int error_id, test_flag;
static unsigned mask, fail_mask, task_count, notifications, cs;
static bool task_fail, dma_fail, configuring456;
static uint8_t registers[128], raw[14];
static void (*worker)(void *);
static jmp_buf blocked;
static unsigned waits;

void HAL_GPIO_WritePin(void *port, uint16_t pin, unsigned state)
{ (void)port; (void)pin; cs = state; }
static uint32_t config_clock_us;
static uint32_t last_icm45686_write_us;
void bsp_delay_us(uint32_t us) { config_clock_us += us; }
uint64_t bsp_time_us(void) { static uint64_t t; return ++t; }

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi, uint8_t *tx, uint16_t n, uint32_t timeout)
{
    (void)spi; (void)timeout;
    assert(cs == GPIO_PIN_RESET && n >= 2 && n <= 4);
    /* Inject failure after identity detection, at sensor power configuration. */
    if ((tx[0] == 0x10 && (fail_mask & 1)) ||
        (tx[0] == 0x4e && (fail_mask & 2))) return HAL_ERROR;
    /* Reproduce the board's successful SPI transfers that left the pin or
     * range at its reset value when written too early or in quick succession. */
    if (configuring456) {
        const uint32_t elapsed = config_clock_us - last_icm45686_write_us;
        last_icm45686_write_us = config_clock_us;
        if ((tx[0] == 0x18 || tx[0] == 0x1b || tx[0] == 0x1c) &&
            (registers[0x10] != 0x0f || elapsed < 50U ||
             registers[0x16] != 0 || registers[0x17] != 0)) {
            return HAL_OK;
        }
    }
    for (unsigned i = 1; i < n; ++i) registers[tx[0] + i - 1] = tx[i];
    if (tx[0] == 0x7f) {
        registers[0x7f] = 1; /* IREG_DONE */
        registers[0x10] = 0;
        registers[0x18] = 0x04;
        registers[0x1b] = registers[0x1c] = 0x06;
        last_icm45686_write_us = config_clock_us;
        configuring456 = true;
    }
    if (tx[0] == 0x11) configuring456 = false;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx,
                                         uint16_t n, uint32_t timeout)
{
    (void)spi; (void)timeout;
    assert(cs == GPIO_PIN_RESET && n >= 2 && n <= 15);
    unsigned addr = tx[0] & 0x7f;
    for (unsigned i = 1; i < n; ++i) rx[i] = registers[addr + i - 1];
    if (addr == 0x72) rx[1] = (mask & 1) ? 0xe9 : 0;
    if (addr == 0x75) rx[1] = (mask & 2) ? 0x47 : 0;
    if (addr == 0x19) rx[1] = 0x80; /* 45686 reset complete */
    if (addr == 0x2d && !configuring456) rx[1] = 0x10; /* 42688 reset complete */
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *spi, uint8_t *tx, uint8_t *rx, uint16_t n)
{
    (void)spi;
    assert(cs == GPIO_PIN_RESET && n == 15);
    assert(tx[0] == (g_imu_active_type == IMU_TYPE_ICM45686 ? 0x80 : 0x9d));
    if (dma_fail) return HAL_ERROR;
    memcpy(rx + 1, raw, sizeof(raw));
    return HAL_OK;
}
BaseType_t xTaskCreate(void (*entry)(void *), const char *name, unsigned stack,
                      void *arg, unsigned priority, TaskHandle_t *handle)
{
    (void)name; (void)arg;
    assert(stack && priority < configMAX_PRIORITIES);
    if (task_fail) return 0;
    ++task_count;
    worker = entry;
    *handle = (void *)1;
    return pdPASS;
}
uint32_t ulTaskNotifyTake(BaseType_t clear, uint32_t timeout)
{
    assert(clear == pdTRUE && timeout == portMAX_DELAY);
    if (waits++) longjmp(blocked, 1); /* Stop when the task blocks again. */
    return 1;
}
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken)
{ assert(task); *woken = pdFALSE; ++notifications; }

TickType_t xTaskGetTickCount(void) { return 0; }
void vTaskDelayUntil(TickType_t *wake, TickType_t period)
{ assert(wake && period); longjmp(blocked, 1); } /* one BMI poll */

/* Separate SPI chip selects. Only the accelerometer returns a dummy byte. */
static uint8_t accel_regs[128], gyro_regs[128];
static bool gyro_read_fail;

static int8_t read_bmi(uint8_t addr, uint8_t *dst, uint32_t n, void *die)
{
    assert(addr & 0x80);
    addr &= 0x7f;
    if (die == accel_regs) { assert(n > 1); *dst++ = 0xa5; --n; }
    if (die == gyro_regs && gyro_read_fail) return BMI08_E_COM_FAIL;
    assert(addr + n <= sizeof(accel_regs));
    memcpy(dst, (uint8_t *)die + addr, n);
    return BMI08_OK;
}

static int8_t write_bmi(uint8_t addr, const uint8_t *src, uint32_t n, void *die)
{
    assert(addr + n <= sizeof(accel_regs));
    if (die == accel_regs && addr == BMI08_REG_ACCEL_SOFTRESET && (fail_mask & 4))
        return BMI08_E_COM_FAIL;
    memcpy((uint8_t *)die + addr, src, n);
    return BMI08_OK;
}

static void delay_bmi(uint32_t us, void *die) { (void)us; (void)die; }
int8_t bmi08_interface_init(struct bmi08_dev *dev, uint8_t intf)
{
    assert(intf == BMI08_SPI_INTF);
    dev->intf = intf;
    dev->intf_ptr_accel = accel_regs;
    dev->intf_ptr_gyro = gyro_regs;
    dev->read = read_bmi;
    dev->write = write_bmi;
    dev->delay_us = delay_bmi;
    dev->read_write_len = 1024;
    return BMI08_OK;
}

static void near(float actual, float expected)
{ assert(fabsf(actual - expected) < 0.0001f); }
static void be(unsigned offset, int16_t value)
{ raw[offset] = (uint16_t)value >> 8; raw[offset + 1] = (uint8_t)value; }
static void run_worker(void)
{ waits = 0; if (setjmp(blocked) == 0) worker(NULL); }

/* A stationary sensor with constant bias, or a stalled data stream. */
static bool sampling;
void osDelay(uint32_t ms)
{
    assert(ms > 0);
    if (!sampling) return;
    ImuData sample = {.gyro = {0.1f, -0.2f, 0.3f},
                      .accel = {0.2f, -9.7f, -0.1f},
                      .timestamp = (uint32_t)bsp_time_us()};
    imu_publish(&sample);
}

static void check_calibration(void)
{
    imu_calib_run(2);
    assert(!g_imu_bias.valid); /* repeated reads of just one frame must time out */
    sampling = true;
    osDelay(2);
    imu_calib_run(IMU_CALIB_SAMPLES);
    assert(g_imu_bias.valid);
    osDelay(2);
    ImuData corrected;
    assert(imu_read(&corrected));
    for (unsigned i = 0; i < 3; ++i) {
        near(corrected.gyro[i], 0);
        near(corrected.accel[i], i == 2 ? 9.80665f : 0);
    }
}

static void check_bmi(void)
{
    /* Distinct little-endian signed axes expose wrong scale, sign or double remap. */
    const uint8_t a[] = {0, 0x10, 0, 0xe0, 0, 0x40}; /* +4096, -8192, +16384 */
    const uint8_t g[] = {0, 0xf0, 0, 0x20, 0, 0x40}; /* -4096, +8192, +16384 */
    memcpy(accel_regs + 0x12, a, sizeof(a));
    memcpy(gyro_regs + 0x02, g, sizeof(g));
    run_worker();
    ImuData out;
    assert(imu_read(&out) && g_imu_status.sample_count == 1);
#if defined(BOARD_ORIENT_VERTICAL)
    const float accel_g[] = {-3, -0.75f, 1.5f}, gyro_dps[] = {500, -125, 250};
#else
    const float accel_g[] = {-0.75f, -1.5f, 3}, gyro_dps[] = {-125, -250, -500};
#endif
    for (unsigned i = 0; i < 3; ++i) {
        near(out.accel[i], accel_g[i] * 9.80665f);
        near(out.gyro[i], gyro_dps[i] * 0.01745329252f);
    }
    gyro_read_fail = true;
    run_worker();
    assert(g_imu_status.sample_count == 1);

    /* Legacy register offsets, converted to the unrotated board frame. */
    imu_calib_load_stored();
    assert(g_imu_bias.valid);
    const float accel_counts[] = {53, 11, 62}, gyro_counts[] = {9.29f, 5.93f, -3.67f};
    for (unsigned i = 0; i < 3; ++i) {
        near(g_imu_bias.accel[i], accel_counts[i] * (6 * 9.80665f / 32768));
        near(g_imu_bias.gyro[i], gyro_counts[i] * (1000 * 0.01745329252f / 32768));
    }
}

static void decoder_test(void)
{
    for (unsigned chip = 0; chip < 2; ++chip) {
        bool (*decode)(const uint8_t *, ImuData *) = chip ? icm42688p_decode : icm45686_decode;
        unsigned a = chip ? 2 : 0, g = chip ? 8 : 6, t = chip ? 0 : 12;
        memset(raw, 0, sizeof(raw));
        be(a, 2048); be(a + 2, -4096); be(a + 4, 1024);
        be(g, 164); be(g + 2, -328); be(g + 4, 82); be(t, chip ? 13248 : 12800);
        ImuData out = {0};
        assert(decode(raw, &out));
        near(out.accel[0], 9.80665f); near(out.accel[1], -19.6133f);
        near(out.accel[2], 4.903325f);
        near(out.gyro[0], 0.174532925f); near(out.gyro[1], -0.34906585f);
        near(out.gyro[2], 0.0872664626f); near(out.temp, 125.0f);
        be(t, INT16_MIN); out.temp = 42.0f;
        assert(decode(raw, &out)); near(out.temp, 42.0f);
        for (unsigned offset = 0; offset < 6; offset += 2) {
            be(a + offset, INT16_MIN); assert(!decode(raw, &out)); be(a + offset, 0);
            be(g + offset, INT16_MIN); assert(!decode(raw, &out)); be(g + offset, 0);
        }
    }
}

static imu_type_t expected_imu(unsigned available)
{
    return (available & IMU_DETECTED_BMI088) ? IMU_TYPE_BMI088 :
           (available & IMU_DETECTED_ICM45686) ? IMU_TYPE_ICM45686 :
           (available & IMU_DETECTED_ICM42688) ? IMU_TYPE_ICM42688 : IMU_TYPE_NONE;
}

int main(int argc, char **argv)
{
    assert(argc == 4);
    mask = (unsigned)atoi(argv[1]); fail_mask = (unsigned)atoi(argv[2]);
    task_fail = atoi(argv[3]) != 0;
    /* 4 = both dies, 8 = only accel, 16 = only gyro. */
    accel_regs[0] = (mask & (4 | 8)) ? 0x1e : 0;
    gyro_regs[0] = (mask & (4 | 16)) ? 0x0f : 0;
    mask &= 7;
    decoder_test();
    ImuData out;
    assert(!imu_read(NULL)); assert(!imu_read(&out)); near(out.temp, 0);
    assert(!g_imu_status.running);
    assert(imu_detect() == expected_imu(mask));
    imu_type_t expected = expected_imu(mask & ~fail_mask);
    assert(imu_init() == (expected != IMU_TYPE_NONE));
    assert(imu_get_type() == expected);
    assert(g_imu_detected_mask == mask && g_imu_selftest.done);
    imu_start(); imu_start();
    assert(g_imu_status.running == (expected != IMU_TYPE_NONE && !task_fail));
    if (expected == IMU_TYPE_NONE || task_fail) {
        assert(task_count == 0 && !imu_read(&out));
        imu_calib_run(1);
        assert(!g_imu_bias.valid);
        if (expected != IMU_TYPE_NONE) assert(g_imu_status.start_result == INIT_TASK_ERROR);
        return 0;
    }
    assert(task_count == 1 && imu_init()); /* Initialization/start are idempotent. */
    if (expected == IMU_TYPE_BMI088) {
        check_bmi();
    } else {
        memset(raw, 0, sizeof(raw));
        unsigned a = expected == IMU_TYPE_ICM45686 ? 0 : 2;
        be(a, 2048);
        g_imu_bias.accel[0] = 1.0f; g_imu_bias.valid = 1;
        icm_acq_drdy_isr(); icm_acq_drdy_isr();
        assert(g_imu_status.missed_drdy_count == 1);
        icm_acq_done_isr();
        assert(notifications == 1 && g_imu_status.sample_count == 0);
        /* Second buffer may complete before parsing; third DRDY must drop. */
        icm_acq_drdy_isr(); icm_acq_done_isr(); icm_acq_drdy_isr();
        assert(g_imu_status.missed_drdy_count == 2);
        run_worker();
        assert(g_imu_status.sample_count == 2 && imu_read(&out));
#if defined(BOARD_ORIENT_VERTICAL)
        near(out.accel[0], 0); near(out.accel[1], -10.80665f);
#else
        near(out.accel[0], -10.80665f); /* axis mapping BEFORE bias */
#endif
        assert(out.timestamp == 2 && imu_get_data()->timestamp == out.timestamp);
        ImuData held = out;
        be(a, INT16_MIN); icm_acq_drdy_isr(); icm_acq_done_isr(); run_worker();
        assert(g_imu_status.invalid_sample_count == 1);
        assert(imu_read(&out) && out.timestamp == held.timestamp);
        dma_fail = true; icm_acq_drdy_isr();
        assert(g_imu_status.dma_start_error_count == 1 && cs == GPIO_PIN_SET);
        dma_fail = false; icm_acq_drdy_isr(); icm_acq_error_isr();
        assert(g_imu_status.spi_error_count == 1 && cs == GPIO_PIN_SET);
    }
    check_calibration();
    return 0;
}
