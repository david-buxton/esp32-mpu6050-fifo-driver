
// acc_driver_test.h

#ifndef ACC_DRIVER_TEST_H
#define ACC_DRIVER_TEST_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#include "mpu6050_config.h"

#if CONFIG_MPU6050_RUN_TESTS

esp_err_t mpu6050_test_enable_fifo(void);

esp_err_t mpu6050_test_disable_fifo(void);

esp_err_t mpu6050_test_count_fifo_bytes(
    uint16_t *byte_count);

esp_err_t mpu6050_test_check_and_reset_fifo_overflow(
    bool *overflow_detected);

#endif

#endif
