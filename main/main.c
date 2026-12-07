
// main.c

#include "acc_driver.h"
#include "esp_log.h"
#include "test_acquisition.h"

#include "mpu6050_config.h"

static const char *TAG = "MPU6050";

static esp_err_t app_driver_init(void)
{
    esp_err_t ret = mpu6050_init();
    if (ret != ESP_OK) return ret;

    return device_configure_bandwidth_and_sample_rate(
        MPU6050_RATE_50HZ,
        BANDWIDTH_5_HZ);
}

void app_main(void)
{
    ESP_LOGI(TAG, "Initialisation");

    ESP_ERROR_CHECK(app_driver_init());

// To do - Note that setting CONFIG_MPU6050_RUN_TESTS to zero does not prevent test_acquisition.c from being compiled if it remains in CMake source list.

#if CONFIG_MPU6050_RUN_TESTS

    run_all_tests();  // no interrupts during the tests as they will interfere

#else

    ESP_ERROR_CHECK(mpu6050_start_acquisition());

#endif
}
