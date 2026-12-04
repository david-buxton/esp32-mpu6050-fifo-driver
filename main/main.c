
// main.c

#include "acc_driver.h"
#include "esp_log.h"
#include "test_acquisition.h"

static const char *TAG = "MPU6050";

static esp_err_t app_driver_init(void) // Initialise and configure the I2C interface and hardware
{

    esp_err_t ret = bus_init();
    if (ret != ESP_OK)
        return ret;

    ret = device_init();
    if (ret != ESP_OK)
        return ret;

    ret = device_read_id();
    if (ret != ESP_OK)
        return ret;

    ret = device_wake();
    if (ret != ESP_OK)
        return ret;

    //unsigned fifo_sample_rate_hz = 1000; // Normal operation: FIFO warnings and I2C errors
    //unsigned fifo_sample_rate_hz = 500;
    //unsigned fifo_sample_rate_hz = 200;
    //unsigned fifo_sample_rate_hz = 100;
    unsigned fifo_sample_rate_hz = 50; // // Normal operation: No warnings or errors

    device_bandwidth accelerometer_bandwidth = BANDWIDTH_5_HZ;

    ret = device_configure_bandwidth_and_fifo_rate(&fifo_sample_rate_hz, accelerometer_bandwidth);
    if (ret != ESP_OK)
        return ret;

    return ESP_OK;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Initialisation");
    ESP_ERROR_CHECK(app_driver_init());

#if CONFIG_MPU6050_RUN_TESTS

    run_all_tests();

#else
    // normal operation
    ESP_ERROR_CHECK(device_enable_fifo());
    ESP_ERROR_CHECK(device_interrupt_init()); // prevents the acquisition task from competing with automated tests.

#endif
}
