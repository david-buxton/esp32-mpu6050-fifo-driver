
// main.c

#include "acc_driver.h"
#include "esp_log.h"
#include "test_acquisition.h"

#include "cpu_stress_test.h"

#include "mpu6050_config.h"

static const char *TAG = "MPU6050";

static esp_err_t app_driver_init(void)
{
    esp_err_t ret = mpu6050_init();
    if (ret != ESP_OK) return ret;

    ret = device_set_range(PLUS_MINUS_2G); //verify application-level conversion across all four accelerometer ranges.
    ret = device_set_range(PLUS_MINUS_4G);
    ret = device_set_range(PLUS_MINUS_8G);
    //ret = device_set_range(PLUS_MINUS_16G);
    if (ret != ESP_OK) return ret;

    /*

    PLUS_MINUS_2G gives typical readings:

    I (3254) MPU6050: X: 0.020 g, Y: -0.009 g, Z: 0.983 g
    I (3254) MPU6050: Raw Z: 16110, Converted Z: 0.983 g

    PLUS_MINUS_4G gives typical readings:

    I (1164) MPU6050: X: 0.016 g, Y: -0.009 g, Z: 0.983 g
    I (1164) MPU6050: Raw Z: 8053, Converted Z: 0.983 g

    PLUS_MINUS_8G gives typical readings:

    I (744) MPU6050: X: 0.017 g, Y: -0.008 g, Z: 0.983 g
    I (744) MPU6050: Raw Z: 4027, Converted Z: 0.983 g

    PLUS_MINUS_16G gives typical readings:

    I (2834) MPU6050: X: 0.013 g, Y: -0.007 g, Z: 0.982 g
    I (2834) MPU6050: Raw Z: 2011, Converted Z: 0.982 g

    */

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

    run_all_tests();

#elif CONFIG_MPU6050_QUEUE_TEST

    ESP_ERROR_CHECK(mpu6050_start_acquisition());

    ESP_ERROR_CHECK(sample_queue_overflow_test()); // requires the interrupt-driven acquisition task to be running

#else

    ESP_ERROR_CHECK(mpu6050_start_acquisition());

    #if CONFIG_MPU6050_STRESS_TEST

    ESP_ERROR_CHECK(cpu_stress_test_start());

    #endif

    accel_3_axis_sample sample;
    g_acc_3_axis_sample g_sample;

    uint32_t samples_received = 0;  // stress test variables
    uint32_t read_failures = 0;

    while (1) {

        esp_err_t ret = mpu6050_read_sample(&sample, 100);

        samples_received++;

        if (ret != ESP_OK) {
            read_failures++;
            ESP_LOGW(TAG, "Sample read failed: %s",esp_err_to_name(ret));
            continue;
        }

        ret = mpu6050_convert_sample_to_g(&sample, &g_sample);

        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Sample conversion failed: %s",
                     esp_err_to_name(ret));
            continue;
        }


        // At 50 Hz diagnostic report approximately every five seconds
        if (samples_received % 250 == 0) {
            ESP_LOGI(TAG,
        "Received: %lu, Read failures: %lu, "
        "FIFO overflows: %lu, Dropped samples: %lu",
        (unsigned long)samples_received,
        (unsigned long)read_failures,
        (unsigned long)mpu6050_get_fifo_overflow_count(),
        (unsigned long)mpu6050_get_dropped_sample_count());
        }


        //ESP_LOGI(TAG, "X: %.3f g, Y: %.3f g, Z: %.3f g",
                 //g_sample.axis_reading[0],
                 //g_sample.axis_reading[1],
                 //g_sample.axis_reading[2]);

        //ESP_LOGI(TAG, "Raw Z: %d, Converted Z: %.3f g",
                 //sample.axis_reading[2],
                 //g_sample.axis_reading[2]);



    }


/*
Raw sample delivery and conversion to g are now working
The output shows:
- Consistent 20 ms sample intervals (50 Hz).
- Approximately 1g on the Z-axis.
- Near-zero acceleration on X and Y.
- No reported communication or conversion errors in this excerpt.



*/






#endif
}
