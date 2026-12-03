
// main.c

#include "acc_driver.h"
#include "esp_log.h"
#include "test_acquisition.h"

//#include "freertos/FreeRTOS.h" // for debugging i2c issue
//#include "freertos/task.h"      // for debugging i2c issue
//#include "esp_system.h" // for debugging i2c issue
//#include "esp_attr.h" // for debugging i2c issue

//RTC_NOINIT_ATTR static unsigned iterations;
//RTC_NOINIT_ATTR static unsigned passed;
//RTC_NOINIT_ATTR static unsigned failed;


static const char *TAG = "MPU6050";







#if ACTIVE_TEST == TEST_NONE || ACTIVE_TEST == TEST_FIFO_OVERFLOW

static esp_err_t device_interrupt_init(
    void) // configure GPIO interrupts, create the acquisition task and enable MPU6050 interrupts.
{

    /*  Enable interrupts   */

    esp_err_t ret = configure_interrupt_gpio();
    if (ret != ESP_OK)
        return ret;

    ret = device_start_acquisition_task();
    if (ret != ESP_OK)
        return ret;

    ret = device_enable_interrupt();
    if (ret != ESP_OK)
        return ret;

    return ESP_OK;
}

#endif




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


    unsigned fifo_sample_rate_hz = 1000;
    //unsigned fifo_sample_rate_hz = 50;
    device_bandwidth accelerometer_bandwidth = BANDWIDTH_5_HZ;

    ret = device_configure_bandwidth_and_fifo_rate(&fifo_sample_rate_hz, accelerometer_bandwidth);
    if (ret != ESP_OK)
        return ret;

    return ESP_OK;
}





static const test_case_t tests[] =
{
    {"Accelerometer reading", accel_reading_test},
    {"FIFO drain test", fifo_drain_test},
    {"FIFO overflow test", fifo_overflow_test},

};



void run_all_tests(void)
{
    unsigned passed = 0;
    unsigned failed = 0;

    size_t num_tests = sizeof(tests) / sizeof(tests[0]);

    for (size_t i = 0; i < num_tests; i++)
    {
        ESP_LOGI(TAG, "Running: %s", tests[i].name);

        esp_err_t ret = tests[i].test_function();

        if (ret == ESP_OK)
        {
            passed++;
            ESP_LOGI(TAG, "PASS");
        }
        else
        {
            failed++;
            ESP_LOGE(TAG, "FAIL: %s", esp_err_to_name(ret));
        }
    }

    ESP_LOGI(TAG, "Testing complete");
    ESP_LOGI(TAG, "Passed: %u", passed);
    ESP_LOGI(TAG, "Failed: %u", failed);
}



void app_main(void)
{

      //if (esp_reset_reason() != ESP_RST_SW)  //i2c issue debuggin
    //{
      //iterations = 0;
      //passed = 0;
      //failed = 0;
    //}



    ESP_LOGI(TAG, "Initialisation");
    ESP_ERROR_CHECK(app_driver_init());

    run_all_tests();








}
