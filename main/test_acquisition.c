
// test_acquisition.c

#include "test_acquisition.h"
#include "MPU6050_registers.h"
#include "acc_driver.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "TEST";

static const test_case_t tests[] =
{
    {"Accelerometer reading", accel_reading_test}, // each test function itself calls directly any other functionality needed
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


/* Test functions */






esp_err_t accel_reading_test(void)
{




    typedef struct
    {
    int range_setting;
    unsigned expected_range;
    unsigned expected_sensitivity;
    } range_test_t;


    static const range_test_t range_tests[] = // ie an array of that type
    {
    {PLUS_MINUS_16G, 16, 2048},
    {PLUS_MINUS_8G,   8, 4096},
    {PLUS_MINUS_4G,   4, 8192},
    {PLUS_MINUS_2G,   2, 16384}

    };

    for (size_t i = 0; i < sizeof(range_tests) / sizeof(range_tests[0]); i++) // loop through each range setting
    {

          esp_err_t ret = device_set_range(range_tests[i].range_setting);
          if (ret != ESP_OK) return ret;

          unsigned device_range;
          unsigned device_sensitivity;

          ret = device_read_sensitivity_and_range(&device_range, &device_sensitivity);
          if (ret != ESP_OK) return ret;

          // Verify range and corresponding sensitivity

          if (device_range != device_sensitivity)
          {


            // function body;
            ESP_LOGE(TAG, "Range or sensitivity mismatch");
            return ESP_FAIL;


          }

          // now take a reading after a short pause



    /////////////////////////////////////////////////










    // set sensitivity (range)

    esp_err_t ret = device_set_range(PLUS_MINUS_2G);
    if (ret != ESP_OK) return ret;

    /* Then report range and sensitivity */

    unsigned device_range;
    unsigned device_sensitivity;

    ret = device_read_sensitivity_and_range(&device_range, &device_sensitivity);
    if (ret != ESP_OK) return ret;


    ESP_LOGI(TAG, "Accelerometer range: ±%u g", device_range);
    ESP_LOGI(TAG, "Accelerometer sensitivity: %u LSB/g", device_sensitivity);

    /* Then single 3 axis g read */

    g_acc_3_axis_sample reading;

    ret = device_read_g_acc_3_axis(&reading, device_sensitivity);
    if (ret != ESP_OK) return ret;

    ESP_LOGI("Test result", "X=%.3f g Y=%.3f g Z=%.3f g", reading.axis_reading[0], reading.axis_reading[1],
             reading.axis_reading[2]);

    return ESP_OK;
}






esp_err_t fifo_drain_test(void)

{
    uint16_t fifo_count_pre_drain;
    uint16_t fifo_count_post_drain;

    esp_err_t ret = device_enable_fifo();
    if (ret != ESP_OK) return ret;

    vTaskDelay(pdMS_TO_TICKS(100));

    ret = device_count_fifo_bytes(&fifo_count_pre_drain);
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "Initial FIFO bytes pre drain test: %u", (unsigned)fifo_count_pre_drain);

    //we drain bytes in samples only ie total bytes minus any bytes outside a sample
    size_t bytes_in_samples = fifo_count_pre_drain - (fifo_count_pre_drain % MPU6050_BYTES_PER_SAMPLE);


    // MPU6050 updates FIFO count in complete 6-byte sample increments
    //if (bytes_in_samples != fifo_count_pre_drain)
    //{
    //ESP_LOGW(TAG, "FIFO contains %u leftover bytes",
             //(unsigned)(fifo_count_pre_drain - bytes_in_samples));
    //}



    uint8_t data[1024];

    ESP_LOGI(TAG, "Checking bytes_in_samples");

    if (bytes_in_samples == 0 || bytes_in_samples > sizeof(data))
    {
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "access_register_read");

    ret = access_register_read(FIFO_R_W, data, bytes_in_samples);
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "FIFO bytes drained: %u", (unsigned)bytes_in_samples);

    // put a delay here?

    ret = device_count_fifo_bytes(&fifo_count_post_drain); // error
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "FIFO byte count post drain test: %u",
             (unsigned)fifo_count_post_drain);

    return ESP_OK;
}







esp_err_t fifo_overflow_test(void)
{
    uint16_t fifo_count = 0;

    ESP_LOGI(TAG, "Starting FIFO overflow test");

    esp_err_t ret = device_enable_fifo();
    if (ret != ESP_OK) return ret;

    ret = device_interrupt_init();
    if (ret != ESP_OK) return ret;

    vTaskDelay(pdMS_TO_TICKS(500)); // Allow normal acquisition

    ret = device_suspend_acquisition();
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "Acquisition suspended for 3 seconds");

    vTaskDelay(pdMS_TO_TICKS(3000)); // FIFO continues filling while task is suspended

    // report bytes in fifo
    ret = device_count_fifo_bytes(&fifo_count);
    if (ret != ESP_OK) return ret;

    if (ret == ESP_OK)
    {
        ESP_LOGI(TAG, "FIFO contains %u bytes",
                 (unsigned)fifo_count); // Expected result: Approximately 1024 bytes after 3 seconds, since the FIFO
                                        // fills in roughly 1.7 seconds at 100 Hz.
    }
    else
    {
        ESP_LOGE(TAG, "Failed to read FIFO count");
    }

    ret = device_resume_acquisition();
    return ret; // NB this test doesn't automatically verify success
}
