
// test_acquisition.c

#include "mpu6050_config.h"



#if CONFIG_MPU6050_RUN_TESTS // conditional compile


#include "test_acquisition.h"
#include "MPU6050_registers.h"
#include "acc_driver.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"


#include "acc_driver_test.h"

static const char *TAG = "TEST";



//
// idf.py monitor 2>&1 | tee stress_test.log

/*
void run_stress_tests(void)
{
    unsigned passed = 0;
    unsigned failed = 0;
    unsigned iteration = 0;

    const size_t num_tests = sizeof(tests) / sizeof(tests[0]);

    while (1)
    {
        iteration++;

        ESP_LOGI(TAG, "Stress test iteration: %u", iteration);

        for (size_t i = 0; i < num_tests; i++)
        {
            esp_err_t ret = tests[i].test_function();

            if (ret == ESP_OK)
            {
                passed++;
            }
            else
            {
                failed++;

                ESP_LOGE(TAG, "Iteration %u: %s failed: %s",
                         iteration,
                         tests[i].name,
                         esp_err_to_name(ret));
            }
        }

        ESP_LOGI(TAG, "Cumulative results: Passed: %u, Failed: %u",
                 passed, failed);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

*/












static const test_case_t tests[] =
{
    {"Accelerometer reading", accel_reading_test}, // each test function itself calls directly any other functionality needed
    {"FIFO overflow test", fifo_overflow_test},
    {"Accumulation test", fifo_accumulation_test},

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


    // To do - restoration of the default ±2g range is attempted whether the test passes or fails, while preserving the original error code if cleanup also fails.


    typedef struct
    {
        device_range range_setting;
        unsigned expected_range;
        unsigned expected_sensitivity;
    } range_test_t;

    static const range_test_t range_tests[] =
    {
        {PLUS_MINUS_16G, 16, 2048},
        {PLUS_MINUS_8G,   8, 4096},
        {PLUS_MINUS_4G,   4, 8192},
        {PLUS_MINUS_2G,   2, 16384}

    };

    for (size_t i = 0; i < sizeof(range_tests) / sizeof(range_tests[0]); i++)
    {

        esp_err_t ret = device_set_range(range_tests[i].range_setting);
        if (ret != ESP_OK) return ret;

        unsigned device_range;
        unsigned device_sensitivity;

        ret = device_read_sensitivity_and_range(&device_range, &device_sensitivity);
        if (ret != ESP_OK) return ret;

        // Verify range and corresponding sensitivity

        if (device_range != range_tests[i].expected_range ||
            device_sensitivity != range_tests[i].expected_sensitivity)
        {

            ESP_LOGE(TAG, "Range or sensitivity mismatch");
            return ESP_FAIL;

        }

        ESP_LOGI(TAG, "Range: ±%u g, Sensitivity: %u LSB/g",
                 device_range, device_sensitivity);

        // now take a single 3 axis g reading after a short pause

        vTaskDelay(pdMS_TO_TICKS(200));

        g_acc_3_axis_sample reading;

        ret = device_read_g_acc_3_axis(&reading, device_sensitivity);
        if (ret != ESP_OK) return ret;

        // Verify that the Z measured acceleration remains approximately 1g regardless of the selected range
        // which is consistent with the sensor lying flat.
        // Could also check all three axes ie the acceleration magnitude

        if (reading.axis_reading[2] < 0.9f ||
            reading.axis_reading[2] > 1.1f)
        {
          ESP_LOGE(TAG, "Z-axis reading outside acceptable tolerance: %.3f g",
            reading.axis_reading[2]);
            return ESP_FAIL;
        }

    }

    return ESP_OK;




}

esp_err_t fifo_accumulation_test(void) // bandwidth fixed at BANDWIDTH_5_HZ throughout the FIFO accumulation test
{
    typedef struct
    {
        unsigned sample_rate_hz;
        unsigned delay_ms;
        unsigned expected_bytes;
    } accumulation_test_t;

    static const accumulation_test_t accumulation_tests[] =
    {
        {MPU6050_RATE_50HZ, 100, 30},
        {MPU6050_RATE_200HZ,   100, 120},
        {MPU6050_RATE_1000HZ,   100, 600}

    };


    // perform all tests
    for (size_t i = 0; i < sizeof(accumulation_tests) / sizeof(accumulation_tests[0]); i++)
    {
      // configure for the test
      mpu6050_sample_rate_t fifo_sample_rate_hz = accumulation_tests[i].sample_rate_hz;

      device_bandwidth_hz accelerometer_bandwidth = BANDWIDTH_5_HZ;

      esp_err_t ret = device_configure_bandwidth_and_sample_rate(fifo_sample_rate_hz, accelerometer_bandwidth);
      if (ret != ESP_OK) return ret;

       // enable fifo
      ret = mpu6050_test_enable_fifo();
      if (ret != ESP_OK) return ret;

       vTaskDelay(pdMS_TO_TICKS(accumulation_tests[i].delay_ms)); // accumulate samples

        uint16_t fifo_count;

        ret = mpu6050_test_count_fifo_bytes(&fifo_count);

        // disable the FIFO immediately after reading its byte count
        esp_err_t cleanup_ret = mpu6050_test_disable_fifo();

        if (cleanup_ret != ESP_OK) {
           ESP_LOGE(TAG, "Failed to disable FIFO");
        }

        if (ret != ESP_OK) return ret;
        if (cleanup_ret != ESP_OK) return cleanup_ret;

        // Calculate tolerance (10%, minimum 6 bytes)
        unsigned expected_bytes = accumulation_tests[i].expected_bytes;
        unsigned tolerance = expected_bytes / 10;

        if (tolerance < 6)
        {
            tolerance = 6; // need validating on the hardware.
        }

        ESP_LOGI(TAG, "Sample rate: %u Hz, Expected: %u bytes, Actual: %u bytes",
                 fifo_sample_rate_hz, expected_bytes, (unsigned)fifo_count);

        // Verify FIFO accumulation
        if (fifo_count < expected_bytes - tolerance ||
            fifo_count > expected_bytes + tolerance)

            {
            ESP_LOGE(TAG, "FIFO accumulation outside acceptable tolerance");

            return ESP_FAIL;
        }


            }

              return ESP_OK;

            }


esp_err_t fifo_overflow_test(void)
      {
          typedef struct {
              mpu6050_sample_rate_t sample_rate;
              uint32_t delay_ms;
          } fifo_overflow_test_config_t;

          static const fifo_overflow_test_config_t test_configs[] = {
              {MPU6050_RATE_50HZ,   5000},
              {MPU6050_RATE_100HZ,  2500},
              {MPU6050_RATE_200HZ,  1500},
              {MPU6050_RATE_500HZ,  1000},
              {MPU6050_RATE_1000HZ,  500}
          };

          for (size_t i = 0;
               i < sizeof(test_configs) / sizeof(test_configs[0]);
               i++)
          {
              bool overflowed = false;
              uint16_t fifo_count;

              ESP_LOGI(TAG, "Testing FIFO overflow at %u Hz",
                       (unsigned)test_configs[i].sample_rate);

              // Configure sample rate
              esp_err_t ret = device_configure_bandwidth_and_sample_rate(
                  test_configs[i].sample_rate, BANDWIDTH_5_HZ);

              if (ret != ESP_OK) return ret;

              // Enable FIFO
              ret = mpu6050_test_enable_fifo();
              if (ret != ESP_OK) goto cleanup;

              // Allow FIFO to overflow
              vTaskDelay(pdMS_TO_TICKS(test_configs[i].delay_ms));

              // Detect and reset overflow
              ret = mpu6050_test_check_and_reset_fifo_overflow(&overflowed);
              if (ret != ESP_OK) goto cleanup;

              if (!overflowed)
              {
                  ESP_LOGE(TAG, "Expected FIFO overflow was not detected");
                  ret = ESP_FAIL;
                  goto cleanup;
              }

              // Verify FIFO reset
              ret = mpu6050_test_count_fifo_bytes(&fifo_count);
              if (ret != ESP_OK) goto cleanup;

              if (fifo_count > FIFO_OVERFLOW_BYTE_TOLERANCE)
              {
                  ESP_LOGE(TAG, "FIFO reset verification failed: %u bytes",
                           fifo_count);

                  ret = ESP_FAIL;
                  goto cleanup;
              }

          cleanup:
              {
                  esp_err_t cleanup_ret = mpu6050_test_disable_fifo();

                  if (ret != ESP_OK) return ret;
                  if (cleanup_ret != ESP_OK) return cleanup_ret;
              }

              ESP_LOGI(TAG, "FIFO overflow recovery: PASS");
          }

          return ESP_OK;
      }


#endif // CONFIG_MPU6050_RUN_TESTS
