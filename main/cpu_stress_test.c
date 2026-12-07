
// cpu_stress_test.c

#include "mpu6050_config.h"

#if CONFIG_MPU6050_STRESS_TEST

#include "cpu_stress_test.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdint.h>

static void cpu_load_task(void *arg)
{
    volatile uint32_t counter = 0;

    while (1) {
        for (uint32_t i = 0; i < 100000; i++) {
            counter++;
        }

        vTaskDelay(1);
    }
}

esp_err_t cpu_stress_test_start(void)
{
    BaseType_t result = xTaskCreate(
        cpu_load_task,
        "cpu_load",
        2048,
        NULL,
        5,
        NULL
    );

    if (result != pdPASS) {
        return ESP_FAIL;
    }

    return ESP_OK;
}

#endif
