
//acc_driver.c

#include "MPU6050_registers.h"
#include "MPU6050_board.h"
#include "acc_driver.h"
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>

#include "driver/i2c_master.h"
#include "esp_attr.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <stdatomic.h>

#include "mpu6050_config.h"

#include "math.h"

#define MPU6050_MAX_BATCH_SAMPLES 32U
#define MPU6050_BYTES_PER_SAMPLE  6U // one complete mpu6050 3 - axis read
#define MPU6050_SAMPLE_QUEUE_LENGTH 128U

/*
Memory requirement for the sample delivery queue :
Each raw sample contains three int16_t values:
- Sample size: 6 bytes.
- Queue capacity: 128 samples.
- Queue storage: 768 bytes, plus FreeRTOS management overhead.
- Buffering capacity at 50 Hz: 2.56 seconds.
This is a modest memory requirement for the ESP32 Even at 1000 Hz,


*/

static const char *TAG = "MPU6050";

static QueueHandle_t sample_queue_handle = NULL;

static bool interrupt_gpio_configured = false;

static _Atomic uint32_t dropped_sample_count = 0;

static _Atomic uint32_t fifo_overflow_count = 0;

static unsigned cached_sensitivity = 0; // Avoid performing an I2C register read every time the application converts a sample

//I2C master bus specific configuration
static const i2c_master_bus_config_t master_bus_config = {
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .i2c_port = I2C_PORT,
    .scl_io_num = MPU6050_I2C_SCL_PIN,
    .sda_io_num = MPU6050_I2C_SDA_PIN,
    .glitch_ignore_cnt = 7, //default value
    .flags.enable_internal_pullup = true,
    };

//I2C device configuration
static const i2c_device_config_t device_config = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,  //standard 7-bit addressing
    .device_address = MPU6050_ID,
    .scl_speed_hz = MPU6050_I2C_SPEED,
    };

static i2c_master_bus_handle_t master_bus_handle = NULL;
static i2c_master_dev_handle_t MPU6050_device_handle = NULL;


// Private function forward declerations

static esp_err_t bus_init(void);
static esp_err_t device_init(void);
static esp_err_t device_read_id(void);
static esp_err_t device_wake(void);

static esp_err_t device_enable_fifo(void);
static esp_err_t device_disable_fifo(void);
static esp_err_t device_count_fifo_bytes(uint16_t *byte_count);
static esp_err_t check_and_reset_FIFO_overflow(bool *overflow_detected);

static esp_err_t device_interrupt_init(void);
static esp_err_t device_enable_interrupt(void);
static esp_err_t configure_interrupt_gpio(void);

static esp_err_t register_read(
    uint8_t register_address,
    uint8_t *buffer,
    size_t length);

esp_err_t mpu6050_init(void)
    {

      /* I2C and device configuration */

      esp_err_t ret = bus_init();
      if (ret != ESP_OK) return ret;

      ret = device_init();
      if (ret != ESP_OK) return ret;

      // To do-if initialisation fails after creating the I2C bus or device handle,
      // you should release the allocated resources to prevent resource leaks when
      // initialisation is retried.

      ret = device_read_id();
      if (ret != ESP_OK) return ret;

      return device_wake();  //chip needs to be awake to read sensors

    }

esp_err_t mpu6050_start_acquisition(void)
    {


      // get the sensitivity which will be used

      unsigned range;

      esp_err_t ret = device_read_sensitivity_and_range(
          &range, &cached_sensitivity);

      if (ret != ESP_OK) return ret;







      // create the sample delivery queue
          if (sample_queue_handle == NULL) {
        sample_queue_handle = xQueueCreate(
            MPU6050_SAMPLE_QUEUE_LENGTH,
            sizeof(accel_3_axis_sample)
        );

        if (sample_queue_handle == NULL) {
            return ESP_ERR_NO_MEM;
        }
        }

         ret = device_enable_fifo();
        if (ret != ESP_OK) return ret;

        ret = device_interrupt_init();
        if (ret != ESP_OK) {
            device_disable_fifo();
            return ret;
        }

        return ESP_OK;
    }


esp_err_t mpu6050_convert_sample_to_g(const accel_3_axis_sample *raw_sample, g_acc_3_axis_sample *g_sample)
{
    if (raw_sample == NULL || g_sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (cached_sensitivity == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    for (size_t i = 0; i < 3; i++) {
        g_sample->axis_reading[i] =
            (float)raw_sample->axis_reading[i] /
            cached_sensitivity;
    }

        return ESP_OK;
    }


/* Setup for reading data */

static esp_err_t device_read_multiple_fifo_samples(size_t sample_count, accel_3_axis_sample *sample) //we will use count and modify sample for the caller
    {

        /*
        FIFO is read in batches of 32no 6 byte samples = 192 bytes

        device_read_multiple_fifo_samples() allocates 192 bytes
        drain_fifo () allocates 192 bytes
        And they are called together so
        Combined stack usage for these buffers = 384 bytes, approx 10% of stack allocated to acquisition_task().

        Reasonable initial value balancing the need to drain FIFO quickly (transaction duration) with the risk of running out of stack
        */


        if (sample == NULL || sample_count == 0 || sample_count > MPU6050_MAX_BATCH_SAMPLES) {
        return ESP_ERR_INVALID_ARG;
        }

        uint8_t data[MPU6050_MAX_BATCH_SAMPLES * MPU6050_BYTES_PER_SAMPLE];

        esp_err_t ret = register_read(FIFO_R_W, data, sample_count * MPU6050_BYTES_PER_SAMPLE);  //Read only the requested bytes
        if (ret != ESP_OK) return ret;

        for (size_t j = 0; j < sample_count; j++) {
            for (int i = 0; i < 3; i++) {
                sample[j].axis_reading[i] =
                (int16_t)((data[j * MPU6050_BYTES_PER_SAMPLE + 2*i] << 8) |
                data[j * MPU6050_BYTES_PER_SAMPLE + 2*i + 1]);
              }
        }
        return ESP_OK;

    }

static TaskHandle_t acquisition_task_handle = NULL;

static esp_err_t drain_fifo(void)
    {
        accel_3_axis_sample samples[MPU6050_MAX_BATCH_SAMPLES];

        while (1) {
            uint16_t fifo_byte_count;

            esp_err_t ret = device_count_fifo_bytes(&fifo_byte_count);
            if (ret != ESP_OK) return ret;

            if (fifo_byte_count % MPU6050_BYTES_PER_SAMPLE != 0) {
            ESP_LOGW("MPU6050", "FIFO count not divisible by 6");
            }

            size_t sample_count = fifo_byte_count / MPU6050_BYTES_PER_SAMPLE;

            if (sample_count == 0) return ESP_OK;

            if (sample_count > MPU6050_MAX_BATCH_SAMPLES) sample_count = MPU6050_MAX_BATCH_SAMPLES;

            ret = device_read_multiple_fifo_samples(sample_count, samples);
            if (ret != ESP_OK) return ret;

            // Send samples to the queue
            for (size_t i = 0; i < sample_count; i++) {
                  if (xQueueSend(sample_queue_handle, &samples[i], 0) != pdPASS) { // Even if the queue is full, xQueueSend will not prevent acquisition task from running
                      ESP_LOGD(TAG, "Sample queue full, sample discarded");

                      atomic_fetch_add_explicit(&dropped_sample_count,  // counter only records how many samples were dropped, not their identities.
                                  1, memory_order_relaxed);

                      ESP_LOGD(TAG, "Sample queue full, sample discarded");

                  }
              }

            ESP_LOGD("MPU6050", "Read %u samples", (unsigned)sample_count);
        }
    }

// public getter
uint32_t mpu6050_get_dropped_sample_count(void)
{
    return atomic_load_explicit(&dropped_sample_count,
                                memory_order_relaxed);
}



static void acquisition_task(void *arg)
    {
        while (1) {

            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);  // wait for interrupt here

            bool overflowed = false;

            esp_err_t ret = check_and_reset_FIFO_overflow(&overflowed);

            if (ret != ESP_OK) {
            ESP_LOGE("MPU6050", "FIFO overflow check/recovery failed");
            continue; // back to waiting for interrupt
            }

            ret = drain_fifo();

            if (ret != ESP_OK) {
            ESP_LOGE("MPU6050", "FIFO drain failed");
            }
        }
    }

static esp_err_t device_start_acquisition_task(void)
    {
        if (acquisition_task_handle != NULL) {
        return ESP_ERR_INVALID_STATE;
        }

        BaseType_t ret = xTaskCreate(
        acquisition_task,          // Function to execute
        "mpu_acquisition",         // Task name
        4096,                      // maximum stack memory allocated to the task
        NULL,                      // Task argument
        5,                         // Priority
        &acquisition_task_handle
        );

        return ret == pdPASS ? ESP_OK : ESP_FAIL;
    }

/* Test-only helpers to access acquisition_task_handle to control (suspend/resume) acquisition_task */

esp_err_t device_suspend_acquisition(void)
    {
        if (acquisition_task_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
        }

        vTaskSuspend(acquisition_task_handle);
        return ESP_OK;
    }

esp_err_t device_resume_acquisition(void)
    {

        if (acquisition_task_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
        }

        vTaskResume(acquisition_task_handle);

        return ESP_OK;
    }


/* Private register read/write helper functions*/

static esp_err_t register_write(  // Write one byte to a register.
    uint8_t register_address,
    uint8_t value)
    {
        if (MPU6050_device_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
        }

        const uint8_t write_buffer[2] = {
        register_address,
        value
        };

        return i2c_master_transmit(
        MPU6050_device_handle,
        write_buffer,
        sizeof(write_buffer),
        1000);
    }

static esp_err_t register_read( // Read one or more consecutive register bytes.
    uint8_t register_address,
    uint8_t *buffer,
    size_t length)
    {
        if (MPU6050_device_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
        }

        if (buffer == NULL || length == 0) {
        return ESP_ERR_INVALID_ARG;
        }

        return i2c_master_transmit_receive(
        MPU6050_device_handle,
        &register_address,
        sizeof(register_address),
        buffer,
        length,
        1000); //ms
    }

esp_err_t access_register_read( // public helper for testing functionality
    uint8_t register_address,
    uint8_t *buffer,
    size_t length)
    {
        return register_read(
        register_address,
        buffer,
        length);
    }

static esp_err_t bus_init(void)
    {
        return i2c_new_master_bus(&master_bus_config, &master_bus_handle);
    }


static esp_err_t device_init(void)
    {
        if (master_bus_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
        }

        return i2c_master_bus_add_device(
        master_bus_handle,
        &device_config,
        &MPU6050_device_handle);
    }

static esp_err_t device_read_id(void)
    {

        uint8_t data_buffer;

        esp_err_t ret = register_read(
        WHO_AM_I,
        &data_buffer,
        sizeof(data_buffer));

        if (ret != ESP_OK) {
        return ret;
        }

        if (data_buffer != MPU6050_ID) {
        ESP_LOGE("MPU6050",
        "Unexpected device ID: 0x%02X",
        (unsigned)data_buffer);
        return ESP_ERR_INVALID_RESPONSE;
        }

        ESP_LOGI("MPU6050", "Device ID verified: 0x%02X",
        (unsigned)data_buffer);

        return ESP_OK;

    }

static esp_err_t device_wake(void)
    {
        uint8_t data_buffer;

        esp_err_t ret = register_read(
        PWR_MGMT_1,
        &data_buffer,
        sizeof(data_buffer));

        if (ret != ESP_OK) {
        return ret;
        }

        uint8_t result = data_buffer & ~MPU6050_SLEEP_BIT;

        ret = register_write(PWR_MGMT_1, result); // Clear sleep bit
        if (ret != ESP_OK) {
        return ret;
        }

        ret = register_read(
        PWR_MGMT_1,
        &data_buffer,
        sizeof(data_buffer));
        if (ret != ESP_OK) return ret;

        if (data_buffer & MPU6050_SLEEP_BIT) {  // Check sleep bit
        printf("Sensor waking error\n");
        return ESP_FAIL;
    }

    return ESP_OK;

    }

esp_err_t device_configure_bandwidth_and_sample_rate(mpu6050_sample_rate_t fifo_rate_hz, device_bandwidth_hz bandwidth)
    {

      // To do- Check we validate all argumentts before communicating with the hardware.


      /* Configure bandwidth */

      if (bandwidth < BANDWIDTH_5_HZ || bandwidth > BANDWIDTH_260_HZ) {
          return ESP_ERR_INVALID_ARG;
      }

      //uint8_t data_buffer;  // Read the register

      //esp_err_t ret = register_read(
          //CONFIG,
          //&data_buffer,
          //sizeof(data_buffer));

      //if (ret != ESP_OK) {
          //return ret;
      //}


      //ESP_LOGI(TAG, "Original CONFIG: 0x%02X", data_buffer);

      //uint8_t result = data_buffer & ~DLPF_CFG_MASK; // Clear DLPF_CFG[2:0] only

      uint16_t bandwidth_numerical_value_hz;
      uint8_t dlpf_cfg;

          switch (bandwidth) {
      case BANDWIDTH_260_HZ:
          dlpf_cfg = DLPF_BW_260_HZ;
          bandwidth_numerical_value_hz = 260;
          break;
      case BANDWIDTH_184_HZ:
          dlpf_cfg = DLPF_BW_184_HZ;
          bandwidth_numerical_value_hz = 184;
          break;
      case BANDWIDTH_94_HZ:
          dlpf_cfg = DLPF_BW_94_HZ;
          bandwidth_numerical_value_hz = 94;
          break;
      case BANDWIDTH_44_HZ:
          dlpf_cfg = DLPF_BW_44_HZ;
          bandwidth_numerical_value_hz = 44;
          break;
      case BANDWIDTH_21_HZ:
          dlpf_cfg = DLPF_BW_21_HZ;
          bandwidth_numerical_value_hz = 21;
          break;
      case BANDWIDTH_10_HZ:
          dlpf_cfg = DLPF_BW_10_HZ;
          bandwidth_numerical_value_hz = 10;
          break;
      case BANDWIDTH_5_HZ:
          dlpf_cfg = DLPF_BW_5_HZ;
          bandwidth_numerical_value_hz = 5;
          break;
      default:
          return ESP_ERR_INVALID_ARG; // needs to have a more useful error message. // DLPF_CFG = 7 is reserved so not permitted
        }

    /* Validate requested FIFO sample rate */

    switch (fifo_rate_hz)
    {

      case MPU6050_RATE_50HZ:
      case MPU6050_RATE_100HZ:
      case MPU6050_RATE_125HZ:
      case MPU6050_RATE_200HZ:
      case MPU6050_RATE_250HZ:
      case MPU6050_RATE_500HZ:
      case MPU6050_RATE_1000HZ: // Above this rate, accelerometer samples may be repeated in the FIFO
        break;

        default:
            ESP_LOGE(TAG, "Invalid FIFO sample rate");
            return ESP_ERR_INVALID_ARG;
    }

    /* Nyquist criterion */

    if ((unsigned)fifo_rate_hz < (2U * bandwidth_numerical_value_hz))
    {
        ESP_LOGE(TAG, "Sample rate too low for selected bandwidth");
        return ESP_ERR_INVALID_ARG;
    }

    // Now determine corresponding internal gyroscope rate Fi

    uint16_t fi_hz;

    if (dlpf_cfg == DLPF_BW_260_HZ)
    {
        fi_hz = 8000;
    }
    else
    {
        fi_hz = 1000;
    }


    // Calculate sample rate divider
    // SMPLRT_DIV = (Fi/Fs) - 1
    // Divider = (Fi/Fs)

    uint16_t divider = (fi_hz / (uint16_t)fifo_rate_hz) - 1U;

    if (divider > UINT8_MAX)
    {
        ESP_LOGE(TAG, "Sample rate divider outside valid range");
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t smplrt_div = (uint8_t)divider;

    // All arguments validated. Configure hardware.

    uint8_t data_buffer;

    esp_err_t ret = register_read(CONFIG, &data_buffer, 1);
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "Original CONFIG: 0x%02X", data_buffer);

    /* Preserve unrelated CONFIG register bits */

    uint8_t config_value =
        (data_buffer & ~DLPF_CFG_MASK) | dlpf_cfg;

    ret = register_write(CONFIG, config_value);
    if (ret != ESP_OK) return ret;

    ret = register_write(SMPLRT_DIV, smplrt_div);
    if (ret != ESP_OK) return ret;


    /* Read back hardware registers */

    uint8_t config_readback;
    uint8_t divider_readback;

    ret = register_read(CONFIG, &config_readback, 1);
    if (ret != ESP_OK) return ret;

    ret = register_read(SMPLRT_DIV, &divider_readback, 1);
    if (ret != ESP_OK) return ret;

    // Verify hardware configuration

    if ((config_readback & DLPF_CFG_MASK) != dlpf_cfg ||
        divider_readback != smplrt_div)
    {
        ESP_LOGE(TAG, "Register configuration verification failed");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "CONFIG: 0x%02X", config_readback);
    ESP_LOGI(TAG, "DLPF_CFG: %u", config_readback & DLPF_CFG_MASK);
    ESP_LOGI(TAG, "SMPLRT_DIV: %u", divider_readback);

    ESP_LOGI(TAG, "Bandwidth: %u Hz", bandwidth_numerical_value_hz);
    ESP_LOGI(TAG, "FIFO sample rate: %u Hz",
             fi_hz / (divider_readback + 1U));

    return ESP_OK;

    }


esp_err_t device_set_range(device_range range)
{

  if (sample_queue_handle != NULL) {    // Prevent range changes during acquisition
      return ESP_ERR_INVALID_STATE;
    }




    if (range < PLUS_MINUS_2G || range > PLUS_MINUS_16G) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data_buffer;  // Read the register

    esp_err_t ret = register_read(
        ACCEL_CONFIG,
        &data_buffer,
        sizeof(data_buffer));

    if (ret != ESP_OK) return ret;

    uint8_t result = data_buffer & ~AFS_SEL_MASK; // Clear bits 3 and 4 only
    uint8_t afs_sel;

    switch (range) {
        case PLUS_MINUS_2G:
            afs_sel = result | AFS_SEL_2G;
            break;

        case PLUS_MINUS_4G:
            afs_sel = result | AFS_SEL_4G;
            break;

        case PLUS_MINUS_8G:
            afs_sel = result | AFS_SEL_8G;
            break;

        case PLUS_MINUS_16G:
            afs_sel = result | AFS_SEL_16G;
            break;

        default:
            return ESP_ERR_INVALID_ARG;
    }

    return register_write(ACCEL_CONFIG, afs_sel);  // Write result back into register
}

esp_err_t device_read_sensitivity_and_range(unsigned *range, unsigned *sensitivity)
    {
        if (sensitivity == NULL || range == NULL ) {
        return ESP_ERR_INVALID_ARG;
        }

        /*
        First extract and process AFS_SEL (bits 4 and 3)
        */

        uint8_t data;

        esp_err_t ret = register_read(ACCEL_CONFIG, &data, 1);
        if (ret != ESP_OK) return ret;

        uint8_t afs_sel = (data >> 3) & 0x03;

        /* Secondly obtain the range */

        const unsigned range_table[4] = {
        2, 4, 8, 16
        };

        *range = range_table[afs_sel];

        /* Thirdly obtain the corresponding sensitivity */

        const unsigned sensitivity_table[4] = { // Sensitivity in LSB/g for ±2g, ±4g, ±8g, ±16g
        16384, 8192, 4096, 2048
        };

        *sensitivity = sensitivity_table[afs_sel];

        return ESP_OK;

    }

static esp_err_t device_disable_fifo(void)
    {
        esp_err_t ret = register_write(FIFO_EN, 0x00);  // disable all sensor writes to the FIFO
        if (ret != ESP_OK) return ret;

        return register_write(USER_CTRL, 0x00); // disable the FIFO hardware (assume no other features in this register are enabled)
    }

static esp_err_t check_fifo_empty(void)
{
    uint16_t fifo_count;

    esp_err_t ret = device_count_fifo_bytes(&fifo_count);
    if (ret != ESP_OK) return ret;

    if (fifo_count != 0)
    {
        ESP_LOGE(TAG, "FIFO not empty: %u bytes",
                 (unsigned)fifo_count);

        return ESP_FAIL;
    }

    return ESP_OK;
}


static esp_err_t device_enable_fifo(void) //starts data streaming into fifo as soon as it is called
    {
        esp_err_t ret = device_disable_fifo();
        if (ret != ESP_OK) return ret;

        // read and hence clear interrupt status

        uint8_t int_status;

        ret = register_read(INT_STATUS, &int_status, 1);
        if (ret != ESP_OK) return ret;

        // Reset FIFO

        ret = register_write(USER_CTRL, MPU6050_FIFO_RESET);    // setting bit2
        if (ret != ESP_OK) return ret;


        // Verify that FIFO_RESET bit has cleared

        vTaskDelay(pdMS_TO_TICKS(MPU6050_FIFO_RESET_DELAY_MS)); // Allow time for reset

        // verify reset bit has cleared

        uint8_t user_ctrl;

        ret = register_read(USER_CTRL, &user_ctrl, 1);
        if (ret != ESP_OK) return ret;

        if (user_ctrl & MPU6050_FIFO_RESET)
        {
            ESP_LOGE(TAG, "FIFO reset bit failed to clear");
            return ESP_ERR_TIMEOUT;
        }

        // immediately before enabling the FIFO hardware the FIFO byte count could be checked

        ret = check_fifo_empty();
        if (ret != ESP_OK) return ret;


        //enable FIFO hardware

        ret = register_write(USER_CTRL, MPU6050_FIFO_ENABLE);
        if (ret != ESP_OK) return ret;

        // Store accelerometer XYZ samples only, ie we are setting bit ACCEL_FIFO_EN

        return register_write(FIFO_EN, MPU6050_ACCEL_FIFO_ENABLE);
    }

static esp_err_t device_count_fifo_bytes(uint16_t *byte_count)
    {
        if (byte_count == NULL) {
        return ESP_ERR_INVALID_ARG;
        }

        uint8_t data[2];

        esp_err_t ret = register_read(FIFO_COUNTH, data, sizeof(data));     // Read FIFO_COUNTH and FIFO_COUNTL in one transaction
        if (ret != ESP_OK) {
        return ret;
        }

        *byte_count = ((uint16_t)data[0] << 8) | data[1];

        return ESP_OK;
    }



static esp_err_t check_and_reset_FIFO_overflow(bool *overflow_detected)
    {

        if (overflow_detected == NULL)
        return ESP_ERR_INVALID_ARG;

        *overflow_detected = false;

        uint8_t int_status;

        esp_err_t ret = register_read(INT_STATUS, &int_status, 1);  // reading this clears the overflow flag
        if (ret != ESP_OK) return ret;

        if ((int_status & 0x10) != 0) {
        *overflow_detected = true;

        atomic_fetch_add_explicit(&fifo_overflow_count, // count the overflow event
                          1, memory_order_relaxed);


        ESP_LOGW("MPU6050", "Overflow detected");

        ret = device_enable_fifo();
        if (ret != ESP_OK) return ret;

        ESP_LOGI("MPU6050", "Overflow reset complete");
        }

        // need to add a check to this function to make sure FIFO reset completes fully before further reads can take place - TO DO
        // else FIFO may be left in a non-defined state when eg acquisition_task() calls it

        return ESP_OK;
    }


static esp_err_t device_interrupt_init(void) // configure GPIO interrupts, create the acquisition task and enable MPU6050 interrupts.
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

static esp_err_t device_enable_interrupt(void) // Here we configure the interrupts sent by MPU6050. NB MPU6050 supports several interrupt sources
    {
        esp_err_t ret = register_write(INT_PIN_CFG, 0x00);
        if (ret != ESP_OK) return ret;
        /*ie all INT_PIN_CFG register bits unset. hence we have:

        The logic level for the INT pin is active high ie MPU6050 will set in interrupt pin high to send an interrupt
        Push-pull output: The sensor actively drives the pin HIGH or LOW.
        Pulse mode: The interrupt signal is a short pulse rather than remaining HIGH.
        Clear on status-register read: Reading INT_STATUS clears the interrupt status
        Next 2 bits deal with the FSYNC pin, which we set as disabled
        (used to synchronise sensor measurements with an external signal.)
        Finally bit1 disables access auxillary bus (used for additional sensors)
        Bit0 is reserved so left at 0

        Following has been set:
        Active high: INT goes HIGH when triggered.
        Push-pull output: The sensor actively drives the pin HIGH or LOW.
        Pulse mode: The interrupt signal is a short pulse rather than remaining HIGH.
        Clear on status-register read: Reading INT_STATUS clears the interrupt status.
        */

        ret = register_write(INT_ENABLE, 0x01); // data ready interrupt
        if (ret != ESP_OK) return ret;

        //Verify that interrupt is enabled
        uint8_t int_enable;

        ret = register_read(INT_ENABLE , &int_enable, 1);
        if (ret != ESP_OK) return ret;

        if ((int_enable & 0x01) == 0) {
        return ESP_FAIL;
        }

        return ESP_OK;

    }

static void IRAM_ATTR mpu6050_isr(void *arg) // Interrupt Service Routine (ISR)
    {
        if (acquisition_task_handle == NULL) return; // prevents an unexpected early GPIO interrupt from notifying a null task handle.

        BaseType_t higher_priority_woken = pdFALSE;

        vTaskNotifyGiveFromISR(
        acquisition_task_handle,
        &higher_priority_woken
        );

        portYIELD_FROM_ISR(higher_priority_woken);
    }

static esp_err_t configure_interrupt_gpio(void) // Configure esp32 pin GPIO27 to detect the MPU6050's interrupt signal
    {
        if (interrupt_gpio_configured) {
        return ESP_ERR_INVALID_STATE;
        }

        gpio_config_t config = {
        .pin_bit_mask = (1ULL << MPU_INT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE
        };

        esp_err_t ret = gpio_config(&config); //Configure GPIO27
        if (ret != ESP_OK) return ret;

        ret = gpio_install_isr_service(0); // Install GPIO interrupt service
        if (ret != ESP_OK) return ret;

        ret = gpio_isr_handler_add(MPU_INT_GPIO, mpu6050_isr, NULL);  //Register the ISR which esp32 will run each time interrupt is registered
        if (ret != ESP_OK) return ret;

        interrupt_gpio_configured = true;

        return ESP_OK;
    }



esp_err_t device_read_g_acc_3_axis(g_acc_3_axis_sample *sample, unsigned sensitivity)
{

    if (sample == NULL || sensitivity == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data[MPU6050_BYTES_PER_SAMPLE];

    esp_err_t ret = access_register_read(ACCEL_XOUT_H, data, sizeof(data));
    if (ret != ESP_OK)
        return ret;

    for (int i = 0; i < 3; i++)
    {

        // Combine two bytes into a signed 16-bit integer
        int16_t raw_reading = (int16_t)((data[2 * i] << 8) | data[2 * i + 1]);

        // Convert raw reading into g
        sample->axis_reading[i] = (float)raw_reading / sensitivity; // g = raw reading / sensitivity
    }

    return ESP_OK;
}

esp_err_t mpu6050_read_sample(accel_3_axis_sample *sample, uint32_t timeout_ms)
{
    if (sample == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (sample_queue_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (xQueueReceive(sample_queue_handle,
                      sample,
                      pdMS_TO_TICKS(timeout_ms)) != pdPASS) {
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}

uint32_t mpu6050_get_fifo_overflow_count(void)  // public getter for fifo overflow event counter
{
    return atomic_load_explicit(&fifo_overflow_count,
                                memory_order_relaxed);
}


// Wrappers to provide test functionality

#if CONFIG_MPU6050_RUN_TESTS

esp_err_t mpu6050_test_enable_fifo(void)
{
    return device_enable_fifo();
}

esp_err_t mpu6050_test_disable_fifo(void)
{
    return device_disable_fifo();
}

esp_err_t mpu6050_test_count_fifo_bytes(
    uint16_t *byte_count)
{
    return device_count_fifo_bytes(byte_count);
}

esp_err_t mpu6050_test_check_and_reset_fifo_overflow(
    bool *overflow_detected)
{
    return check_and_reset_FIFO_overflow(
        overflow_detected);
}

#endif
