
//acc_driver.h

#ifndef ACC_DRIVER
#define ACC_DRIVER

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"
#include "MPU6050_registers.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/*

FIFO is read in batches of 32no 6 byte samples = 192 bytes

device_read_multiple_fifo_samples() allocates 192 bytes
drain_fifo () allocates 192 bytes
And they are called together so
Combined stack usage for these buffers = 384 bytes, approx 10% of stack allocated to acquisition_task().

Reasonable initial value balancing the need to drain FIFO quickly (transaction duration) with the risk of running out of stack

*/
#define MPU6050_MAX_BATCH_SAMPLES 32U
#define MPU6050_BYTES_PER_SAMPLE  6U // one complete mpu6050 3 - axis read

typedef struct {
  int16_t axis_reading[3];
} accel_3_axis_sample;

typedef struct {
  float axis_reading[3];
} g_acc_3_axis_sample;

typedef enum {  // ±2g, ±4g, ±8g, ±16g
    PLUS_MINUS_2G,
    PLUS_MINUS_4G,
    PLUS_MINUS_8G,
    PLUS_MINUS_16G,
} device_range;

typedef enum {  //260,184,94,44,21,10,5
    BANDWIDTH_5_HZ,
    BANDWIDTH_10_HZ,
    BANDWIDTH_21_HZ,
    BANDWIDTH_44_HZ,
    BANDWIDTH_94_HZ,
    BANDWIDTH_184_HZ,
    BANDWIDTH_260_HZ,
} device_bandwidth;












/*

Process:

1. Write the user selected bandwidth
2. This bandwidth directly corresponds to a DLPF_CFG value
3. Now choose Gyroscope internal rate Fi:

Fi = 1kHz when DLPF_CFG = 1 to 6 (DLPF enabled)
Fi = 8kHz when DLPF_CFG = 0 (DPLF disabled)
NB DLPF_CFG = 7 is reserved

4. Allow user to select FIFO sample rate Fs up to accelerometer sample rate Facc (which is fixed at 1kHz)
5. Now can calculate and write the corresponding SMPLRT_DIV via:

SMPLRT_DIV = (Fi/Fs) - 1

NB. Some combinations of Bandwith, Fi and Fs will lead to either the actual sampling rate
being truncated or an illegal value being written to SMPLRT_DIV

Hence only certain values of Fs are permitted, each of these leads to the
exact value of Fs being used ie no trunctation due to divison and also that
0<=SMPLRT_DIV<=1

*/

typedef enum {
    MPU6050_RATE_50HZ   = 50,
    MPU6050_RATE_100HZ  = 100,
    MPU6050_RATE_125HZ  = 125,
    MPU6050_RATE_200HZ  = 200,
    MPU6050_RATE_250HZ  = 250,
    MPU6050_RATE_500HZ  = 500,
    MPU6050_RATE_1000HZ = 1000
} mpu6050_sample_rate_t;











/* I2C and device configuration */

esp_err_t bus_init(void);

esp_err_t device_init(void);

esp_err_t device_read_id(void);

esp_err_t device_wake(void);  //chip needs to be awake to read sensors

/**
 * @brief Set the device range which sets the device sensitivity which is the parameter used to produced the scaled output
 *
 * @param range Requested full-scale measurement range.
 * @return ESP_OK on success, otherwise an error code.
 */
esp_err_t device_set_range(device_range range);

esp_err_t device_read_sensitivity_and_range(unsigned *range, unsigned *sensitivity);

//esp_err_t device_configure_bandwidth_and_fifo_rate(unsigned *fifo_rate_hz, device_bandwidth bandwidth);
esp_err_t device_configure_bandwidth_and_fifo_rate(mpu6050_sample_rate_t fifo_rate_hz, device_bandwidth bandwidth);

esp_err_t access_register_read(  //public helper for testing
    uint8_t register_address,
    uint8_t *buffer,
    size_t length);

/* FIFO buffer configuration */

esp_err_t device_disable_fifo(void);

esp_err_t device_enable_fifo(void);

esp_err_t device_count_fifo_bytes(uint16_t *byte_count);

esp_err_t device_read_multiple_fifo_samples(size_t count, accel_3_axis_sample *sample);

esp_err_t check_and_reset_FIFO_overflow(bool *overflow_detected);

/* Interrupt configuration */

esp_err_t configure_interrupt_gpio(void);

esp_err_t device_start_acquisition_task(void);

esp_err_t device_interrupt_init(void);

esp_err_t device_enable_interrupt(void);

/* Public helpers for testing access */

esp_err_t device_suspend_acquisition(void);

esp_err_t device_resume_acquisition(void);

/* Reading sensor data */

esp_err_t device_read_g_acc_3_axis(g_acc_3_axis_sample *sample, unsigned sensitivity);

#ifdef __cplusplus
}
#endif

#endif
