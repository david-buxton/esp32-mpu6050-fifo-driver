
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

/*

device_configure_bandwidth_and_fifo_rate provides a higher-level API for the user rather than directly configuring the MPU6050 registers.

CONFIG register via DLPF_CFG bits sets and configures the bandwidth of the digital low pass filter DLPF
For example, the DLPF bandwidth:
DLPF_CFG = 0x02: 94 Hz bandwidth
0x03 = 44 Hz
0x04 = 21 Hz
0x06 = 5 Hz

SMPLRT_DIV register together with DLPF_CFG bits sets the sampling frequency

Even for accelerometer-only acquisition, you must also include the gyroscope output rate Fg when calculating the MPU6050 sampling frequency Fs:
For clarity, in this library Fg is referred to as internal frequency Fi
Fi = 8 kHz with DLPF_CFG = 0 and Fi = 1 kHz with DLPF_CFG = 1–6 for gyroscope only
Fi = 1 kHz regardless of DLPF_CFG for accelerometer only
So Fi is either 1 kHz or 8 kHz, in this function we are calculating the FIFO sampling frequency, not the accelerometer's internal output frequency
Fs = Fi/(1+SMPLRT_DIV)
If Fs exceeds 1 kHz, accelerometer samples may be repeated

Note that bandwidth should be < fs/2 to reduce aliasing ie the highest frequency you can sample should not be aliased

*/

esp_err_t device_configure_bandwidth_and_fifo_rate(unsigned *fifo_rate_hz, device_bandwidth bandwidth);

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
