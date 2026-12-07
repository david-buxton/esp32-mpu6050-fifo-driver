
//acc_driver.h



/*

Sequence to use application:
1. mpu6050_init() — initialise hardware.
2. Configure the desired range, bandwidth and sample rate.
3. mpu6050_start_acquisition() — begin acquiring samples.



*/

#ifndef ACC_DRIVER
#define ACC_DRIVER

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_err.h"
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>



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

typedef enum {
    BANDWIDTH_5_HZ,
    BANDWIDTH_10_HZ,
    BANDWIDTH_21_HZ,
    BANDWIDTH_44_HZ,
    BANDWIDTH_94_HZ,
    BANDWIDTH_184_HZ,
    BANDWIDTH_260_HZ,
} device_bandwidth_hz;

typedef enum {
    MPU6050_RATE_50HZ   = 50,
    MPU6050_RATE_100HZ  = 100,
    MPU6050_RATE_125HZ  = 125,
    MPU6050_RATE_200HZ  = 200,
    MPU6050_RATE_250HZ  = 250,
    MPU6050_RATE_500HZ  = 500,
    MPU6050_RATE_1000HZ = 1000
} mpu6050_sample_rate_t;

uint32_t mpu6050_get_dropped_sample_count(void);

uint32_t mpu6050_get_fifo_overflow_count(void);

esp_err_t mpu6050_read_sample(accel_3_axis_sample *sample, uint32_t timeout_ms);  // grabs samples from the queue

esp_err_t mpu6050_convert_sample_to_g(const accel_3_axis_sample *raw_sample, g_acc_3_axis_sample *g_sample);

/*

Process for using device_configure_bandwidth_and_sample_rate:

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
0 <= SMPLRT_DIV <= 255

*/

esp_err_t mpu6050_init(void);

/**
 * @brief Set the device range which also sets the device sensitivity which is the parameter used to produced the scaled output
 *
 * @param range Requested full-scale measurement range.
 * @return ESP_OK on success, otherwise an error code.
 */
esp_err_t device_set_range(device_range range);

esp_err_t device_read_sensitivity_and_range(unsigned *range, unsigned *sensitivity);

esp_err_t device_configure_bandwidth_and_sample_rate(mpu6050_sample_rate_t fifo_rate_hz, device_bandwidth_hz bandwidth);

/* handle FIFO activation and interrupt initialisation. */

esp_err_t mpu6050_start_acquisition(void);

// to do

//esp_err_t mpu6050_deinit()	//Release hardware and software resources
//esp_err_t mpu6050_stop_acquisition()	//Safely stop acquisition
//esp_err_t mpu6050_get_status()	//Report current driver state
//esp_err_t mpu6050_get_diagnostics()	//Retrieve error and recovery counters
//esp_err_t mpu6050_get_config()	//Retrieve current configuration
//esp_err_t mpu6050_reset_diagnostics()	//Clear diagnostic counters
//esp_err_t mpu6050_self_test()	//Perform sensor hardware self-test
//esp_err_t mpu6050_set_calibration()	//Apply accelerometer calibration offsets

/* Public helpers for testing access - These are to be moved/removed */

//esp_err_t access_register_read(   // move
    //uint8_t register_address,
  //  uint8_t *buffer,
    //size_t length);

esp_err_t device_suspend_acquisition(void); // move

esp_err_t device_resume_acquisition(void);  // move

esp_err_t device_read_g_acc_3_axis(g_acc_3_axis_sample *sample, unsigned sensitivity);  // move

#ifdef __cplusplus
}
#endif

#endif
