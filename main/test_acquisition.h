
// test_acquisition.h

#ifndef TEST_ACQUISITION
#define TEST_ACQUISITION

#ifdef __cplusplus
extern "C"
{
#endif

#include "acc_driver.h"
#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>


// test runner

typedef struct
{
    const char *name;
    esp_err_t (*test_function)(void);
} test_case_t;


#define CONFIG_MPU6050_RUN_TESTS 0 // activate for tests

/*
#define TEST_NONE 0
#define TEST_ACCEL_READING 1
#define TEST_FIFO_ACCUMULATION 2
#define TEST_FIFO_DRAIN 3
#define TEST_FIFO_OVERFLOW 4

#define ACTIVE_TEST TEST_ACCEL_READING // ok
#define ACTIVE_TEST TEST_FIFO_ACCUMULATION // not tested
#define ACTIVE_TEST TEST_FIFO_DRAIN  // TODO: Investigate intermittent I2C NACK and software timeout errors
#define ACTIVE_TEST TEST_FIFO_OVERFLOW  // not tested
#define ACTIVE_TEST TEST_NONE   // not tested
*/


/* Test functions */

/*
accel_reading_test checks the reading returns reasonable values with the sensor lying flat. eg:
X=0.022 g Y=0.003 g Z=0.977 g
ie Z is approximately 1g, consistent with the sensor lying flat.
Check X and Y show small variations, as expected from sensor noise.
Check when board is turned upside down, Z = approx -1g, X and Y similar to before

Cycle through all four accelerometer ranges and verify that the correct range and sensitivity are returned.

ie

±2g = 16,384 LSB/g
±4g = 8,192 LSB/g
±8g = 4,096 LSB/g
±16g = 2,048 LSB/g

Verify that the measured acceleration in g remains approximately the same regardless of the selected range.

*/
esp_err_t accel_reading_test(void);





/*
For fifo_accumulation_count_test test, in contrast to the test below,
I will read FIFO_COUNT rather than the actual data as this approach
isolates the FIFO functionality itself from reading it

Delay reading for 500 ms. At 100 Hz check FIFO filled with approximately 300 bytes
ie 100 Hz × 0.5 seconds × 6 bytes = 300 bytes

Or at 500Hz fifo sample rate we get 300 bytes at 100ms
etc
etc
etc

*/
//esp_err_t fifo_accumulation_count_test(void);







/*
The purpose of fifo_drain_test is to read a number of complete samples from FIFO

At the maximum FIFO sample rate of 1 kHz:
Time to fill FIFO = 1,024 / 6,000 = 170.7 ms.
Hence delay is chosen not to overflow FIFO
At 1 kHz, approximately 600 bytes will accumulate

Interrupts are disabled here else acquisition task will compete with fifo drain test

If this function is used outside a isolated test,
reset FIFO afterwards to ensure that normal acquisition starts with correctly aligned samples.

A further read of FIFO could be performed to check the subsequent bytes accumulated during the
drain test are consistent with the drain test sampling frequency and time

TODO: Investigate intermittent I2C NACK and software timeout errors
observed during FIFO drain testing and subsequent FIFO count reads.
Completed 100 consecutive software reboot tests at 1 kHz with
zero failures. Issue currently not reproducible; root cause unknown.
Revisit during I2C fault recovery and stress testing.

*/
esp_err_t fifo_drain_test(void);


/*
fifo_overflow_test: samples generated >1024 bytes (~1.7 seconds at 100 Hz).
Confirm overflow detection and recovery.
*/
esp_err_t fifo_overflow_test(void);








/*

The invalid argument test deliberately pass invalid arguments into public driver functions.

Examples include:
- A NULL pointer.
- An invalid accelerometer range.
- An invalid bandwidth setting.
- A requested sample rate of 0 Hz.
- A requested sample rate above your driver's 1,000 Hz limit.

*/



/*

The Bandwidth configuration test Cycle through all seven DLPF bandwidth settings and
veryify register configuration:

or each setting:
- Configure the bandwidth.
- Read back the CONFIG register.
- Verify that the DLPF_CFG bits match the requested setting.

*/










#ifdef __cplusplus
}
#endif

#endif
