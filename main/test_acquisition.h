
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




esp_err_t accel_reading_test(void);





/*
For fifo_accumulation_count_test test, in contrast to the test below,
I will read FIFO_COUNT rather than the actual data as this approach
isolates the FIFO functionality itself from reading it

Delay reading for 500 ms. At 100 Hz check FIFO filled with approximately 300 bytes
ie 100 Hz × 0.5 seconds × 6 bytes = 300 bytes

Or at 500Hz fifo sample rate we get 1500 bytes

*/
//esp_err_t fifo_accumulation_count_test(void);   // This test not used at present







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





esp_err_t fifo_overflow_test(void);
/*
fifo_overflow_test: samples generated >1024 bytes (~1.7 seconds at 100 Hz).
Confirm overflow detection and recovery.
*/

#ifdef __cplusplus
}
#endif

#endif
