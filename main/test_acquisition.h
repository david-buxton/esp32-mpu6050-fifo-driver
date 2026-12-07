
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



# define FIFO_OVERFLOW_BYTE_TOLERANCE 60 // Allow for the few bytes that will have flowed into fifo post-reset

// test runner

typedef struct
{
    const char *name;
    esp_err_t (*test_function)(void);
} test_case_t;


/* Test functions */



/*
At 50 Hz, expect approximately 122 dropped samples followed by successful retrieval of 150 samples and the PASSED message.



*/








esp_err_t sample_queue_overflow_test(void);

void run_all_tests(void);

/*
accel_reading_test checks the reading returns reasonable values with the sensor lying flat. eg:
X=0.022 g Y=0.003 g Z=0.977 g
ie Z is approximately 1g, consistent with the sensor lying flat.
Check X and Y show small variations, as expected from sensor noise.
Check when board is turned upside down, Z = approx -1g, X and Y similar to before

Cycle through various accelerometer ranges and verify that the correct range and sensitivity are returned.

ALso verify that the measured acceleration in g remains approximately the same regardless of the selected range.

*/
esp_err_t accel_reading_test(void);

/*
For fifo_accumulation__test:

For each iteration:
1. Configure the sample rate.
2. Reset and enable the FIFO.
3. Wait a delay.
4. Read FIFO_COUNT.
5. Verify the byte count against the expected value.
6. Disable the FIFO.

*/
esp_err_t fifo_accumulation_test(void);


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
//esp_err_t invalid_argument_test(void);  // To do

/*

The Bandwidth configuration test Cycle through all seven DLPF bandwidth settings and
veryify register configuration:

or each setting:
- Configure the bandwidth.
- Read back the CONFIG register.
- Verify that the DLPF_CFG bits match the requested setting.

*/
//esp_err_t bandwidth_configuration_test(void);  // To do



/*
Create a bandwidth_configuration_test() to verify different bandwidth
and sample rate combinations, including rejection of invalid combinations.



*/





#ifdef __cplusplus
}
#endif

#endif
