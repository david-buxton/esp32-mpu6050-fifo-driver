
// mpu6050_config.h

#ifndef MPU6050_CONFIG_H
#define MPU6050_CONFIG_H

// these flags could be integrated into Kconfig

#define CONFIG_MPU6050_RUN_TESTS 0

#define CONFIG_MPU6050_QUEUE_TEST   0

#define CONFIG_MPU6050_STRESS_TEST  0

#if CONFIG_MPU6050_RUN_TESTS && CONFIG_MPU6050_QUEUE_TEST && CONFIG_MPU6050_STRESS_TEST
#error "Select only one MPU6050 test mode"
#endif


#endif
