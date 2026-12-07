
// MPU6050_registers.h

#ifndef MPU6050_REGISTERS
#define MPU6050_REGISTERS

#ifdef __cplusplus
extern "C"
{
#endif

// Register addresses

#define WHO_AM_I 0x75
#define MPU6050_ID 0x68 // expected contents given an official chip
#define PWR_MGMT_1 0x6B
#define ACCEL_XOUT_H 0x3B
#define CONFIG 0x1A     // for accelerometer sampling rate
#define SMPLRT_DIV 0x19 // for accelerometer sampling rate
#define ACCEL_CONFIG 0x1C

/* Register addresses for FIFO buffer */

#define USER_CTRL 0x6A
#define FIFO_EN 0x23
#define FIFO_COUNTH 0x72  // needs to be renamed FIFO_COUNT_H
#define FIFO_R_W 0x74
#define INT_STATUS 0x3A     // cleared by reading

#define MPU6050_FIFO_OVERFLOW_BIT (1U << 4)

/* For the interrupt */

#define INT_PIN_CFG 0x37
#define INT_ENABLE 0x38

// Bit masks

#define MPU6050_SLEEP_BIT (1U << 6)

// Bit masks and register for enabling FIFO

#define MPU6050_FIFO_DISABLE 0x00
#define MPU6050_FIFO_RESET (1U << 2)
#define MPU6050_FIFO_ENABLE (1U << 6)       // Enable FIFO hardware
#define MPU6050_ACCEL_FIFO_ENABLE (1U << 3) // Enable accelerometer FIFO writes

// Bit mask for acceleometer range
#define AFS_SEL_MASK (3U << 3)

// Bit values for accelerometer range
#define AFS_SEL_2G   (0U << 3)
#define AFS_SEL_4G   (1U << 3)
#define AFS_SEL_8G   (2U << 3)
#define AFS_SEL_16G  (3U << 3)

// Bit mask for DLPF bandwidth configuration
#define DLPF_CFG_MASK (0x07U) // ie 000111

// DPLF bandwidth values

#define DLPF_BW_260_HZ  (0x00)
#define DLPF_BW_184_HZ  (0x01)
#define DLPF_BW_94_HZ   (0x02)
#define DLPF_BW_44_HZ   (0x03)
#define DLPF_BW_21_HZ   (0x04)
#define DLPF_BW_10_HZ   (0x05)
#define DLPF_BW_5_HZ    (0x06)

// parameters used for working with FIFO

#define MPU6050_FIFO_RESET_DELAY_MS 20U // May need to be refined during hardware testing

#ifdef __cplusplus
}
#endif

#endif
