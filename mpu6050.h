#ifndef MPU6050_H
#define MPU6050_H
/*
 * File: mpu6050.h
 *
 * Description: header file for the driver for MPU6050 sensor
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */

#include "uart.h"
#include "assert.h"
#include "gpio.h"
#include "i2c.h"
#include <stdint.h>

typedef struct mpu6050_instance mpu6050_instance_t; 
typedef struct mpu6050_3d_vector mpu6050_3d_vector_t; 

typedef enum internal_register_address internal_register_address_t;

typedef enum mpu6050_user_ctrl mpu6050_user_ctrl_t;
typedef enum mpu6050_dev_addr mpu6050_dev_addr_t;
typedef enum mpu6050_gyro_fs_sel mpu6050_gyro_fs_sel_t;
typedef enum mpu6050_accel_fs_sel mpu6050_accel_fs_sel_t;
typedef enum mpu6050_dlpf_cfg mpu6050_dlpf_cfg_t;
typedef enum mpu6050_clock_sel mpu6050_clock_sel_t;
typedef enum mpu6050_int_enable mpu6050_int_enable_t;
typedef enum mpu6050_int_pin_cfg mpu6050_int_pin_cfg_t;
typedef enum mpu6050_pwr_mgmt_1 mpu6050_pwr_mgmt_1_t;
typedef enum mpu6050_pwr_mgmt_2 mpu6050_pwr_mgmt_2_t;
typedef enum mpu6050_int_status mpu6050_int_status_t;
typedef enum mpu6050_signal_path_reset mpu6050_signal_path_reset_t;

struct mpu6050_3d_vector{
    double x;
    double y;
    double z;
};

//Purpose: Create and initialize a new MPU6050 sensor instance. This function configures the GPIO pins, initializes the I2C device, resets and configures the sensor’s internal registers, and registers an interrupt handler that updates orientation, velocity, and position whenever new sensor data is available.
//Arguments:
//  ad0: GPIO pin connected to the MPU6050 AD0 address select pin. This pin is driven as a digital output to select the device I2C address. Logic low selects address 0x68 (MPU6050_DEV_ADDR_DEFAULT) and logic high selects address 0x69 (MPU6050_DEV_ADDR_ALTERNATE).
//  interrupt: GPIO pin connected to the MPU6050 INT output pin. This pin is configured as a GPIO interrupt input and triggers the interrupt handler when new data is ready. 
//  device_address: mpu6050_dev_addr_t I2C device address of the sensor. Valid options are MPU6050_DEV_ADDR_DEFAULT (0x68) or MPU6050_DEV_ADDR_ALTERNATE (0x69).
//  clk_freq: I2C bus clock frequency used for communication with the sensor. Valid options are I2C_20KHZ, I2C_100KHZ, or I2C_400KHZ. Units: Hz. Note that the I2C clock frequency can only be initialized once, subsequent calls reusing the previously configured frequency.
//  sample_rate_div: Value written to the SMPLRT_DIV register that determines the sensor output sample rate according to sample_rate = gyro_output_rate / (1 + sample_rate_div). 
//  dlpf: Digital low-pass filter configuration written to the CONFIG register. Valid options correspond to the MPU6050 DLPF configuration modes (typically values 0–6). 
//  gyro_sensitivity: Gyroscope full-scale range configuration written to the GYRO_CONFIG register. Valid options are MPU6050_GYRO_FS_SEL_250, MPU6050_GYRO_FS_SEL_500, MPU6050_GYRO_FS_SEL_1000, or MPU6050_GYRO_FS_SEL_2000, corresponding to ±250, ±500, ±1000, or ±2000 degrees per second. Units: degrees/second.
//  accel_sensitivity: Accelerometer full-scale range configuration written to the ACCEL_CONFIG register. Valid options are MPU6050_ACCEL_FS_SEL_2G, MPU6050_ACCEL_FS_SEL_4G, MPU6050_ACCEL_FS_SEL_8G, or MPU6050_ACCEL_FS_SEL_16G, corresponding to ±2g, ±4g, ±8g, or ±16g. Units: g (gravitational acceleration).
//Returns: pointer to the initialized sensor instance that stores device configuration and current state. Returns NULL if initialization fails. 
mpu6050_instance_t* mpu6050New(gpio_id_t ad0, mpu6050_dev_addr_t device_address, i2c_clk_freq_t clk_freq, uint8_t sample_rate_div, mpu6050_dlpf_cfg_t dlpf, mpu6050_gyro_fs_sel_t gyro_sensitivity, mpu6050_accel_fs_sel_t accel_sensitivity);

//Purpose: Read the latest sensor measurements from the MPU6050, update the internal state (orientation, velocity, and position) using the new data, and store the results in the sensor instance.
//Arguments:
// sensor: pointer to a previously initialized MPU6050 instance returned by mpu6050New. 
//Returns: indicator of whether the poll and update were successful. 1 = success (new data read and state updated), 0 = failure (I2C read failed or sensor not updated).
int mpu6050Poll(mpu6050_instance_t* sensor);

//Purpose: Return current angular velocity of the sensor
//Arguments: 
//  sensor: pointer to a previously initialized MPU6050 instance returned by mpu6050New.
//Returns: 3D vector representing the sensor angular velocity. The fields correspond to rotational velocity about the sensor axes. Units: meters/second
mpu6050_3d_vector_t mpu6050GetAngularVelocity(mpu6050_instance_t* sensor);

//Purpose: Return current acceleration.
//Arguments: 
//  sensor: pointer to a previously initialized MPU6050 instance returned by mpu6050New.
//Returns: 3D vector representing the sensor linear acceleration along the sensor axes. The fields correspond to acceleration along the x, y, and z axes. Units: meters/second^2
mpu6050_3d_vector_t mpu6050GetAcceleration(mpu6050_instance_t* sensor);



//enum for remembering device addresses

enum mpu6050_dev_addr{
    MPU6050_DEV_ADDR_DEFAULT = 0x68,
    MPU6050_DEV_ADDR_ALTERNATE = 0x69,
};

//register input types

enum mpu6050_user_ctrl{
    MPU6050_USER_CTRL_DEFAULT = 0,
    MPU6050_FIFO_EN        = 1<<6,
    MPU6050_I2C_MST_EN     = 1<<5,
    MPU6050_I2C_IF_DIS     = 1<<4,
    MPU6050_FIFO_RESET     = 1<<2,
    MPU6050_I2C_MST_RESET  = 1<<1,
    MPU6050_SIG_COND_RESET = 1<<0
};

enum mpu6050_int_enable{
    MPU6050_INT_ENABLE_DEFAULT = 0,
    MPU6050_FIFO_OFLOW_EN = 1<<4,
    MPU6050_I2C_MST_INT_EN = 1<<3,
    MPU6050_DATA_RDY_EN = 1<<0
};

enum mpu6050_int_pin_cfg{
    MPU6050_INT_PIN_CFG_DEFAULT = 0,
    MPU6050_INT_LEVEL = 1<<7,
    MPU6050_INT_OPEN = 1<<6,
    MPU6050_LATCH_INT_EN = 1<<5,
    MPU6050_INT_RD_CLEAR = 1<<4,
    MPU6050_FSYNC_INT_LEVEL = 1<<3,
    MPU6050_FSYNC_INT_EN = 1<<2,
    MPU6050_I2C_BYPASS_EN = 1<<1
};

enum mpu6050_pwr_mgmt_1{
    MPU6050_PWR_MGMT_1_DEFAULT = 0,
    MPU6050_DEVICE_RESET = 1<<7,
    MPU6050_SLEEP = 1<<6,
    MPU6050_CYCLE = 1<<5,
    MPU6050_TEMP_DIS = 1<<3
};

enum mpu6050_pwr_mgmt_2{
    MPU6050_PWR_MGMT_2_DEFAULT = 0,
    MPU6050_LP_WAKE_CTRL_1 = 1<<7,
    MPU6050_LP_WAKE_CTRL_0 = 1<<6,
    MPU6050_STBY_XA = 1<<5,
    MPU6050_STBY_YA = 1<<4,
    MPU6050_STBY_ZA = 1<<3,
    MPU6050_STBY_XG = 1<<2,
    MPU6050_STBY_YG = 1<<1,
    MPU6050_STBY_ZG = 1<<0
};

enum mpu6050_int_status{
    MPU6050_INT_STATUS_DEFAULT = 0,
    MPU6050_FIFO_OFLOW_INT = 1<<4,
    MPU6050_I2C_MST_INT = 1<<3,
    MPU6050_DATA_RDY_INT = 1<<0
};

//input types for sub-fields of registers

enum mpu6050_gyro_fs_sel{
    MPU6050_GYRO_FS_SEL_250 = 0<<3,
    MPU6050_GYRO_FS_SEL_500 = 1<<3,
    MPU6050_GYRO_FS_SEL_1000 = 2<<3,
    MPU6050_GYRO_FS_SEL_2000 = 3<<3
};

enum mpu6050_accel_fs_sel{
    MPU6050_ACCEL_FS_SEL_2G = 0<<3,
    MPU6050_ACCEL_FS_SEL_4G = 1<<3,
    MPU6050_ACCEL_FS_SEL_8G = 2<<3,
    MPU6050_ACCEL_FS_SEL_16G = 3<<3
};

enum mpu6050_dlpf_cfg{
    MPU6050_DLPF_CFG_260HZ = 0,
    MPU6050_DLPF_CFG_184HZ = 1,
    MPU6050_DLPF_CFG_94HZ = 2,
    MPU6050_DLPF_CFG_44HZ = 3,
    MPU6050_DLPF_CFG_21HZ = 4,
    MPU6050_DLPF_CFG_10HZ = 5,
    MPU6050_DLPF_CFG_5HZ = 6
};

enum mpu6050_clock_sel{
    MPU6050_INTERNAL_8MHZ = 0,
    MPU6050_PLL_XGYRO = 1,
    MPU6050_PLL_YGYRO = 2,
    MPU6050_PLL_ZGYRO = 3,
    MPU6050_PLL_EXT_32K = 4,
    MPU6050_PLL_EXT_19M = 5,
    MPU6050_STOP_CLOCK = 7
};

enum mpu6050_signal_path_reset{
    MPU6050_SIGNAL_PATH_RESET_DEFAULT = 0,
    MPU6050_GYRO_RESET = 1<<2,
    MPU6050_ACCEL_RESET = 1<<1,
    MPU6050_TEMP_RESET = 1<<0
};

//shift amounts for sub-fields of registers

enum{
    MPU6050_GYRO_FS_SEL_SHIFT_AMT  = 3,
    MPU6050_ACCEL_FS_SEL_SHIFT_AMT = 3,

    MPU6050_DLPF_CFG_SHIFT_AMT  = 0,
    MPU6050_CLOCK_SEL_SHIFT_AMT = 0
};

//internal register addresses

enum internal_register_address{
    SELF_TEST_X = 0x0D,
    SELF_TEST_Y,
    SELF_TEST_Z,
    SELF_TEST_A,

    SMPLRT_DIV = 0x19,
    CONFIG,
    GYRO_CONFIG,
    ACCEL_CONFIG,

    FIFO_EN = 0x23,
    I2C_MST_CTRL,
    I2C_SLV0_ADDR,
    I2C_SLV0_REG,
    I2C_SLV0_CTRL,
    I2C_SLV1_ADDR,
    I2C_SLV1_REG,
    I2C_SLV1_CTRL,
    I2C_SLV2_ADDR,
    I2C_SLV2_REG,
    I2C_SLV2_CTRL,
    I2C_SLV3_ADDR,
    I2C_SLV3_REG,
    I2C_SLV3_CTRL,
    I2C_SLV4_ADDR,
    I2C_SLV4_REG,
    I2C_SLV4_DO,
    I2C_SLV4_CTRL,
    I2C_SLV4_DI,
    I2C_MST_STATUS,
    INT_PIN_CFG,
    INT_ENABLE,

    INT_STATUS = 0x3A,
    ACCEL_XOUT_H,
    ACCEL_XOUT_L,
    ACCEL_YOUT_H,
    ACCEL_YOUT_L,
    ACCEL_ZOUT_H,
    ACCEL_ZOUT_L,
    TEMP_OUT_H,
    TEMP_OUT_L,
    GYRO_XOUT_H,
    GYRO_XOUT_L,
    GYRO_YOUT_H,
    GYRO_YOUT_L,
    GYRO_ZOUT_H,
    GYRO_ZOUT_L,
    EXT_SENS_DATA_00,
    EXT_SENS_DATA_01,
    EXT_SENS_DATA_02,
    EXT_SENS_DATA_03,
    EXT_SENS_DATA_04,
    EXT_SENS_DATA_05,
    EXT_SENS_DATA_06,
    EXT_SENS_DATA_07,
    EXT_SENS_DATA_08,
    EXT_SENS_DATA_09,
    EXT_SENS_DATA_10,
    EXT_SENS_DATA_11,
    EXT_SENS_DATA_12,
    EXT_SENS_DATA_13,
    EXT_SENS_DATA_14,
    EXT_SENS_DATA_15,
    EXT_SENS_DATA_16,
    EXT_SENS_DATA_17,
    EXT_SENS_DATA_18,
    EXT_SENS_DATA_19,
    EXT_SENS_DATA_20,
    EXT_SENS_DATA_21,
    EXT_SENS_DATA_22,
    EXT_SENS_DATA_23,

    I2C_SLV0_DO = 0x63,
    I2C_SLV1_DO,
    I2C_SLV2_DO,
    I2C_SLV3_DO,
    I2C_MST_DELAY_CTRL,
    SIGNAL_PATH_RESET,

    USER_CTRL = 0x6A,
    PWR_MGMT_1,
    PWR_MGMT_2,

    FIFO_COUNTH = 0x72,
    FIFO_COUNTL,
    FIFO_R_W,
    WHO_AM_I
};

#endif