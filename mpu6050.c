/*
 * File: mpu6050.c
 *
 * Description: driver for MPU6050 sensor
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */

#include "mpu6050.h"
#include "timer.h"
#include "malloc.h"
#include "printf.h" //delete later. this is just for debug

/**********************************************************************
 *                        FILE-LEVEL GLOBALS                          *
 **********************************************************************/

typedef struct __attribute__((packed)) { //I’m using the compiler extension for packing the data end-to-end here so that I can load everything directly into the struct. The purpose of this struct is basically just to have a nice annotated way of accessing the readings
    uint8_t acceleration_x_h;
    uint8_t acceleration_x_l;
    uint8_t acceleration_y_h;
    uint8_t acceleration_y_l;
    uint8_t acceleration_z_h;
    uint8_t acceleration_z_l;
    uint8_t temperature_h;
    uint8_t temperature_l;
    uint8_t angular_velocity_x_h;
    uint8_t angular_velocity_x_l;
    uint8_t angular_velocity_y_h;
    uint8_t angular_velocity_y_l;
    uint8_t angular_velocity_z_h;
    uint8_t angular_velocity_z_l;
} mpu6050_raw_data_t;

struct mpu6050_instance {
    i2c_device_t* dev;

    gpio_id_t ad0;

    double gyroscope_lsb_sensitivity;
    double accelerometer_lsb_sensitivity;

    mpu6050_3d_vector_t gyro_bias;
    mpu6050_3d_vector_t accel_bias;

    mpu6050_raw_data_t current_readings;
    mpu6050_3d_vector_t current_acceleration;
    mpu6050_3d_vector_t current_angular_velocity;

    //These values I'm storing here in case we need to reinitialize
    mpu6050_dev_addr_t device_address;
    i2c_clk_freq_t clk_freq;
    uint8_t sample_rate_div;
    mpu6050_dlpf_cfg_t dlpf;
    mpu6050_gyro_fs_sel_t gyro_sensitivity;
    mpu6050_accel_fs_sel_t accel_sensitivity;
};

//Things that will not change sensor by sensor (at least for now)
static const int SENSOR_READING_SIZE_BYTES = 14;
static const int MAX_I2C_TRIES = 10; //This number is pretty arbitrary. It's just however many times you think it should try before reporting an error.
static const int NUM_CALIBRATION_SAMPLES = 1000;
static const double SENSOR_READING_THRESHOLD_GYRO = 2;
static const double SENSOR_READING_THRESHOLD_ACCEL = 2;
static const double MAX_GYRO_LSB_SENSITIVITY = 131;
static const double MAX_ACCELEROMETER_LSB_SENSITIVITY = 16384;
static const double G_TO_MPS2 = 9.80665;


/**********************************************************************
 *                        HELPER FUNCTIONS                            *
 **********************************************************************/

///=========== WRAPPERS FOR I2C THAT RETRY ON FAILURE ============///

static int i2c_write_reg_retry(i2c_device_t* dev, uint16_t reg, uint8_t value, const char* error_msg){
    for (int i = 0; i < MAX_I2C_TRIES; i++){
        if (i2c_write_reg(dev, reg, value)){
            return 1;
        }
    }
    uart_putstring(error_msg);
    uart_putstring("\n");
    return 0;
}

static int i2c_write_reg_n_retry(i2c_device_t* dev, uint16_t reg, const uint8_t* bytes, int n, const char* error_msg){
    for (int i = 0; i < MAX_I2C_TRIES; i++){
        if (i2c_write_reg_n(dev, reg, bytes, n)){
            return 1;
        }
    }
    uart_putstring(error_msg);
    uart_putstring("\n");
    return 0;
}

static int i2c_read_reg_n_retry(i2c_device_t* dev, uint16_t reg, uint8_t* bytes, int n, const char* error_msg){
    for (int i = 0; i < MAX_I2C_TRIES; i++){
        if (i2c_read_reg_n(dev, reg, bytes, n)){
            return 1;
        }
    }
    uart_putstring(error_msg);
    uart_putstring("\n");
    return 0;
}

static int i2c_read_reg_retry(i2c_device_t* dev, uint16_t reg, uint8_t* value, const char* error_msg){
    for (int i = 0; i < MAX_I2C_TRIES; i++){
        int result = i2c_read_reg(dev, reg);
        if (result != -1){
            *value = (uint8_t)result;
            return 1;
        }
    }
    uart_putstring(error_msg);
    uart_putstring("\n");
    return 0;
}

static int i2c_block_write_retry(i2c_device_t* dev, const uint8_t* bytes, int n, const char* error_msg){
    for (int i = 0; i < MAX_I2C_TRIES; i++){
        if (i2c_block_write(dev, bytes, n)){
            return 1;
        }
    }
    uart_putstring(error_msg);
    uart_putstring("\n");
    return 0;
}

static int i2c_block_read_retry(i2c_device_t* dev, uint8_t* bytes, int n, const char* error_msg){
    for (int i = 0; i < MAX_I2C_TRIES; i++){
        if (i2c_block_read(dev, bytes, n)){
            return 1;
        }
    }
    uart_putstring(error_msg);
    uart_putstring("\n");
    return 0;
}

///========================== CALIBRATION ===========================///

static double apply_lower_bound(double x, double threshold){
    if (x > -threshold && x < threshold){
        return 0.0;
    }
    return x;
}

static int mpu6050CalibrateBias(mpu6050_instance_t* sensor, int num_samples){
    if (!sensor){
        uart_putstring("error: failed to calibrate bias\n");
        return 0;
    }

    if (num_samples <= 0){
        uart_putstring("error: sample number for bias can't be negative!\n");
        return 0;
    }

    sensor->gyro_bias = (mpu6050_3d_vector_t){0};
    sensor->accel_bias = (mpu6050_3d_vector_t){0};

    for (int i = 0; i < num_samples; i++){
        if (!i2c_read_reg_n_retry(sensor->dev, (uint16_t)ACCEL_XOUT_H, (uint8_t*)&sensor->current_readings, SENSOR_READING_SIZE_BYTES, "error: failed to read sensor data block during bias calibration")){
            uart_putstring("error: failed to read sensor data while calibrating bias\n");
            return 0;
        }
        
        int16_t raw_ax = (int16_t)(((uint16_t)sensor->current_readings.acceleration_x_h << 8) | (uint16_t)sensor->current_readings.acceleration_x_l);
        int16_t raw_ay = (int16_t)(((uint16_t)sensor->current_readings.acceleration_y_h << 8) | (uint16_t)sensor->current_readings.acceleration_y_l);
        int16_t raw_az = (int16_t)(((uint16_t)sensor->current_readings.acceleration_z_h << 8) | (uint16_t)sensor->current_readings.acceleration_z_l);

        int16_t raw_gx = (int16_t)(((uint16_t)sensor->current_readings.angular_velocity_x_h << 8) | (uint16_t)sensor->current_readings.angular_velocity_x_l);
        int16_t raw_gy = (int16_t)(((uint16_t)sensor->current_readings.angular_velocity_y_h << 8) | (uint16_t)sensor->current_readings.angular_velocity_y_l);
        int16_t raw_gz = (int16_t)(((uint16_t)sensor->current_readings.angular_velocity_z_h << 8) | (uint16_t)sensor->current_readings.angular_velocity_z_l);

        double ax = (double)raw_ax / sensor->accelerometer_lsb_sensitivity;
        double ay = (double)raw_ay / sensor->accelerometer_lsb_sensitivity;
        double az = (double)raw_az / sensor->accelerometer_lsb_sensitivity;

        double gx = (double)raw_gx / sensor->gyroscope_lsb_sensitivity;
        double gy = (double)raw_gy / sensor->gyroscope_lsb_sensitivity;
        double gz = (double)raw_gz / sensor->gyroscope_lsb_sensitivity;

        sensor->gyro_bias.x += gx;
        sensor->gyro_bias.y += gy;
        sensor->gyro_bias.z += gz;
        sensor->accel_bias.x += ax;
        sensor->accel_bias.y += ay;
        sensor->accel_bias.z += az;

        timer_delay_ms(5);
    }

    sensor->gyro_bias.x /= num_samples;
    sensor->gyro_bias.y /= num_samples;
    sensor->gyro_bias.z /= num_samples;
    sensor->accel_bias.x /= num_samples;
    sensor->accel_bias.y /= num_samples;
    sensor->accel_bias.z /= num_samples;

    sensor->accel_bias.z -= 1.0; //this is so that we don't count the 1g of gravity as bias

    return 1;
}

///======================= REINITIALIZATION FUNCTIONS ======================///

static int mpu6050ConfigureDevice(mpu6050_instance_t* sensor){
    if (!sensor) return 0;

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)PWR_MGMT_1, (uint8_t)MPU6050_DEVICE_RESET, "error: failed to write PWR_MGMT_1 device reset during configure")){ //fully resets sensor and returns all registers to default
        return 0;
    }
    timer_delay_ms(100); // delay for full reset

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)USER_CTRL, (uint8_t)(MPU6050_FIFO_RESET | MPU6050_I2C_MST_RESET | MPU6050_SIG_COND_RESET), "error: failed to write USER_CTRL reset bits during configure")){ //clears FIFO buffer (not sure if this is necessary), resets internal i2c logic, and resets gyro, accel, and temperature signal paths
        return 0;
    }
    timer_delay_ms(100); // delay for user ctrl resetting bits

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)SIGNAL_PATH_RESET, (uint8_t)(MPU6050_GYRO_RESET | MPU6050_ACCEL_RESET | MPU6050_TEMP_RESET), "error: failed to write SIGNAL_PATH_RESET during configure")){ //Resets analog/digital signal paths for gyro, accelerometer, and temp
        return 0;
    }
    timer_delay_ms(100); // delay for resetting signal paths

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)PWR_MGMT_1, (uint8_t)(MPU6050_PLL_XGYRO << MPU6050_CLOCK_SEL_SHIFT_AMT), "error: failed to write PWR_MGMT_1 during configure")){ //selects clock
        return 0;
    }
    timer_delay_ms(100); //delay to let clock settle in? I've seen some ppl do this.

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)PWR_MGMT_2, (uint8_t)MPU6050_PWR_MGMT_2_DEFAULT, "error: failed to write PWR_MGMT_2 during configure")){ //enables gyro and accelerometer
        return 0;
    }

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)SMPLRT_DIV, (uint8_t)sensor->sample_rate_div, "error: failed to write SMPLRT_DIV during configure")){ //sets sample output rate
        return 0;
    }

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)CONFIG, (uint8_t)(sensor->dlpf << MPU6050_DLPF_CFG_SHIFT_AMT), "error: failed to write CONFIG during configure")){ //configures dlpf
        return 0;
    }

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)GYRO_CONFIG, (uint8_t)sensor->gyro_sensitivity, "error: failed to write GYRO_CONFIG during configure")){ // configures gyro sensitivity
        return 0;
    }

    if (!i2c_write_reg_retry(sensor->dev, (uint16_t)ACCEL_CONFIG, (uint8_t)sensor->accel_sensitivity, "error: failed to write ACCEL_CONFIG during configure")){ //configures accelerometer sensitivity
        return 0;
    }

    timer_delay_ms(100); //wait a bit after recovery to see if things just need time to settle out

    return 1;
}

//reading whoami is done to see if communication is working.
static int mpu6050DeviceResponsive(mpu6050_instance_t* sensor){
    uint8_t who_am_i;

    if (!sensor) return 0;

    if (!i2c_read_reg_retry(sensor->dev, (uint16_t)WHO_AM_I, &who_am_i,
        "error: failed to read WHO_AM_I during recovery check")){
        return 0;
    }

    return who_am_i == MPU6050_DEV_ADDR_DEFAULT; //who am i is always device address default according to datasheet. Even when ad0 is driven differently.
}

//Note that for mango pi clock is always GPIO_PG12 and data is always GPIO_PG13
//As a last resort, I asked ChatGPT how to reset I2C pins because I couldn't think of anything 
//else more low-level could that could  need to be done in a reset. It said to allow 
//device to complete what it was doing and then send stop condition. We may want to come back 
//to this, as I'm not sure if I've implemented it correctly. ChatGPT also pointed me to this
//reference. I copied the structure of the code here, adapting it to fit my own module/purposes. 
//https://www.totalphase.com/blog/2022/10/clearing-stuck-i2c-bus-using-aardvark-adapter-promira-serial-platform/ 
static void mpu6050ResetI2CPins(void){
    uart_putstring("Resetting I2C pins...\n");

    // Configure pins as GPIO outputs
    gpio_set_output(GPIO_PG12);
    gpio_set_output(GPIO_PG13);

    //Make both lines high
    gpio_write(GPIO_PG12, 1);
    gpio_write(GPIO_PG13, 1);
    timer_delay_us(5);

    //clocking in 9 bits (8 data + 1 ACK/NACK) to allow device to complete what it was doing
    for (int i = 0; i < 9; i++){
        gpio_write(GPIO_PG12, 0);
        timer_delay_us(5);
        gpio_write(GPIO_PG12, 1);
        timer_delay_us(5);
    }

    //Generate stop condition manually:
    gpio_write(GPIO_PG13, 0);
    timer_delay_us(5);
    gpio_write(GPIO_PG12, 1);
    timer_delay_us(5);
    gpio_write(GPIO_PG13, 1);
    timer_delay_us(5);

    uart_putstring("I2C pin reset complete\n");
}

//I wrote this by referencing a lot of i2c recovery functions in different repos which 
//I should've written down but did not. I think this was one of them, but I'm not sure. 
//Sorry about that! 
//https://github.com/rhoblack/stm32_textbook/blob/master/examples/part3/ch14_i2c/i2c_bus_hang_recovery.c
static int mpu6050Recover(mpu6050_instance_t* sensor){
    uart_putstring("Attempting mpu6050 recovery...\n");

    mpu6050ResetI2CPins();
    i2c_init(sensor->clk_freq);
    timer_delay_ms(100);

    i2c_device_t* old_dev = sensor->dev;
    i2c_device_t* new_dev = i2c_new(sensor->device_address);

    if (!new_dev){
        uart_putstring("error: failed to recreate i2c device during recovery\n");
        return 0;
    }

    sensor->dev = new_dev;

    if (!mpu6050ConfigureDevice(sensor)){
        sensor->dev = old_dev;
        free(new_dev);
        uart_putstring("error: failed to reconfigure mpu6050 during recovery\n");
        return 0;
    }
    timer_delay_ms(100);

    if (!mpu6050DeviceResponsive(sensor)){
        sensor->dev = old_dev;
        free(new_dev);
        uart_putstring("error: mpu6050 still not responding after recovery :(\n");
        return 0;
    }

    free(old_dev); //we know by now that the new device works

    sensor->current_acceleration = (mpu6050_3d_vector_t){0};
    sensor->current_angular_velocity = (mpu6050_3d_vector_t){0};

    uart_putstring("mpu6050 recovery succeeded :)\n");
    return 1;
}

///======================= SAFETY FUNCTIONS ======================///

static int is_valid_mpu6050_user_ctrl(mpu6050_user_ctrl_t value){
    unsigned int v = (unsigned int)value;
    if ((v & ~0x77) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_user_ctrl\n");
    return 0;
}

static int is_valid_mpu6050_dev_addr(mpu6050_dev_addr_t value){
    if (value == MPU6050_DEV_ADDR_DEFAULT || value == MPU6050_DEV_ADDR_ALTERNATE){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_dev_addr\n");
    return 0;
}

static int is_valid_mpu6050_gyro_fs_sel(mpu6050_gyro_fs_sel_t value){
    unsigned int v = (unsigned int)value;
    if ((v <= (3<<3)) && (v & ~0x18) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_gyro_fs_sel\n");
    return 0;
}

static int is_valid_mpu6050_accel_fs_sel(mpu6050_accel_fs_sel_t value){
    unsigned int v = (unsigned int)value;
    if ((v <= (3<<3)) && (v & ~0x18) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_accel_fs_sel\n");
    return 0;
}

static int is_valid_mpu6050_dlpf_cfg(mpu6050_dlpf_cfg_t value){
    unsigned int v = (unsigned int)value;
    if (v <= 6){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_dlpf_cfg\n");
    return 0;
}

static int is_valid_mpu6050_clock_sel(mpu6050_clock_sel_t value){
    unsigned int v = (unsigned int)value;
    if (v <= 5 || v == 7){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_clock_sel\n");
    return 0;
}

static int is_valid_mpu6050_int_enable(mpu6050_int_enable_t value){
    unsigned int v = (unsigned int)value;
    if ((v & ~0x19) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_int_enable\n");
    return 0;
}

static int is_valid_mpu6050_int_pin_cfg(mpu6050_int_pin_cfg_t value){
    unsigned int v = (unsigned int)value;
    if ((v & ~0xFE) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_int_pin_cfg\n");
    return 0;
}

static int is_valid_mpu6050_pwr_mgmt_1(mpu6050_pwr_mgmt_1_t value){
    unsigned int v = (unsigned int)value;
    if ((v & ~0xE8) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_pwr_mgmt_1\n");
    return 0;
}

static int is_valid_mpu6050_pwr_mgmt_2(mpu6050_pwr_mgmt_2_t value){
    unsigned int v = (unsigned int)value;
    if ((v & ~0xFF) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_pwr_mgmt_2\n");
    return 0;
}

static int is_valid_mpu6050_int_status(mpu6050_int_status_t value){
    unsigned int v = (unsigned int)value;
    if ((v & ~0x19) == 0){
        return 1;
    }

    uart_putstring("error: invalid mpu6050_int_status\n");
    return 0;
}

static int is_valid_mpu6050_signal_path_reset(mpu6050_signal_path_reset_t value){
    unsigned int v = (unsigned int)value;
    if ((v & ~0x07) == 0){
        return 1;
    }
    uart_putstring("error: invalid mpu6050_signal_path_reset\n");
    return 0;
}

static int is_valid_internal_register_address(internal_register_address_t value){
    unsigned int reg = (unsigned int)value;
    if ((reg & ~0xFF) != 0){
        uart_putstring("error: invalid internal_register_address\n");
        return 0;
    }
    if ((reg >= SELF_TEST_X && reg <= SELF_TEST_A) || (reg >= SMPLRT_DIV && reg <= ACCEL_CONFIG) || (reg >= FIFO_EN && reg <= INT_ENABLE) || (reg >= INT_STATUS && reg <= EXT_SENS_DATA_23) || (reg >= I2C_SLV0_DO && reg <= SIGNAL_PATH_RESET) || (reg >= USER_CTRL && reg <= PWR_MGMT_2) || (reg >= FIFO_COUNTH && reg <= WHO_AM_I)){
        return 1;
    }
    uart_putstring("error: invalid internal_register_address\n");
    return 0;
}

static int is_valid_i2c_clk_freq(i2c_clk_freq_t value){
    unsigned int frequency = (unsigned int)value;
    if (frequency == I2C_100KHZ || frequency == I2C_400KHZ){
        return 1;
    }
    uart_putstring("error: invalid i2c_clk_freq\n");
    return 0;
}

/**********************************************************************
 *                        PUBLIC FUNCTIONS                            *
 **********************************************************************/

mpu6050_instance_t* mpu6050New(gpio_id_t mpu6050_ad0, mpu6050_dev_addr_t mpu6050_device_address, i2c_clk_freq_t mpu6050_clk_freq, uint8_t mpu6050_sample_rate_div, mpu6050_dlpf_cfg_t mpu6050_dlpf, mpu6050_gyro_fs_sel_t mpu6050_gyro_sensitivity, mpu6050_accel_fs_sel_t mpu6050_accel_sensitivity){
    static int frequency_set = 0;
    mpu6050_instance_t* sensor = malloc(sizeof(*sensor));
    if (!sensor){
       uart_putstring("error: malloc failed to allocate memory for mpu6050_instance_t sensor\n"); 
       return NULL;
    }

    if (is_valid_mpu6050_dev_addr(mpu6050_device_address) && is_valid_i2c_clk_freq(mpu6050_clk_freq) && is_valid_mpu6050_dlpf_cfg(mpu6050_dlpf) && is_valid_mpu6050_gyro_fs_sel(mpu6050_gyro_sensitivity) && is_valid_mpu6050_accel_fs_sel(mpu6050_accel_sensitivity)){        
        uart_putstring("creating sensor...\n"); 
        sensor->ad0 = mpu6050_ad0;
        gpio_set_output(sensor->ad0);
        gpio_write(sensor->ad0, (int)(mpu6050_device_address == MPU6050_DEV_ADDR_ALTERNATE));
        timer_delay_ms(100);
       
        uart_putstring("initializing internal sensor variables...\n"); 
        sensor->device_address = mpu6050_device_address; 
        sensor->clk_freq = mpu6050_clk_freq; 
        sensor->sample_rate_div = mpu6050_sample_rate_div; 
        sensor->dlpf = mpu6050_dlpf; 
        sensor->gyro_sensitivity = mpu6050_gyro_sensitivity;
        sensor->accel_sensitivity = mpu6050_accel_sensitivity;
        sensor->gyroscope_lsb_sensitivity = MAX_GYRO_LSB_SENSITIVITY / (1 << (mpu6050_gyro_sensitivity >> MPU6050_GYRO_FS_SEL_SHIFT_AMT)); //This doesn't exactly match the datasheet, as the datasheet rounds, but I think the difference is negligible.
        sensor->accelerometer_lsb_sensitivity = MAX_ACCELEROMETER_LSB_SENSITIVITY / (1 << (mpu6050_accel_sensitivity >> MPU6050_ACCEL_FS_SEL_SHIFT_AMT)); 
        sensor->gyro_bias = (mpu6050_3d_vector_t){0};
        sensor->accel_bias = (mpu6050_3d_vector_t){0};
        sensor->current_readings = (mpu6050_raw_data_t){0};
        sensor->current_acceleration = (mpu6050_3d_vector_t){0};
        sensor->current_angular_velocity = (mpu6050_3d_vector_t){0};

        if (!frequency_set){
            i2c_init(mpu6050_clk_freq);
            frequency_set = 1;
            timer_delay_ms(100);
        }

        uart_putstring("initializing i2c device for sensor...\n"); 
        sensor->dev = i2c_new(mpu6050_device_address);
        if (!sensor->dev){
            uart_putstring("error: failed to create i2c device for sensor\n"); 
            free(sensor);
            return NULL;
        }

        uart_putstring("configuring sensor hardware registers...\n"); 
        if (!mpu6050ConfigureDevice(sensor)){
            free(sensor);
            return NULL;
        }
       
        uart_putstring("calibrating sensor bias...\n"); 
        if (!mpu6050CalibrateBias(sensor, NUM_CALIBRATION_SAMPLES)){
            free(sensor);
            return NULL;
        }
        return sensor;
    }
    uart_putstring("error: invalid input into mpu6050New\n");
    free(sensor);
    return NULL;   
}

int mpu6050Poll(mpu6050_instance_t* sensor){
    if (!i2c_read_reg_n_retry(sensor->dev, (uint16_t)ACCEL_XOUT_H, (uint8_t*)&sensor->current_readings, SENSOR_READING_SIZE_BYTES, "error: failed to read sensor data block from ACCEL_XOUT_H")){
        uart_putstring("Poll read failed. Checking sensor state...\n");
        if (!mpu6050DeviceResponsive(sensor)){
            if (!mpu6050Recover(sensor)){
                uart_putstring("error: mpu6050Poll recovery failed\n");
                return 0;
            }
            if (!i2c_read_reg_n_retry(sensor->dev, (uint16_t)ACCEL_XOUT_H, (uint8_t*)&sensor->current_readings, SENSOR_READING_SIZE_BYTES, "error: failed to read sensor data block after recovery")){
                uart_putstring("error: read still failed after recovery\n");
                return 0;
            }
        }
        uart_putstring("device responds, but read failed, skipping this sample\n");
        return 0;
    }

    int16_t accel_x_raw = (int16_t)((sensor->current_readings.acceleration_x_h << 8) | sensor->current_readings.acceleration_x_l);
    int16_t accel_y_raw = (int16_t)((sensor->current_readings.acceleration_y_h << 8) | sensor->current_readings.acceleration_y_l);
    int16_t accel_z_raw = (int16_t)((sensor->current_readings.acceleration_z_h << 8) | sensor->current_readings.acceleration_z_l);

    double accel_x_g = ((double)accel_x_raw) / sensor->accelerometer_lsb_sensitivity;
    double accel_y_g = ((double)accel_y_raw) / sensor->accelerometer_lsb_sensitivity;
    double accel_z_g = ((double)accel_z_raw) / sensor->accelerometer_lsb_sensitivity;

    double accel_x_bias_corrected_g = accel_x_g - sensor->accel_bias.x;
    double accel_y_bias_corrected_g = accel_y_g - sensor->accel_bias.y;
    double accel_z_bias_corrected_g = accel_z_g - sensor->accel_bias.z;

    double accel_x_mps2 = accel_x_bias_corrected_g * G_TO_MPS2;
    double accel_y_mps2 = accel_y_bias_corrected_g * G_TO_MPS2;
    double accel_z_mps2 = accel_z_bias_corrected_g * G_TO_MPS2;

    sensor->current_acceleration.x = apply_lower_bound(accel_x_mps2, SENSOR_READING_THRESHOLD_ACCEL);
    sensor->current_acceleration.y = apply_lower_bound(accel_y_mps2, SENSOR_READING_THRESHOLD_ACCEL);
    sensor->current_acceleration.z = apply_lower_bound(accel_z_mps2, SENSOR_READING_THRESHOLD_ACCEL);

    int16_t gyro_x_raw = (int16_t)((sensor->current_readings.angular_velocity_x_h << 8) | sensor->current_readings.angular_velocity_x_l);
    int16_t gyro_y_raw = (int16_t)((sensor->current_readings.angular_velocity_y_h << 8) | sensor->current_readings.angular_velocity_y_l);
    int16_t gyro_z_raw = (int16_t)((sensor->current_readings.angular_velocity_z_h << 8) | sensor->current_readings.angular_velocity_z_l);

    double gyro_x_dps = ((double)gyro_x_raw) / sensor->gyroscope_lsb_sensitivity;
    double gyro_y_dps = ((double)gyro_y_raw) / sensor->gyroscope_lsb_sensitivity;
    double gyro_z_dps = ((double)gyro_z_raw) / sensor->gyroscope_lsb_sensitivity;

    double gyro_x_bias_corrected_dps = gyro_x_dps - sensor->gyro_bias.x;
    double gyro_y_bias_corrected_dps = gyro_y_dps - sensor->gyro_bias.y;
    double gyro_z_bias_corrected_dps = gyro_z_dps - sensor->gyro_bias.z;

    sensor->current_angular_velocity.x = apply_lower_bound(gyro_x_bias_corrected_dps, SENSOR_READING_THRESHOLD_GYRO);
    sensor->current_angular_velocity.y = apply_lower_bound(gyro_y_bias_corrected_dps, SENSOR_READING_THRESHOLD_GYRO);
    sensor->current_angular_velocity.z = apply_lower_bound(gyro_z_bias_corrected_dps, SENSOR_READING_THRESHOLD_GYRO);

    return 1;
}

mpu6050_3d_vector_t mpu6050GetAngularVelocity(mpu6050_instance_t* sensor){
    return sensor->current_angular_velocity;
}

mpu6050_3d_vector_t mpu6050GetAcceleration(mpu6050_instance_t* sensor){
    return sensor->current_acceleration;
}