// Local Headers
#include <picoflight/sensors/mpu6050.h>
#include <picoflight/sensors/imu.h>
#include <picoflight/estimation/madgwick.h>
#include <picoflight/orientation/types.h>
#include <picoflight/core/cli.h>
#include <picoflight/core/utilities.h>
#include <picoflight/estimation/lowpass.h>

// PICO-sdk Headers
#include <pico/stdlib.h>
#include <hardware/i2c.h>

// Standard Headers
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

// IMU Parameters
#define MPU6050_I2C_SCL_PIN (15)
#define MPU6050_I2C_SDA_PIN (14)
#define MPU6050_I2C_INST    I2C_INSTANCE(1)
#define MPU6050_I2C_BAUD    200E3
#define MPU6050_SAMPLE_RATE MPU6050_8KHZ_RATE
#define MPU6050_G_SCALE     MPU6050_GYRO_SCALE_250
#define MPU6050_A_SCALE     MPU6050_ACCEL_SCALE_2

#define LOOP_RATE           (1E3)
#define LOOP_RATE_INV       (1/LOOP_RATE)

// Global Variables
bool calibrationPrearm = false;

int main() 
{
    stdio_init_all();

    mpu6050InitBus(
        MPU6050_I2C_INST,
        MPU6050_I2C_SDA_PIN, MPU6050_I2C_SCL_PIN,
        MPU6050_I2C_BAUD
    );
    mpu6050InitDevice(MPU6050_SAMPLE_RATE, MPU6050_G_SCALE, MPU6050_A_SCALE);
    imuSetProcessingScale(MPU6050_G_SCALE, MPU6050_A_SCALE);
    calibrationPrearm = imuGetIsCalibrated();
    if (calibrationPrearm)
        imuLoadCalibration();
    else
        imuSaveCalibrationBlocking(10000);

    while (!stdio_usb_connected());
    cliProcessInputBlocking();

    lowpassInit(10.0f, LOOP_RATE_INV);

    while (1) {
        imuVectors_t IMU_data = lowpassApply(imuGetData());

        platformState_t state = madgwickCompute(IMU_data, LOOP_RATE_INV);
        float temp;
        temp = state.theta.roll;
        state.theta.roll = state.theta.pitch;
        state.theta.pitch = temp;
        temp = state.omega.roll;
        state.omega.roll = state.omega.pitch;
        state.omega.pitch = temp;
        state.omega.roll = -state.omega.roll; // Invert roll omega
        state.theta.roll = -state.theta.roll; // Invert roll theta
        state.omega.pitch = -state.omega.pitch; // Invert pitch omega
        state.theta.pitch = -state.theta.pitch; // Invert pitch theta

        printf("State = {%7.02f %7.02f %7.02f %7.02f %7.02f %7.02f}\r\n",
                RAD_TO_DEG(state.theta.roll), RAD_TO_DEG(state.theta.pitch), RAD_TO_DEG(state.theta.yaw),
                RAD_TO_DEG(state.omega.roll), RAD_TO_DEG(state.omega.pitch), RAD_TO_DEG(state.omega.yaw)
        );

        smartDelay(LOOP_RATE_INV * 1E6);
    }
}
