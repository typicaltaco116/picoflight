// Local Headers
#include <picoflight/sensors/mpu6050.h>
#include <picoflight/sensors/imu.h>
#include <picoflight/estimation/madgwick.h>
#include <picoflight/actuators/dshotx4.h>
#include <picoflight/rc/sbus.h>
#include <picoflight/rc/rcMixer.h>
#include <picoflight/stability/pid.h>
#include <picoflight/actuators/outputMixer.h>
#include <picoflight/core/utilities.h>
#include <picoflight/core/config.h>
#include <picoflight/core/cli.h>
#include <picoflight/estimation/lowpass.h>
#include <picoflight/staticParams.h>

// pico-sdk Headers
#include <pico/stdlib.h>
#include <hardware/i2c.h>
#include <hardware/watchdog.h>

// Standard Headers
#include <stdio.h>


// Global Variables
pid3Axis_t *controller;
bool calibrationPrearm = false;


void picoflightInit(void)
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

    lowpassInit(LPF_CUTOFF, LOOP_PERIOD_S);
    madgwickSetStepSize(MADGWICK_STEP_SIZE);

    dshotx4Init(
        DSHOT_PINBASE,
        DSHOT_COUNT,
        DSHOT_SPEED,
        DSHOT_PIO,
        DSHOT_SM
    );
    dshotx4SendThrottles((uint16_t[]){0, 0, 0, 0});

    sbusInitBus(SBUS_UART_INST, SBUS_RX_PIN);

    rcMixerInit(
        RATES_ACRO_ROLL_DPS,
        RATES_ACRO_PITCH_DPS,
        RATES_ACRO_YAW_DPS,
        RATES_ANGLE_ROLL_DEG,
        RATES_ANGLE_PITCH_DEG,
        ROLL_CHANNEL,
        PITCH_CHANNEL,
        YAW_CHANNEL
    );
    rcMixerChannelParameters_t mixParams = (rcMixerChannelParameters_t){
        .enabled = true,
        .trimNorm = 0.0f,
        .inMin = SBUS_MIN_VALUE,
        .inMax = SBUS_MAX_VALUE
    };
    rcMixerSetChannelParameters(1, mixParams);
    rcMixerSetChannelParameters(2, mixParams);
    rcMixerSetChannelParameters(3, mixParams);
    rcMixerSetChannelParameters(4, mixParams);


    controller = pid3AxisConstructFromFlash(
            (pidGains_t){.p = 5.0f, .i = 0.0f, .d = 0.0f, .all = 0.5f}, // Roll Rate
            (pidGains_t){.p = 5.0f, .i = 0.0f, .d = 0.0f, .all = 5.0f}, // Roll Angle
            (pidGains_t){.p = 5.0f, .i = 0.0f, .d = 0.0f, .all = 0.5f}, // Pitch Rate
            (pidGains_t){.p = 5.0f, .i = 0.0f, .d = 0.0f, .all = 5.0f}, // Pitch Angle
            (pidGains_t){.p = 5.0f, .i = 0.0f, .d = 0.0f, .all = 0.5f}, // Yaw Rate
            (pidIntegralLimits_t){.iMax = 10.0f, .iMin = -10.0f},
            (pidIntegralLimits_t){.iMax = 10.0f, .iMin = -10.0f},
            (pidIntegralLimits_t){.iMax = 10.0f, .iMin = -10.0f},
            (pidIntegralLimits_t){.iMax = 10.0f, .iMin = -10.0f},
            (pidIntegralLimits_t){.iMax = 10.0f, .iMin = -10.0f}
    );

    outputMixerQuadPinout_t pinout = {
        .m1 = 2, .m2 = 4, .m3 = 3, .m4 = 1,
        .numAux = 0, .aux = NULL
    };
    outputMixerInit(MIXER_QUADCOPTER, &pinout);
}

void handleUSBCLI(void)
{
    if (!stdio_usb_connected())
        return;

    cliProcessInputBlocking(); // Interactive and blocking function.
    watchdog_enable(1 ,1);
    while (1); // Hold until hardware reset.
}

int main(void)
{
    picoflightInit();
    while (!stdio_usb_connected());
    cliProcessInputBlocking();

    bodyAngles_t angleSetpoints;
    bodyRates_t rateSetpoints;
    bool isFailsafe = false;
    bool isArmed = calibrationPrearm;
    bool isAngle = false;
    float throttle = -1;

    // Main loop.
    uint64_t deltaTime_us = LOOP_PERIOD_US;
    while (1) {
        float dt = (float)deltaTime_us * 1E-6;

        //handleUSBCLI();

        imuVectors_t IMU_data = lowpassApply(imuGetData()); // MAJOR SLOWDOWN!!!
        platformState_t state = madgwickCompute(IMU_data, dt); 
        float temp;
        temp = state.theta.roll;
        state.theta.roll = state.theta.pitch;
        state.theta.pitch = temp;
        temp = state.omega.roll;
        state.omega.roll = state.omega.pitch;
        state.omega.pitch = temp;
        state.omega.pitch = -state.omega.pitch; // Invert pitch omega
        state.theta.pitch = -state.theta.pitch; // Invert pitch theta
        state.omega.yaw = -state.omega.yaw; // Invert yaw omega
        state.theta.yaw = -state.theta.yaw; // Invert yaw theta

        rc_t radioChannels;
        if (sbusGetChannels(radioChannels)) {
            isArmed = (radioChannels[ARM_CHANNEL] > 0.0f);
            outputMixerSetArm(isArmed);
            isAngle = (radioChannels[MODE_CHANNEL] < 0.0f);

            if (isAngle) {
                angleSetpoints = rcMixerGetAngleSetpoints(radioChannels);
            }
            else {
                rateSetpoints = rcMixerGetRateSetpoints(radioChannels);
            }
            throttle = radioChannels[THROT_CHANNEL];
        }
        isFailsafe = sbusGetIsFailsafe() || !calibrationPrearm;

        float3_t command;
        if (isAngle) {
            command = pid3AxisGetAngleResponse(
                    controller,
                    state,
                    dt,
                    angleSetpoints,
                    isArmed
            );
        }
        else {
            command = pid3AxisGetRateResponse(
                    controller,
                    state,
                    dt,
                    rateSetpoints,
                    isArmed
            );
        }

        float outputs[4];
        outputMixerGetOutputs(command, throttle, outputs);
        if (isArmed && !isFailsafe) {
            static uint32_t counter = 0;
            if (counter++ % 100 == 0) {
                printf("%7.1f %7.1f %7.1f ",
                        RAD_TO_DEG(angleSetpoints.roll),
                        RAD_TO_DEG(angleSetpoints.pitch),
                        RAD_TO_DEG(angleSetpoints.yaw)
                );
                printf("%7.1f %7.1f %7.1f ",
                        RAD_TO_DEG(state.theta.roll),
                        RAD_TO_DEG(state.theta.pitch),
                        RAD_TO_DEG(state.theta.yaw)
                );
                printf("%5.2f %5.2f %5.2f ", command.x, command.y, command.z);
                printf("%9e\n", dt * 1E6);
                //printf("%5.2f %5.2f %5.2f %5.2f\n", outputs[0], outputs[1], outputs[2], outputs[3]);
            }
            dshotx4SendNormThrottles(outputs);
        }
        else
            dshotx4SendThrottles((uint16_t[]){0, 0, 0, 0});

        deltaTime_us = smartDelay(LOOP_PERIOD_US);
    } // end while (true)
}
