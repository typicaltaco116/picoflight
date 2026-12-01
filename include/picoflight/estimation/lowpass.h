#pragma once

// Local Headers
#include <picoflight/sensors/imu.h>

void lowpassInit(float cutoffFreqHz, float deltaTime);

gyro_t lowpassGetFiltered(gyro_t input);

imuVectors_t lowpassApply(imuVectors_t imu);
