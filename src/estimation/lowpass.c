// Primary Header
#include <picoflight/estimation/lowpass.h>

// Local headers
#include <picoflight/sensors/imu.h>
#include <picoflight/core/utilities.h>

// Standard Headers
#include <math.h>

static gyro_t _state;
static float3_t _alpha;

void lowpassInit(float cutoffFreqHz, float deltaTime)
{
    float rc = 1.0f / (2.0f * M_PI * cutoffFreqHz);
    _alpha.x = deltaTime / (rc + deltaTime);
    _alpha.y = deltaTime / (rc + deltaTime);
    _alpha.z = deltaTime / (rc + deltaTime);
    _state.x = 0.0f;
    _state.y = 0.0f;
    _state.z = 0.0f;
}

gyro_t lowpassGetFiltered(gyro_t input)
{
    _state.x += _alpha.x * (input.x - _state.x);
    _state.y += _alpha.y * (input.y - _state.y);
    _state.z += _alpha.z * (input.z - _state.z);
    return _state;
}

imuVectors_t lowpassApply(imuVectors_t imu)
{
    imu.gyro = lowpassGetFiltered(imu.gyro);
    return imu;
}
