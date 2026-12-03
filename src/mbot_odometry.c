#include "mbot_odometry.h"
#include <math.h>
#include <stdbool.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

void mbot_calculate_odometry(float vx, float vy, float wz, float dt, float* x, float* y, float* theta) {
    // Update pose
    *x += vx * dt * cos(*theta) - vy * dt * sin(*theta);
    *y += vx * dt * sin(*theta) + vy * dt * cos(*theta);
    *theta += wz * dt;

    // Normalize theta to [-pi, pi]
    while (*theta > PI) *theta -= 2.0 * PI;
    while (*theta <= -PI) *theta += 2.0 * PI;
}

void mbot_calculate_gyrodometry(float vx, float vy, float wz, float dt, float gyro_z,
                                float *x, float *y, float *theta)
{
    if (!x || !y || !theta || dt <= 0.0f) return;

    // Gyro bias (rad/s): the gyro reads this much while not turning (~0.004 rad/s = 0.22 deg/s
    // measured on a robot at rest, i.e. ~13 deg of heading drift per minute if not removed).
    // Learned while the wheels say the robot is still, and subtracted from every reading.
    static float gyro_bias = 0.0f;
    const bool still = fabsf(vx) < 0.005f && fabsf(wz) < 0.01f;  // wheels: not moving
    if (still) {
        gyro_bias += 0.01f * (gyro_z - gyro_bias);  // slow average, ~1 s at 100 Hz
    }
    // While still, trust the wheels (heading doesn't change); otherwise the bias-corrected gyro.
    const float w = still ? 0.0f : gyro_z - gyro_bias;

    // Midpoint heading for more accurate position integration.
    float th = *theta + 0.5f * w * dt;
    float c = cosf(th), s = sinf(th);

    *x += (vx * c - vy * s) * dt;
    *y += (vx * s + vy * c) * dt;
    *theta += w * dt;

    // Normalize heading to (-pi, pi].
    while (*theta > PI)   *theta -= 2.0f * PI;
    while (*theta <= -PI) *theta += 2.0f * PI;
}