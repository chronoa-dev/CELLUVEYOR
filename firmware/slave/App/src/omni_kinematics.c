/**
 * @file omni_kinematics.c
 * @brief Single-precision 3-wheel omnidirectional inverse kinematics implementation.
 */

#include "omni_kinematics.h"
#include <math.h>

#define OMNI_DEG_TO_RAD_F    (0.01745329251994329577f)
#define OMNI_SQRT3_OVER_2_F  (0.86602540378443864676f)

void omni_compute_translation_rpm(float heading_deg,
                                  float speed_rpm,
                                  float out_wheel_rpm[CELLUVEYOR_MOTORS_PER_CELL])
{
    if (out_wheel_rpm == NULL) {
        return;
    }

    const float rad   = heading_deg * OMNI_DEG_TO_RAD_F;
    const float s     = sinf(rad);
    const float c     = cosf(rad);

    out_wheel_rpm[0] = speed_rpm * s;
    out_wheel_rpm[1] = speed_rpm * ((OMNI_SQRT3_OVER_2_F * c) - (0.5f * s));
    out_wheel_rpm[2] = speed_rpm * ((-OMNI_SQRT3_OVER_2_F * c) - (0.5f * s));
}

float omni_package_deg_to_wheel_deg(float package_rotation_deg,
                                    float cell_radius_mm,
                                    float wheel_radius_mm)
{
    if (wheel_radius_mm <= 0.0f) {
        return 0.0f;
    }
    return (cell_radius_mm / wheel_radius_mm) * package_rotation_deg;
}
