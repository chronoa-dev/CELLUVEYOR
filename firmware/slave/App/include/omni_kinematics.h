/**
 * @file omni_kinematics.h
 * @brief Inverse kinematics for a 3-wheel 120-degree omnidirectional hexagonal cell.
 */

#ifndef OMNI_KINEMATICS_H
#define OMNI_KINEMATICS_H

#include "celluveyor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Computes the 3 individual omni-wheel speeds [RPM] for pure planar translation.
 *
 * Wheel projection equations (3 wheels spaced at 120 degrees):
 *   V0 = v * sin(theta)
 *   V1 = v * ( (sqrt(3)/2) * cos(theta) - 0.5 * sin(theta) )
 *   V2 = v * (-(sqrt(3)/2) * cos(theta) - 0.5 * sin(theta) )
 *
 * Invariant: V0 + V1 + V2 = 0 (zero net angular velocity).
 *
 * @param heading_deg Desired translation heading in degrees.
 * @param speed_rpm Desired translation speed magnitude in RPM.
 * @param out_wheel_rpm Output array of 3 wheel target speeds [RPM].
 */
void omni_compute_translation_rpm(float heading_deg,
                                  float speed_rpm,
                                  float out_wheel_rpm[CELLUVEYOR_MOTORS_PER_CELL]);

/**
 * @brief Converts desired package rotation angle [deg] around cell center into wheel angle [deg].
 *
 * wheel_deg = (cell_radius_mm / wheel_radius_mm) * package_rotation_deg
 */
float omni_package_deg_to_wheel_deg(float package_rotation_deg,
                                    float cell_radius_mm,
                                    float wheel_radius_mm);

#ifdef __cplusplus
}
#endif

#endif /* OMNI_KINEMATICS_H */
