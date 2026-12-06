#ifndef WHEEL_LEG_CONFIG_H
#define WHEEL_LEG_CONFIG_H

/* ============================================================================
 * Build-Mode Feature Switches & Umbrella Configuration Header
 * ============================================================================ */

#ifndef ROBOT_LEG_PD_TEST_SIDE
#define ROBOT_LEG_PD_TEST_SIDE (-1)
#endif
#if ROBOT_LEG_PD_TEST_SIDE < -1 || ROBOT_LEG_PD_TEST_SIDE > 1
#error Invalid ROBOT_LEG_PD_TEST_SIDE
#endif

#ifndef ROBOT_LEG_VOLTAGE_PROBE
#define ROBOT_LEG_VOLTAGE_PROBE 0
#endif
#if ROBOT_LEG_VOLTAGE_PROBE && ROBOT_LEG_PD_TEST_SIDE < 0
#error Voltage probe requires an isolated leg side
#endif

/* Standard firmware uses the native six-state LQR. */
#ifndef ROBOT_NATIVE_LQR
#if ROBOT_LEG_PD_TEST_SIDE >= 0 || (defined(ROBOT_LEGS_ONLY_CALIBRATION) && ROBOT_LEGS_ONLY_CALIBRATION)
#define ROBOT_NATIVE_LQR 0
#else
#define ROBOT_NATIVE_LQR 1
#endif
#endif

#include "robot_hardware_config.h"
#include "leg_control_config.h"
#include "balance_control_config.h"

#endif
