#ifndef ROBOT_HARDWARE_CONFIG_H
#define ROBOT_HARDWARE_CONFIG_H

/* ============================================================================
 * Hardware, Power, Actuator Conversion, Remote Switch & Mounting Polarity
 * ============================================================================ */

/* 1. Power supply and actuator conversion models (software config, not measured V/I). */
#define WHEEL_SUPPLY_VOLTAGE_V                   12.0f
#define JOINT_DRIVER_SUPPLY_VOLTAGE_V            9.0f
#define WHEEL_VOLTAGE_LIMIT_MV                   6000.0f
#define WHEEL_TORQUE_LIMIT_NM                    0.030f
#ifndef WHEEL_REQUEST_TORQUE_LIMIT_ENABLED
#define WHEEL_REQUEST_TORQUE_LIMIT_ENABLED       0U
#endif
#define JOINT_VOLTAGE_LIMIT_MV                   6900.0f
#define JOINT_TORQUE_LIMIT_NM                    0.700f /* J^T fallback ceiling; 3A*Kt=0.69Nm is tighter. */
#define JOINT_DEFAULT_VOLTAGE_LIMIT_MV           6900.0f
#define JOINT_DEFAULT_BACK_EMF_RATIO             0.0f

/* Legacy voltage-mode Nm/V conversion ratios. */
#define WHEEL_LEFT_TORQUE_RATIO                  0.009142857f
#define WHEEL_RIGHT_TORQUE_RATIO                 0.0101f
#define JOINT_LF_TORQUE_RATIO                    0.0400f
#define JOINT_LR_TORQUE_RATIO                    0.0400f
#define JOINT_RF_TORQUE_RATIO                    0.0400f
#define JOINT_RR_TORQUE_RATIO                    0.0400f

/* 2. Remote arming switch (SBUS CH5: high=306 ON, center=1000 / low=1694 OFF). */
#define ROBOT_DEFAULT_REMOTE_ENABLE              1U
#define ROBOT_REMOTE_CHANNEL_INDEX               4U
#define ROBOT_REMOTE_DEFAULT_ON_RAW              306U
#define ROBOT_REMOTE_DEFAULT_CENTER_RAW          1000U
#define ROBOT_REMOTE_DEFAULT_OFF_RAW             1694U
#define ROBOT_REMOTE_DEFAULT_TOLERANCE_RAW       50U

/* 3. CAN IDs, geometry, IMU axis, and motor mounting polarity. */
#define WHEEL_LEFT_CAN_ID                        3U
#define WHEEL_RIGHT_CAN_ID                       7U
#define WHEEL_RADIUS_M                           0.026f
#define LEFT_LEG_BRANCH                          LEG_BRANCH_DOWN
#define RIGHT_LEG_BRANCH                         LEG_BRANCH_DOWN

/* IMU mounting: nose-down decreases raw roll; 0=roll, 1=pitch. */
#define BODY_PITCH_AXIS                          0U
#define BODY_PITCH_DIRECTION                     (-1.0f)
#define BODY_ROLL_AXIS                           1U
#define BODY_ROLL_DIRECTION                      1.0f /* Positive = right side down; verify in read-only mode */
#define WHEEL_LEFT_DIRECTION                     (-1)
#define WHEEL_RIGHT_DIRECTION                    1
#define WHEEL_LEFT_VOLTAGE_DIRECTION             (-1)
#define WHEEL_RIGHT_VOLTAGE_DIRECTION            1

#endif
