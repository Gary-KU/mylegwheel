#ifndef LEG_CONTROL_CONFIG_H
#define LEG_CONTROL_CONFIG_H

/* ============================================================================
 * Virtual Leg Height, Support, Swing PD, Differential Sync & Pose Safety Guards
 * ============================================================================ */

/* 1. Leg length & axial support (N, m, m/s). */
#define LEG_DEFAULT_TARGET_M                     0.07f
#ifndef LEG_REMOTE_TARGET_ENABLE
#define LEG_REMOTE_TARGET_ENABLE                 1U
#endif
#define LEG_REMOTE_TARGET_MIN_M                  0.045f
#define LEG_REMOTE_TARGET_MAX_M                  0.125f
#define LEG_REMOTE_TARGET_RATE_M_S               0.01f
#define LEG_REMOTE_MAX_ANGLE_SPLIT_RAD           0.174532925f /* Suspend height changes at 10 deg. */
#define LEG_DEFAULT_SUPPORT_FORCE_N              9.0f         /* 1.6kg: ~7.85N/leg static + reserve. */
#if ROBOT_NATIVE_LQR
#define LEG_DEFAULT_SUPPORT_RATE_N_S             24.0f        /* 9N established in 0.375s. */
#else
#define LEG_DEFAULT_SUPPORT_RATE_N_S             2.0f
#endif
#define LEG_DEFAULT_MAX_FORCE_N                  15.0f
#define LEG_DEFAULT_SUPPORT_ONLY                 1U
#define LEG_DEFAULT_POSITION_KP                  5.0f
#if ROBOT_NATIVE_LQR
#define LEG_DEFAULT_SPEED_KP                     30.0f        /* N*s/m */
#define LEG_DEFAULT_SPEED_KI                     80.0f        /* N/m   */
#else
#define LEG_DEFAULT_SPEED_KP                     10.0f
#define LEG_DEFAULT_SPEED_KI                     0.0f
#endif
#define LEG_HEIGHT_INTEGRAL_LIMIT_N              4.5f
#define LEG_HEIGHT_INTEGRAL_RATE_N_S             3.0f
#define LEG_HEIGHT_INTEGRAL_SUPPORT_READY_N      0.05f
#define LEG_DEFAULT_MAX_SPEED_M_S                0.04f
#define LEG_DEFAULT_FILTER_TAU_S                 0.02f
#define LEG_DEFAULT_LENGTH_ERROR_DEADBAND_M      0.001f
#define LEG_DEFAULT_LENGTH_SPEED_DEADBAND_M_S    0.003f

/* Optional over-length unloading (KP=0 disabled in native mode). */
#if ROBOT_NATIVE_LQR
#define LEG_DEFAULT_OVERLENGTH_KP                0.0f
#else
#define LEG_DEFAULT_OVERLENGTH_KP                265.0f
#endif
#define LEG_DEFAULT_OVERLENGTH_MARGIN_M          0.005f
#define LEG_DEFAULT_OVERLENGTH_TRANSITION_M      0.002f
#define LEG_DEFAULT_OVERLENGTH_STARTUP_S         1.0f

/* Optional slow-integral load compensation (disabled by default). */
#define LEG_DEFAULT_LOAD_ENABLE                  0U
#define LEG_DEFAULT_LOAD_KI_N_PER_M_S            20.0f
#define LEG_DEFAULT_LOAD_LIMIT_N                 2.0f
#define LEG_DEFAULT_LOAD_RATE_N_S                0.25f
#define LEG_LOAD_MAX_LEG_ERROR_RAD               0.174532925f /* 10 deg */

/* 2. Virtual leg swing (local PD + LQR common swing). */
#define LEG_DEFAULT_ANGLE_REFERENCE_MODE         LEG_ANGLE_NEUTRAL
#define LEG_DEFAULT_ANGLE_TARGET_RAD             1.5707963267948966f
#define LEG_DEFAULT_ANGLE_REFERENCE_RATE_RAD_S   0.2f
#if ROBOT_NATIVE_LQR
#define LEG_DEFAULT_ANGLE_KP_NM_PER_RAD          0.60f
#define LEG_DEFAULT_ANGLE_KD_NM_S_PER_RAD        0.020f
#define LEG_DEFAULT_ANGLE_LIMIT_NM               0.16f
#define LEG_ANGLE_INTEGRAL_ENABLED               0U
#define LEG_ANGLE_KI_NM_PER_RAD_S                0.80f
#define LEG_ANGLE_I_LIMIT_NM                     0.080f
#define LEG_ANGLE_I_RATE_NM_S                    0.040f
#define LEG_ANGLE_I_DEADBAND_RAD                 0.008726646f
#define LEG_ANGLE_I_MAX_ERROR_RAD                0.34906585f
#define LEG_ANGLE_I_MAX_RATE_RAD_S               0.50f
#define LEG_ANGLE_I_MAX_BODY_PITCH_RAD           0.174532925f
#else
#define LEG_DEFAULT_ANGLE_KP_NM_PER_RAD          0.11f
#define LEG_DEFAULT_ANGLE_KD_NM_S_PER_RAD        0.011f
#define LEG_DEFAULT_ANGLE_LIMIT_NM               0.022f
#endif

/* 3. Differential left/right leg synchronization. */
#define LEG_DEFAULT_SYNC_RATIO                   0.65f
#define LEG_DEFAULT_SYNC_POSITION_KP             12.0f
#define LEG_DEFAULT_SYNC_SPEED_KP                0.06f
#define LEG_DEFAULT_SYNC_MAX_SPEED_RAD_S         20.0f
#define LEG_DEFAULT_SYNC_FILTER_TAU_S            0.004f
#define LEG_DEFAULT_SYNC_LIMIT_NM                0.3f
#define LEG_DEFAULT_SYNC_RATE_NM_S               0.4f
#define LEG_SYNC_DECEL_RATE_SCALE                2.0f
#define LEG_SYNC_DECEL_SPLIT_RAD                 0.13962634f  /* 8 deg */
#define LEG_SYNC_DECEL_SPEED_ERROR_M_S           0.10f
#define LEG_DEFAULT_SYNC_RECOVERY_PRIORITY       1U
#define LEG_SYNC_RECOVERY_RESERVE_RATIO          0.5f
#define LEG_SYNC_RECOVERY_BLEND_RAD              0.087266463f /* 5 deg */

/* 4. Posture & fall safety guards. */
#define ROBOT_POSE_MAX_LEG_ERROR_RAD             1.134464014f /* 65 deg from vertical. */
#define ROBOT_POSE_MAX_SPLIT_RAD                 1.047197551f /* 60 deg left/right.    */
#define ROBOT_POSE_CONFIRM_MS                    40U
#define ROBOT_BODY_PITCH_LIMIT_RAD               0.610865238f /* 35 deg either way.    */
#define ROBOT_BODY_PITCH_CONFIRM_MS              40U

#endif
