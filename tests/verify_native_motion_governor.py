"""Exercise the production task's feedback-gated motion reference lifecycle.

Wheel and IMU feedback are prescribed independently of controller output.
These are command/permission checks, not a prediction of physical braking or
evidence that the robot can balance, stop, or follow a ground trajectory.
The startup parking hold uses the production servo default. Other cases
disable the coupled servo to isolate reference lifecycle checks.
"""
import ast
from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
tree = ast.parse((ROOT / "tests/verify_wheel_leg_control.py").read_text(encoding="utf-8"))
strings = {
    node.targets[0].id: ast.literal_eval(node.value)
    for node in tree.body
    if isinstance(node, ast.Assign)
    and isinstance(node.targets[0], ast.Name)
    and isinstance(node.value, ast.Constant)
    and isinstance(node.value.value, str)
}
prefix = strings["harness"].split("int main(void) {")[0]
fixture = r'''
#include "balance_motion_reference.h"
#include "balance_parking_gains.h"

static unsigned dwell_frames(void) {
 unsigned frames=(unsigned)ceilf(BALANCE_MOTION_STOP_DWELL_S/.005f-1e-5f);
 assert(frames>0);return frames;
}
static void velocity(float v) {
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-v/WHEEL_RADIUS_M;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=v/WHEEL_RADIUS_M;
}
static void pose(float body_deg) {
 imu.attitude_deg[BODY_PITCH_AXIS]=body_deg/BODY_PITCH_DIRECTION;
 for(unsigned side=0;side<2;++side)swing_feedback(side,LEG_DEFAULT_TARGET_M,1.5707963267948966f,0);
}
static void stopped(void) {
 assert(!g_robot_control.enable && !g_balance.enable && !g_dual_hold.enable);
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_PARKED);
 assert(g_balance_motion_reference.velocity_m_s==0 && g_balance_motion_reference.goal_m==0);
 assert(g_balance_motion_reference.quiet_s==0);
 assert(!g_balance.position_locked && !g_balance.motion_braking);
 for(unsigned group=0;group<2;++group)for(unsigned i=0;i<8;++i)assert(data[group][i]==0);
}
static void disarm(void) {
 remote_sample.frame.channel[4]=1000;
 for(unsigned n=0;n<3;++n){step();stopped();}
}
static void configure(unsigned startup) {
 disarm();
 for(unsigned i=0;i<8;++i) {
  motors[i].online=motors[i].joint_calibrated=1;
  motors[i].age_ms=0;
 }
 imu=(ImuSample){0};imu_ok=1;pose(0);velocity(0);
 remote_ok=remote_fresh=1;
 motion_sticks=(SbusSticks){.valid=1,.calibrated=1,.raw_ch2=1000};
 g_robot_control.remote_enable=1;g_robot_control.startup_enable=startup;
 g_robot_control.feedback_only=0;
 g_dual_hold.target_m=LEG_DEFAULT_TARGET_M;g_dual_hold.sync_ratio=0;
 g_dual_hold.feedforward_target_n=9;g_dual_hold.feedforward_rate_n_s=24;
 g_balance.pitch_trim_deg=0;
 g_balance_bias.enable=g_balance_bias.shadow_enable=0;
 g_balance_parking_integral.enable=0;
 g_balance_servo.enable=0; /* Exercise reference lifecycle independently of LQI. */
 g_balance_motion_reference.enable=1;
 g_robot_motion.config.enable=1;
 g_robot_motion.config.max_forward_m_s=ROBOT_MOTION_DEFAULT_FORWARD_M_S;
 remote_sample.frame.channel[4]=1000;step();stopped();
 remote_sample.frame.channel[4]=306;
}
static void active_step(void) {
 float before=g_balance.reference[3];
 step();
 assert(g_robot_control.enable && g_balance.status==1 && g_dual_hold.status==1);
 assert(g_balance.reference[3]==g_balance_motion_reference.velocity_m_s);
 assert(g_balance.parking_target_m==g_balance_motion_reference.goal_m);
 assert(fabsf(g_balance.reference[3])<=ROBOT_MOTION_DEFAULT_FORWARD_M_S+1e-6f);
 assert(fabsf(g_balance.reference[3]-before)<=
        BALANCE_MOTION_NEUTRAL_BRAKE_ACCELERATION_M_S2*.005f+1e-6f);
}
static void arm(void) {
 for(unsigned n=0;n<800;++n)active_step();
 assert(g_robot_control.startup_phase==ROBOT_STARTUP_BALANCE);
 assert(g_robot_motion.neutral_ready && g_balance.position_locked);
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_PARKED);
}
static void cruise(float sign) {
 configure(0);arm();
 motion_sticks.forward=sign;
 for(unsigned n=0;n<250;++n)active_step();
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_TRACKING);
 assert(fabsf(g_balance.reference[3]-sign*.4f)<1e-6f);
 assert(!g_balance.position_locked);
}
static void fixed_goal(float goal) {
 assert(g_balance.parking_target_m==goal);
 assert(g_balance_motion_reference.goal_m==goal);
}
static void startup_parking_hold(float sign) {
 configure(0);
 g_balance_servo.enable=BALANCE_NATIVE_SERVO_ENABLE;
 arm();
 assert(g_robot_motion.startup_quiet_ms==200U && !g_robot_motion.drive_released);
 const float goal=g_balance.parking_target_m;

 /* The average hides opposing wheel motion. The completed dwell must be
  * revoked while either wheel rolls, before the first drive request. */
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=sign*.08f/WHEEL_RADIUS_M;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=sign*.08f/WHEEL_RADIUS_M;
 motion_sticks.forward=sign;
 active_step();fixed_goal(goal);
 assert(g_robot_motion.startup_quiet_ms==0 && !g_robot_motion.neutral_ready);
 assert(!g_robot_motion.drive_released && g_robot_motion.command.forward_m_s==0);

 velocity(0);
 for(unsigned n=0;n<50U;++n){active_step();fixed_goal(goal);}
 assert(!g_robot_motion.drive_released && !g_robot_motion.neutral_ready);
 motion_sticks.forward=0;
 for(unsigned n=0;n<40U;++n){active_step();fixed_goal(goal);}
 assert(g_robot_motion.startup_quiet_ms==195U && !g_robot_motion.neutral_ready);
 active_step();fixed_goal(goal);
 assert(g_robot_motion.startup_quiet_ms==200U && g_robot_motion.neutral_ready);
 assert(!g_robot_motion.drive_released && g_balance.position_locked);
 velocity(sign*.05f);
 active_step();fixed_goal(goal);
 assert(g_robot_motion.startup_quiet_ms==200U && g_robot_motion.neutral_ready);
 motion_sticks.forward=sign;
 active_step();fixed_goal(goal);
 assert(g_robot_motion.startup_quiet_ms==200U && g_robot_motion.neutral_ready);
 assert(!g_robot_motion.drive_released && g_robot_motion.command.forward_m_s==0);
 velocity(0);
 active_step();
 assert(g_robot_motion.drive_released && g_robot_motion.command.requested_forward_m_s*sign>0);
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_TRACKING && !g_balance.position_locked);
 assert(fabsf(g_balance.reference[3]-sign*.002f)<1e-6f);
 disarm();
 assert(!g_robot_motion.drive_released && !g_robot_motion.startup_quiet_ms);
}

static void resume_neutral_brake(float sign, unsigned reverse_pulse) {
 configure(0);
 g_balance_servo.enable=BALANCE_NATIVE_SERVO_ENABLE;
 arm();
 motion_sticks.forward=sign;
 for(unsigned n=0;n<250;++n)active_step();
 motion_sticks.forward=0;
 velocity(sign*.194f);
 float goal=g_balance.parking_target_m;
 for(unsigned n=0;n<125;++n){active_step();fixed_goal(goal);}
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING && g_balance.reference[3]==0);
 if(reverse_pulse) {
  motion_sticks.forward=-sign*.0025f;
  active_step();
  assert(g_robot_motion.command.requested_forward_m_s*sign<0);
 }
 motion_sticks.forward=sign*.28f; /* Gen20 accepted +.112m/s while rolling forward at +.194. */
 float before_x=g_balance.reference[2];
 active_step();fixed_goal(goal);
 assert(fabsf(g_robot_motion.command.requested_forward_m_s-sign*.112f)<1e-6f);
 if(reverse_pulse) {
  for(unsigned n=0;n<40;++n) {
   active_step();fixed_goal(goal);
   assert(g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING && g_balance.reference[3]==0);
  }
  velocity(0);
  for(unsigned n=0;n<dwell_frames();++n){active_step();fixed_goal(goal);}
 } else {
  assert(fabsf(g_balance.reference[2]-before_x)<=.002001f);
 }
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_TRACKING && g_balance.reference[3]==0);
 before_x=g_balance.reference[2];
 active_step();
 float first_step=reverse_pulse ? .002f : .004f;
 assert(fabsf(g_balance.reference[3]-sign*first_step)<1e-6f);
 assert(fabsf(g_balance.reference[2]-before_x)<=.002001f);
 if (!reverse_pulse) {
  /* The upstream target takes 140ms to reach .112m/s. The governor
   * follows it within one frame, then ordinary tracking resumes at .40m/s². */
  for(unsigned n=1;n<28;++n) {
   active_step();
   assert(fabsf(g_balance.reference[3]-sign*(n+1)*.004f)<1e-6f);
  }
  motion_sticks.forward=sign;
  active_step();
  assert(fabsf(g_balance.reference[3]-sign*.114f)<1e-6f);
 }
 disarm();
}
static unsigned neutral_dwell_frames(void) {
 return (unsigned)ceilf(BALANCE_NEUTRAL_CAPTURE_DWELL_S/.005f-1e-5f);
}
static void neutral_stop(float sign) {
 cruise(sign);
 float goal=g_balance.parking_target_m;
 motion_sticks.forward=0;velocity(sign*.25f);
 float prior_speed=g_balance.reference[3];
 active_step();fixed_goal(goal);
 assert(fabsf(sign*(prior_speed-g_balance.reference[3])-.009f)<1e-6f);
 assert(g_robot_motion.command.requested_forward_m_s==0);
 assert(sign*g_robot_motion.command.forward_m_s>.3f); /* Upstream still moving. */
 assert(g_balance.motion_braking && g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING);
 for(unsigned n=0;n<240;++n) {
  active_step();fixed_goal(goal);
  assert(sign*g_balance.reference[3]>=0 && g_balance.motion_braking);
 }
 assert(g_balance.reference[3]==0 && !g_balance.position_locked);
 assert(g_balance_motion_reference.quiet_s==0);
 assert(fabsf(g_balance.state[2]-goal)>.20f); /* Goal did not follow measured coasting. */
 velocity(0);
 for(unsigned n=0;n+1<neutral_dwell_frames();++n) {
  active_step();fixed_goal(goal);assert(g_balance.motion_braking && !g_balance.position_locked);
  assert(fabsf(g_balance_motion_reference.quiet_s-(n+1)*.005f)<1e-6f);
 }
 active_step();
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_PARKED && g_balance.position_locked);
 float settled_goal=g_balance.parking_target_m;
 assert(settled_goal==g_balance.state[2] && fabsf(settled_goal-goal)>.20f);
 for(unsigned n=0;n<80;++n){active_step();fixed_goal(settled_goal);assert(g_balance.reference[3]==0);}
 disarm();
}
static void reversal(float sign) {
 cruise(sign);
 float goal=g_balance.parking_target_m;
 motion_sticks.forward=-sign;velocity(sign*.25f);
 const float prior_speed=g_balance.reference[3];
 for(unsigned n=0;n<240;++n) {
  active_step();fixed_goal(goal);
  if(n==0)assert(fabsf(sign*(prior_speed-g_balance.reference[3])-.006f)<1e-6f);
  assert(g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING);
  assert(sign*g_balance.reference[3]>=0);
 }
 assert(-sign*g_robot_motion.command.forward_m_s>.39f);
 assert(g_balance.reference[3]==0 && g_balance.position_locked);
 /* Upstream has already reversed; feedback alone holds the new reference. */
 velocity(sign*BALANCE_MOTION_STOP_SPEED_M_S*.95f);
 for(unsigned n=0;n+1<dwell_frames();++n) {
  active_step();fixed_goal(goal);assert(g_balance.motion_braking);
  assert(fabsf(g_balance_motion_reference.quiet_s-(n+1)*.005f)<1e-6f);
 }
 velocity(-sign*BALANCE_MOTION_STOP_SPEED_M_S*1.05f);active_step();fixed_goal(goal);
 assert(g_balance_motion_reference.quiet_s==0 && g_balance.motion_braking);
 velocity(-sign*BALANCE_MOTION_STOP_SPEED_M_S*.95f);
 for(unsigned n=0;n+1<dwell_frames();++n) {
  active_step();fixed_goal(goal);assert(g_balance.motion_braking);
  assert(fabsf(g_balance_motion_reference.quiet_s-(n+1)*.005f)<1e-6f);
 }
 active_step();fixed_goal(goal);
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_TRACKING);
 assert(g_balance.reference[3]==0); /* Completion must not release a stored .4m/s target. */
 active_step();
 assert(fabsf(g_balance.reference[3]+sign*.002f)<1e-7f);
 disarm();
}
static void turning_neutral_stop(float sign) {
 cruise(sign);
 float goal=g_balance.parking_target_m;
 float prior_speed=g_balance.reference[3];
 motion_sticks.forward=0;motion_sticks.yaw=sign;velocity(sign*.25f);
 active_step();fixed_goal(goal);
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING);
 assert(g_robot_motion.command.requested_forward_m_s==0);
 assert(fabsf(g_robot_motion.command.requested_turn_rad_s)>.02f);
 assert(fabsf(sign*(prior_speed-g_balance.reference[3])-.006f)<1e-6f);

 for(unsigned n=0;n<5;++n)active_step();
 prior_speed=g_balance.reference[3];
 motion_sticks.yaw=0;
 active_step();fixed_goal(goal);
 assert(g_robot_motion.command.requested_turn_rad_s==0);
 assert(fabsf(g_robot_motion.command.turn_rad_s)>.02f);
 assert(fabsf(sign*(prior_speed-g_balance.reference[3])-.006f)<1e-6f);

 for(unsigned n=0;n<20;++n) {
  prior_speed=g_balance.reference[3];
  active_step();fixed_goal(goal);
  if(fabsf(g_robot_motion.command.turn_rad_s)<.02f)break;
 }
 assert(fabsf(g_robot_motion.command.turn_rad_s)<.02f);
 assert(fabsf(sign*(prior_speed-g_balance.reference[3])-.009f)<1e-6f);
 for(unsigned n=0;n<100;++n) {
  active_step();fixed_goal(goal);
  assert(!g_balance.position_locked);
 }
 assert(g_balance.reference[3]==0 && g_balance_motion_reference.quiet_s==0);
 velocity(0);
 for(unsigned n=0;n+1<neutral_dwell_frames();++n) {
  active_step();fixed_goal(goal);assert(!g_balance.position_locked);
 }
 active_step();
 assert(g_balance.position_locked && g_balance.parking_target_m==g_balance.state[2]);
 disarm();
}
static void release_during_reversal(float sign) {
 cruise(sign);
 float goal=g_balance.parking_target_m;
 motion_sticks.forward=-sign;velocity(sign*.25f);
 for(unsigned n=0;n<150;++n)active_step();
 assert(g_balance.motion_braking && g_balance.reference[3]==0);
 velocity(sign*.02f);
 for(unsigned n=0;n<dwell_frames()/2;++n)active_step();
 assert(g_balance_motion_reference.quiet_s>0);
 motion_sticks.forward=0;velocity(0);
 for(unsigned n=0;n+1<neutral_dwell_frames();++n) {
  active_step();fixed_goal(goal);assert(!g_balance.position_locked);
 }
 active_step();
 assert(g_balance.position_locked && g_balance.parking_target_m==g_balance.state[2]);
 disarm();
}
#include "wheel_leg_internal.h"
static void sbus_frame_after_observer_tick(void) {
 cruise(1);
 assert(g_robot_motion.drive_released && g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY);
 WheelLegDebug state=g_wheel_leg;
 /* The SBUS mock stamps a newly acquired frame at the current HAL tick. */
 state.tick_ms=now-1U;
 motion_sticks.frame_count=1U;
 wl_motion_update(&state);
 assert(g_robot_motion.command.status==ROBOT_MOTION_TARGET_READY);
 assert(g_robot_motion.drive_released && g_robot_motion.command.requested_forward_m_s>0);
 disarm();
}
static void permissions(void) {
 /* A rejected motion source must retain the pre-existing immediate-zero
  * contract. It must not turn rejection into a neutral-intent brake ramp.
  * Preserving the parking goal also matters while startup is NOT_READY. */
 for(unsigned kind=0;kind<4;++kind) {
  cruise(1);float goal=g_balance.parking_target_m;
  if(kind==0)motion_sticks.valid=0;
  if(kind==1)motion_sticks.calibrated=0;
  if(kind==2)g_robot_motion.config.enable=0;
  if(kind==3)motion_sticks.forward=NAN;
  step();
  assert(g_robot_control.enable && g_balance.status==1 && g_dual_hold.status==1);
  assert(g_robot_motion.command.status!=ROBOT_MOTION_TARGET_READY);
  assert(g_robot_motion.command.forward_m_s==0);
  assert(g_balance.reference[3]==0 && g_balance_motion_reference.velocity_m_s==0);
  assert(g_balance_motion_reference.phase==BALANCE_MOTION_PARKED);
  assert(g_balance_motion_reference.quiet_s==0);fixed_goal(goal);
  for(unsigned n=0;n<20;++n){step();fixed_goal(goal);assert(g_balance.reference[3]==0);}
  disarm();
 }
}
static void check_parking_gains(float extra_reduction) {
 float gain[12],integral[2];
 assert(BalanceParking_Gain(g_balance.leg_length_m,gain,integral));
 assert(g_balance.reference[3]==0);
 assert(g_balance_servo.blend>.99999f && g_balance_servo.parking_blend>.99999f);
 const float prior_near=fmaxf(0,1-fabsf(g_balance.parking_error_m)/BALANCE_PARKING_CROSSING_WINDOW_M);
 const float prior_moving=fminf(1,fabsf(g_balance.state[3])/BALANCE_PARKING_CROSSING_FULL_SPEED_M_S);
 const float prior_scale=1-BALANCE_PARKING_CROSSING_RATE_REDUCTION*prior_near*prior_moving;
 for(unsigned i=4;i<8;++i)gain[i]*=BALANCE_NATIVE_PARKING_TRANSLATION_SCALE;
 gain[6]*=prior_scale*(1-extra_reduction);
 gain[7]*=prior_scale*(1-extra_reduction);
 const float speed_term=-gain[6]*g_balance.state[3];
 assert(fabsf(g_balance.wheel_torque_component_nm[3]-speed_term)<2e-7f);

 float torque[2]={0};
 for(unsigned i=0;i<6;++i)
  for(unsigned row=0;row<2;++row)
   torque[row]-=gain[2*i+row]*(g_balance.state[i]-g_balance.reference[i]);
 torque[0]+=g_balance_servo.wheel_integral_nm+g_balance.motion_damping_torque_nm;
 torque[1]=g_balance.leg_scale*torque[1]+g_balance_servo.leg_integral_nm+g_balance_equilibrium_tp_nm;
 assert(fabsf(g_balance.torque_nm[0]-torque[0])<2e-7f);
 assert(fabsf(g_balance.torque_nm[1]-torque[1])<2e-7f);
}
static void parked_velocity_taper(float sign) {
 configure(0);g_balance_servo.enable=BALANCE_NATIVE_SERVO_ENABLE;arm();
 float goal=g_balance.parking_target_m;
 const float speed[3]={.03f,.08f,.14f};
 const float reduction[3]={0,.10f,.20f};
 for(unsigned i=0;i<3;++i) {
  velocity(sign*speed[i]);active_step();fixed_goal(goal);
  assert(g_balance_motion_reference.phase==BALANCE_MOTION_PARKED);
  const float near=fmaxf(0,1-fabsf(g_balance.state[2]-g_balance.reference[2])/.10f);
  assert(near>.9f);
  check_parking_gains(reduction[i]*near);
 }
 for(unsigned n=0;n<180;++n)active_step();
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_PARKED);
 assert(fabsf(g_balance.state[2]-g_balance.reference[2])>.10f);
 check_parking_gains(0);
 disarm();

 configure(0);g_balance_servo.enable=BALANCE_NATIVE_SERVO_ENABLE;arm();
 motion_sticks.forward=sign;
 for(unsigned n=0;n<8;++n)active_step();
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_TRACKING);
 goal=g_balance.parking_target_m;
 motion_sticks.forward=0;velocity(sign*.14f);
 for(unsigned n=0;n<90;++n)active_step();
 fixed_goal(goal);
 assert(g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING);
 assert(!g_balance.position_locked);
 assert(fabsf(g_balance.state[2]-g_balance.reference[2])<.10f);
 check_parking_gains(0);
 velocity(0);
 active_step();fixed_goal(goal);
 velocity(-sign*.14f);
 active_step();fixed_goal(goal);
 assert(!g_balance.position_locked && g_balance_motion_reference.quiet_s==0);
 check_parking_gains(BALANCE_NEUTRAL_REBOUND_RATE_REDUCTION);
 disarm();
}
static void speed_scheduled_stop(float sign, float speed) {
 configure(0);g_balance_servo.enable=BALANCE_NATIVE_SERVO_ENABLE;arm();
 motion_sticks.forward=sign*speed/ROBOT_MOTION_DEFAULT_FORWARD_M_S;
 active_step();
 velocity(sign*speed);
 for(unsigned n=0;n<220;++n)active_step();
 float before=g_balance.reference[3];
 motion_sticks.forward=0;
 active_step();
 const float expected=speed>.29f ? BALANCE_FAST_NEUTRAL_BRAKE_ACCEL_M_S2 :
                                  BALANCE_MOTION_NEUTRAL_BRAKE_ACCELERATION_M_S2;
 assert(fabsf(sign*(before-g_balance.reference[3])-expected*.005f)<1e-6f);
 assert(!g_balance.position_locked && g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING);
 disarm();
}
static void straight_neutral_capture(float sign) {
 configure(0);g_balance_servo.enable=BALANCE_NATIVE_SERVO_ENABLE;arm();
 motion_sticks.forward=sign;
 for(unsigned n=0;n<150;++n)active_step();
 const float old_goal=g_balance.parking_target_m;
 motion_sticks.forward=0;velocity(sign*.11f);
 for(unsigned n=0;n<160;++n) {
  active_step();fixed_goal(old_goal);
  assert(!g_balance.position_locked);
  assert(fabsf(g_balance.reference[2]-g_balance.state[2])<1e-6f);
 }
 assert(g_balance.reference[3]==0);
 assert(fabsf(g_balance.state[2]-old_goal)>.02f);
 assert(fabsf(g_balance.reference[2]-g_balance.state[2])<1e-6f);
 motors[WHEEL_LEFT_CAN_ID-1].speed_rad_s=-.08f/WHEEL_RADIUS_M;
 motors[WHEEL_RIGHT_CAN_ID-1].speed_rad_s=-.08f/WHEEL_RADIUS_M;
 for(unsigned n=0;n<60;++n) {
  active_step();fixed_goal(old_goal);
  assert(fabsf(g_balance.state[3])<1e-6f && g_balance_motion_reference.quiet_s==0);
 }
 velocity(0);pose(4);
 for(unsigned n=0;n<60;++n) {
  active_step();fixed_goal(old_goal);
  assert(!g_balance.position_locked && g_balance_motion_reference.quiet_s==0);
 }
 pose(0);
 imu.gyro_rad_s[BODY_PITCH_AXIS]=.11f;
 for(unsigned n=0;n<60;++n) {
  active_step();fixed_goal(old_goal);
  assert(!g_balance.position_locked && g_balance_motion_reference.quiet_s==0);
 }
 imu.gyro_rad_s[BODY_PITCH_AXIS]=0;
 const unsigned frames=(unsigned)ceilf(BALANCE_NEUTRAL_CAPTURE_DWELL_S/.005f-1e-5f);
 for(unsigned n=0;n<frames/2;++n)active_step();
 assert(g_balance_motion_reference.quiet_s>0 && !g_balance.position_locked);
 velocity(sign*.06f);active_step();fixed_goal(old_goal);
 assert(g_balance_motion_reference.quiet_s==0 && !g_balance.position_locked);
 velocity(0);
 for(unsigned n=0;n+1<frames;++n) {
  active_step();fixed_goal(old_goal);
  assert(!g_balance.position_locked && g_balance_motion_reference.phase==BALANCE_MOTION_BRAKING);
 }
 float previous_reference=g_balance.reference[2];
 active_step();
 assert(g_balance.position_locked && g_balance_motion_reference.phase==BALANCE_MOTION_PARKED);
 float settled_goal=g_balance.parking_target_m;
 assert(settled_goal==g_balance.state[2] && fabsf(settled_goal-old_goal)>.015f);
 assert(fabsf(g_balance.reference[2]-previous_reference)<=ROBOT_MOTION_DEFAULT_FORWARD_M_S*.005f+1e-6f);
 velocity(sign*.08f);
 for(unsigned n=0;n<60;++n){active_step();fixed_goal(settled_goal);assert(g_balance.position_locked);}
 disarm();
}
int main(void) {
 assert(ROBOT_NATIVE_LQR && BALANCE_MOTION_REFERENCE_ENABLE==1);
 assert(g_balance_servo.enable==BALANCE_NATIVE_SERVO_ENABLE);
 assert(BALANCE_MOTION_ACCELERATION_M_S2==.4f && BALANCE_MOTION_BRAKE_ACCELERATION_M_S2==1.2f);
 assert(BALANCE_MOTION_NEUTRAL_BRAKE_ACCELERATION_M_S2==1.8f);
 neutral_stop(1);neutral_stop(-1);
 puts("PASS: both neutral stops use raw intent, measured dwell and fixed parking targets through the production task");
 reversal(1);reversal(-1);
 puts("PASS: both reversals wait for actual low speed, reset noisy dwell and restart without a target jump");
 turning_neutral_stop(1);turning_neutral_stop(-1);
 release_during_reversal(1);release_during_reversal(-1);
 puts("PASS: release during reversal starts a fresh parking dwell and captures only after it completes");
 puts("PASS: brisk braking applies to straight accepted neutral, retaining the original rate during reversal and commanded or slewing turns");
 startup_parking_hold(1);startup_parking_hold(-1);
 puts("PASS: startup holds a fixed parking goal, requires 200 ms of quiet wheels and accepts only a new deflection");
 for(int sign=-1;sign<=1;sign+=2) {
  resume_neutral_brake((float)sign,0);resume_neutral_brake((float)sign,1);
 }
 puts("PASS: the default servo rejoins aligned rolling after neutral; one accepted reverse pulse commits the full dwell");
 parked_velocity_taper(1);parked_velocity_taper(-1);
 puts("PASS: native PARKED reduces both wheel and swing velocity feedback near the goal, preserves low-speed/far gains and excludes BRAKING");
 speed_scheduled_stop(1,.12f);speed_scheduled_stop(-1,.12f);
 speed_scheduled_stop(1,.33f);speed_scheduled_stop(-1,.33f);
 puts("PASS: a light release retains the original ramp and a fast release decelerates more gently");
 straight_neutral_capture(1);straight_neutral_capture(-1);
 puts("PASS: straight release waits for both wheels and pitch for 200 ms, captures position once, and keeps the applied reference continuous");

 /* Startup NOT_READY is not a repeated new activation and cannot drag the
  * neutral parking goal along with prescribed, uncommanded wheel motion. */
 configure(1);pose(12);active_step();
 float goal=g_balance.parking_target_m;
 velocity(.10f);
 for(unsigned n=0;n<160;++n) {
  active_step();fixed_goal(goal);
  assert(g_robot_control.startup_phase==ROBOT_STARTUP_PREPARE);
  assert(g_robot_motion.command.status!=ROBOT_MOTION_TARGET_READY);
  assert(g_balance.reference[3]==0 && g_balance.position_locked);
 }
 assert(g_balance.parking_error_m>.07f);
 disarm();
 puts("PASS: startup keeps its original goal through NOT_READY while uncommanded feedback moves");

 /* Stop while a direction is pending. A new session must start from zero,
  * without a stale reference, pending reversal, dwell or parking origin. */
 cruise(1);motion_sticks.forward=-1;velocity(.2f);active_step();
 assert(g_balance.motion_braking);disarm();
 configure(0);arm();assert(g_balance.reference[3]==0);
 for(unsigned kind=0;kind<2;++kind) {
  cruise(kind ? -1 : 1);motion_sticks.forward=kind ? 1 : -1;velocity(.2f);active_step();
  if(kind==0)motors[JOINT_LF_CAN_ID-1].online=0;
  else imu_ok=0;
  step();stopped();assert(g_robot_control.last_fault.reason==ROBOT_FAULT_FEEDBACK);
  if(kind==0)motors[JOINT_LF_CAN_ID-1].online=1;
  else imu_ok=1;
 }
 cruise(1);g_balance_motion_reference.enable=2;step();stopped();
 assert(g_robot_control.last_fault.reason==ROBOT_FAULT_PARAMETERS);
 g_balance_motion_reference.enable=1;
 puts("PASS: CH5 OFF, motor/IMU loss and invalid governor settings keep STOP and clear pending motion");

 sbus_frame_after_observer_tick();
 puts("PASS: a fresh SBUS frame arriving after the observer snapshot does not revoke drive permission");
 permissions();
 puts("PASS: invalid, uncalibrated, disabled and nonfinite motion sources clear velocity immediately and retain the parking goal");
 puts("LIMIT: prescribed feedback checks task behavior, not physical stopping or grounded stability");
}
'''


def main():
    with tempfile.TemporaryDirectory(prefix="native_motion_governor_") as folder:
        work = Path(folder)
        (work / "runtime.h").write_text(strings["runtime"], encoding="utf-8")
        for name in ("main.h", "FreeRTOS.h", "task.h", "bsp_fdcan.h"):
            (work / name).write_text('#include "runtime.h"\n', encoding="utf-8")
        (work / "test.c").write_text(prefix + fixture, encoding="utf-8")
        command = [
            "gcc", "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-DROBOT_NATIVE_LQR=1", "-DROBOT_LEGS_ONLY_CALIBRATION=0", "-DMOTOR_COMMAND_TX_ENABLED=1",
            "-I", str(work),
        ]
        for folder in (
            "App/Tasks/Inc", "App/Services/Inc", "App/Protocol/Inc",
            "Control/WheelLeg/Inc", "tests/support/wheel_leg/Inc",
        ):
            command += ["-I", str(ROOT / folder)]
        sources = [
            "App/Protocol/Src/robot_motion_command.c", "App/Tasks/Src/wheel_leg_task.c","App/Tasks/Src/wheel_leg_actuator.c","App/Tasks/Src/wheel_leg_balance.c","App/Tasks/Src/wheel_leg_dual_hold.c","App/Tasks/Src/wheel_leg_bench.c",
            "App/Tasks/Src/wheel_leg_observer.c", "App/Services/Src/motor_command.c",
            "tests/support/wheel_leg/Src/wheel_leg_control.c", "Control/WheelLeg/Src/lqr_k.c",
            "Control/WheelLeg/Src/leg_pos.c", "tests/support/wheel_leg/Src/leg_trajectory.c",
        ]
        executable = work / "test.exe"
        subprocess.run(
            command + [str(work / "test.c"), *[str(ROOT / source) for source in sources],
                       "-lm", "-o", str(executable)],
            check=True,
        )
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
