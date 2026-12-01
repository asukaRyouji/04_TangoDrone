/*
 * Copyright (C) Kirk Scheper <kirkscheper@gmail.com>
 *
 * This file is part of paparazzi
 *
 */
/**
 * @file "modules/visual_servoing/visual_servoing.c"
 * @author Chenyao Wang
 * This module is used for the thesis project: 04_TangoDrone
 */

#include <math.h>
#include <stdint.h>
#include <string.h>
#include "math/pprz_stat.h"
#include "math/pprz_algebra_float.h"
#include "modules/visual_servoing/visual_servoing.h"
#include "autopilot.h"
#include "firmwares/rotorcraft/guidance/guidance_h.h"
#include "firmwares/rotorcraft/guidance/guidance_v.h"
#include "firmwares/rotorcraft/stabilization.h"
#include "firmwares/rotorcraft/stabilization/stabilization_attitude.h"
#include "firmwares/rotorcraft/stabilization/stabilization_indi_simple.h"
#include "generated/airframe.h"
#include "vs_distance_observer.h"
#include "modules/computer_vision/cv_detect_color_object.h"
#ifdef VS_SIM_NO_EXT_POSE
#include "mcu_periph/sim_clock_bridge.h"
#endif
#if VS_COMMAND_TRACE
#include "modules/loggers/logger_file.h"
#endif
#include "state.h"
#include "mcu_periph/sys_time.h"
#ifndef VS_SIM_NO_EXT_POSE
#include "modules/ins/ins_ext_pose.h"
#endif
#include "modules/core/abi.h"
#include "modules/datalink/telemetry.h"
#include <stdio.h>
#include <time.h>

/* NPS uses ins_nps simulated vehicle state, not the OptiTrack ins_ext_pose EKF.
 * This bypass is deliberately enabled ONLY in the nps airframe target.
 * The real Bebop retains BOTH real external-pose readiness/freshness checks.
 */
static bool visual_servoing_pose_available(void)
{
#ifdef VS_SIM_NO_EXT_POSE
  return true;
#else
  return ins_ext_pose_is_ready() && ins_ext_pose_is_fresh();
#endif
}


#define ORANGE_AVOIDER_VERBOSE TRUE

#define PRINT(string,...) fprintf(stderr, "[orange_avoider_guided->%s()] " string,__FUNCTION__ , ##__VA_ARGS__)
#if ORANGE_AVOIDER_VERBOSE
#define VERBOSE_PRINT PRINT
#else
#define VERBOSE_PRINT(...)
#endif

#ifndef VS_NOM_THROTTLE
#define VS_NOM_THROTTLE 0.666
#endif

#ifndef VS_SET_POINT
#define VS_SET_POINT 0.0
#endif

#ifndef VS_OL_X_PGAIN
#define VS_OL_X_PGAIN 3
#endif

#ifndef VS_OL_X_IGAIN
#define VS_OL_X_IGAIN 0.015
#endif

#ifndef VS_OL_Y_OA_GAIN
#define VS_OL_Y_OA_GAIN 0.0
#endif

#ifndef VS_OL_Z_PGAIN
#define VS_OL_Z_PGAIN 10.0
#endif

#ifndef VS_OL_Z_DGAIN
#define VS_OL_Z_DGAIN 0.0100
#endif

#ifndef VS_OL_Z_PFF
#define VS_OL_Z_PFF 10.0
#endif

#ifndef VS_OL_Z_SP
#define VS_OL_Z_SP 1.0
#endif

#ifndef VS_OL_X_VEL_PGAIN
#define VS_OL_X_VEL_PGAIN 10.00
#endif

// Should be slightly higher than the desired Vx (e.g. 0.0225 voor 0.02, 0.0440 voor 0.04)
#ifndef VS_OL_X_VEL_SP
#define VS_OL_X_VEL_SP 0.0
#endif

#ifndef VS_LP_CONST
#define VS_LP_CONST 12
#endif

#ifndef VS_THETA_OFFSET
#define VS_THETA_OFFSET 0.0
#endif

#ifndef VS_SWITCH_MAGNITUDE
#define VS_SWITCH_MAGNITUDE 1.2
#endif

#ifndef VS_SWITCH_DECAY
#define VS_SWITCH_DECAY 1.0
#endif

#ifndef VS_MANUAL_SWITCHING
#define VS_MANUAL_SWITCHING 0
#endif

#ifndef VS_APPROACH_MODE
#define VS_APPROACH_MODE 3
#endif

#ifndef VS_ABLATION_MODE
#define VS_ABLATION_MODE 0
#endif

#ifndef VS_NEW_SET_POINT
#define VS_NEW_SET_POINT 0.3
#endif

#ifndef VS_CC_THRESHOLD
#define VS_CC_THRESHOLD 35
#endif

#ifndef VS_POSE_LOSS_ABORT_TIME
#define VS_POSE_LOSS_ABORT_TIME 0.30f
#endif

/*
 * ==============================================================
 * Forward-position hold
 * ==============================================================
 */

/*
 * Physical-unit gains:
 *
 *   acceleration =
 *       FWD_KP * position_error
 *     - FWD_KD * forward_velocity
 *
 * Position is in metres, velocity in m/s and output in m/s^2.
 */
#ifndef VS_FIXED_PITCH_TRIM_DEG
#define VS_FIXED_PITCH_TRIM_DEG (-1.95f)
#endif

#ifndef VS_PITCH_TRIM_FROM_NAV
#define VS_PITCH_TRIM_FROM_NAV 0
#endif

/* Fallback for direct MODULE entry without a settled NAV estimate. */
#ifndef VS_PITCH_TRIM_FALLBACK_DEG
#define VS_PITCH_TRIM_FALLBACK_DEG VS_FIXED_PITCH_TRIM_DEG
#endif

#define VS_PITCH_TRIM_AVG_TIME_US 300000U
#define VS_PITCH_TRIM_MIN_SAMPLES 20U
#define VS_PITCH_TRIM_ABS_MAX_DEG 3.0f
#define VS_PITCH_TRIM_MAX_SAMPLE_GAP_US 50000U
#define VS_PITCH_TRIM_CAPACITY 512U

/*
 * ==============================================================
 * Roll-trim estimation during VS_SETTLE
 * ==============================================================
 */

/*
 * Fallback roll trim.
 *
 * This is used only if MODULE is entered without a valid
 * pre-entry NAV roll-trim average.
 *
 * Normal VS_SETTLE -> MODULE activation should use the measured
 * average instead.
 */
#ifndef VS_ROLL_TRIM_FALLBACK_DEG

/*
 * Backward compatibility:
 *
 * If your current airframe still defines VS_FIXED_ROLL_TRIM_DEG,
 * use that value as the fallback so the airframe XML does not have
 * to be changed immediately.
 */
#ifdef VS_FIXED_ROLL_TRIM_DEG
#define VS_ROLL_TRIM_FALLBACK_DEG VS_FIXED_ROLL_TRIM_DEG
#else
#define VS_ROLL_TRIM_FALLBACK_DEG (-0.80f)
#endif

#endif


/*
 * Minimum duration of the uninterrupted roll-trim averaging interval.
 */
#ifndef VS_ROLL_TRIM_AVG_TIME
#define VS_ROLL_TRIM_AVG_TIME 0.30f
#endif


/*
 * Also require a minimum number of valid samples.
 */
#ifndef VS_ROLL_TRIM_MIN_SAMPLES
#define VS_ROLL_TRIM_MIN_SAMPLES 20U
#endif


/*
 * Reject / clamp implausibly large NAV trim samples.
 */
#ifndef VS_ROLL_TRIM_ABS_MAX_DEG
#define VS_ROLL_TRIM_ABS_MAX_DEG 3.0f
#endif

#ifndef VS_FWD_KP
#define VS_FWD_KP 0.80f
#endif

#ifndef VS_FWD_KD
#define VS_FWD_KD 2.00f
#endif

/*
 * Forward integral gain.
 *
 * The integral state has units m*s. Multiplying it by a gain with
 * units 1/s^3 produces an acceleration contribution in m/s^2.
 *
 * Start conservatively. This term should adapt trim mismatch
 * slowly, not replace the P and D controller.
 */
#ifndef VS_FWD_KI
#define VS_FWD_KI 0.03f
#endif

/*
 * Maximum magnitude of the integral acceleration contribution.
 *
 * 0.20 m/s^2 corresponds to approximately:
 *
 *   atan(0.20 / 9.81) = 1.17 degrees
 *
 * This is sufficient to correct a meaningful trim error while
 * preventing the integrator from commanding a large pitch bias.
 */
#ifndef VS_FWD_I_MAX_ACCEL
#define VS_FWD_I_MAX_ACCEL 0.08f
#endif

/*
 * Conservative first-flight acceleration limit.
 *
 * 0.40 m/s^2 corresponds to approximately 2.3 degrees of
 * pitch when divided by gravity.
 */
#ifndef VS_FWD_MAX_ACCEL
#define VS_FWD_MAX_ACCEL 0.40f
#endif


/*
 * ==============================================================
 * Lateral optic-flow control
 * ==============================================================
 */

#ifndef VS_OL_Y_OF_GAIN
#define VS_OL_Y_OF_GAIN 5.80f
#endif

#ifndef VS_OL_Y_YAW_GAIN
#define VS_OL_Y_YAW_GAIN 5.80f
#endif

/* Lateral image-position gain [m/s^2 per pixel] and correction limit [m/s^2]. */
#ifndef VS_LAT_IMAGE_POS_KP
#define VS_LAT_IMAGE_POS_KP 0.0f
#endif

#ifndef VS_LAT_IMAGE_POS_MAX_ACCEL
#define VS_LAT_IMAGE_POS_MAX_ACCEL 0.1712f
#endif

#define VS_LAT_IMAGE_POS_REF_WINDOW_US 300000U
#define VS_LAT_IMAGE_POS_REF_MIN_SAMPLES 3U
#define VS_LAT_IMAGE_POS_REF_MAX_SAMPLES 96U

/* Common acceleration limit for lateral feedback and active excitation. */
#ifndef VS_LAT_MAX_ACCEL
#define VS_LAT_MAX_ACCEL 10.00f
#endif

#ifndef VS_LAT_ACCEL_SLEW
#define VS_LAT_ACCEL_SLEW 15.00f
#endif

#ifndef VS_MAX_ROLL_DEG
#define VS_MAX_ROLL_DEG 45.0f
#endif

/*
 * Preserve the scaling used in the earlier experiments.
 */
#ifndef VS_OF_SCALE
#define VS_OF_SCALE 0.0044f
#endif

/*
 * Lateral velocity damping used only when optic flow is not
 * ready. This is not a lateral position controller.
 */
#ifndef VS_LAT_FALLBACK_KD
#define VS_LAT_FALLBACK_KD 1.20f
#endif

/* Forward slew remains unchanged; lateral slew is separate for OF + H1. */
#ifndef VS_FWD_ACCEL_SLEW
#define VS_FWD_ACCEL_SLEW 1.00f
#endif

#ifndef VS_USE_OF_LATERAL_CONTROL
#define VS_USE_OF_LATERAL_CONTROL TRUE
#endif

/* ONE compile-time oscillator switch: H1+H2 ON/OFF together.
 * Keep exploratory settings OFF the real aircraft. */
#ifndef VS_SELF_OSC
#define VS_SELF_OSC FALSE
#endif

#ifndef VS_SELF_OSC_FREQ_HZ
#define VS_SELF_OSC_FREQ_HZ 0.80f
#endif
/* Peak additional lateral acceleration, NOT displacement amplitude [m/s^2]. */
#ifndef VS_SELF_OSC_AMPLITUDE
#define VS_SELF_OSC_AMPLITUDE 0.56f
#endif
/* Additional second acceleration harmonic at exactly 2*f_H1 [m/s^2].
 * Set this amplitude to 0.0f for a matched H1-only comparison.
 * The P3 medoid specifies AH2=0.608 but no H2-vs-H1 phase; phase=0
 * below is an explicit TEST assumption, not a fitted biological phase.
 */
#ifndef VS_SELF_OSC_H2_AMPLITUDE
#define VS_SELF_OSC_H2_AMPLITUDE 0.0f
#endif
#ifndef VS_SELF_OSC_H2_PHASE_RAD
#define VS_SELF_OSC_H2_PHASE_RAD 0.0f
#endif



/*
 * ==============================================================
 * Vision validity
 * ==============================================================
 */

#ifndef VS_VISION_MIN_DT
#define VS_VISION_MIN_DT 0.005f
#endif

#ifndef VS_VISION_MAX_DT
#define VS_VISION_MAX_DT 0.25f
#endif

#ifndef VS_VISION_TIMEOUT
#define VS_VISION_TIMEOUT 0.15f
#endif

#ifndef VS_VISION_MIN_STREAK
#define VS_VISION_MIN_STREAK 5
#endif

/*
 * ==============================================================
 * Three-state centroid -> optic-flow Kalman filter
 * ==============================================================
 *
 * State:
 *
 *   x = [ centroid_y ; OF_y ; OFD_y ]
 *
 * Measurement:
 *
 *   z = centroid_y
 *
 * The model is constant image acceleration with white jerk process
 * noise. These parameters are the plain-KF3 values selected from the
 * 12-flight offline comparison. No innovation clipping/gating is used.
 */
#ifndef VS_KF3_SIGMA_C_PX
#define VS_KF3_SIGMA_C_PX 2.0f
#endif

#ifndef VS_KF3_SIGMA_JERK_PX_S3
#define VS_KF3_SIGMA_JERK_PX_S3 3500.0f
#endif

#ifndef VS_KF3_INITIAL_OF_STD_PX_S
#define VS_KF3_INITIAL_OF_STD_PX_S 300.0f
#endif

#ifndef VS_KF3_INITIAL_OFD_STD_PX_S2
#define VS_KF3_INITIAL_OFD_STD_PX_S2 1200.0f
#endif

/*
 * During VS_SETTLE, run the visual estimator in shadow mode for two
 * seconds before allowing the NAV -> MODULE handover.
 */
#ifndef VS_KF3_WARMUP_TIME
#define VS_KF3_WARMUP_TIME 2.0f
#endif

/* Sanity guard: two seconds at ~29.5 Hz normally gives ~59 frames. */
#ifndef VS_KF3_WARMUP_MIN_FRAMES
#define VS_KF3_WARMUP_MIN_FRAMES 40U
#endif


/*
 * ==============================================================
 * First-flight attitude limits
 * ==============================================================
 */

#ifndef VS_MAX_PITCH_DEG
#define VS_MAX_PITCH_DEG 4.0f
#endif

/*
 * ==============================================================
 * Settle-before-activation parameters
 * ==============================================================
 */

/*
 * Maximum absolute forward speed permitted before activation.
 *
 * 0.015 m/s = 1.5 cm/s.
 */
#ifndef VS_SETTLE_FWD_SPEED_MAX
#define VS_SETTLE_FWD_SPEED_MAX 0.015f
#endif

/*
 * Maximum absolute rightward speed permitted before activation.
 *
 * Slightly less strict because the current no-target controller
 * does not hold an absolute lateral position.
 */
#ifndef VS_SETTLE_RIGHT_SPEED_MAX
#define VS_SETTLE_RIGHT_SPEED_MAX 0.025f
#endif

/*
 * Maximum absolute raw rightward speed permitted before activation.
 *
 * Slightly less strict because the current no-target controller
 * does not hold an absolute lateral position.
 */
#ifndef VS_SETTLE_RAW_RIGHT_SPEED_MAX
#define VS_SETTLE_RAW_RIGHT_SPEED_MAX 0.020f
#endif


/*
 * Maximum absolute vertical speed permitted before activation.
 */
#ifndef VS_SETTLE_VERTICAL_SPEED_MAX
#define VS_SETTLE_VERTICAL_SPEED_MAX 0.030f
#endif

/*
 * All three conditions must remain continuously valid for this
 * duration. Any violation resets the timer to zero.
 */
#ifndef VS_SETTLE_DWELL_TIME
#define VS_SETTLE_DWELL_TIME 0.20f
#endif

#ifndef VS_SETTLE_FILTER_CUTOFF
#define VS_SETTLE_FILTER_CUTOFF 2.0f
#endif

/*
 * Maximum horizontal distance from the NAV/INIT2 position
 * permitted before visual-servo activation.
 *
 * 0.050 m = 5 cm.
 */
#ifndef VS_SETTLE_HORIZONTAL_POS_MAX
#define VS_SETTLE_HORIZONTAL_POS_MAX 0.050f
#endif

#ifndef VS_SETTLE_RIGHT_POS_MAX
#define VS_SETTLE_RIGHT_POS_MAX 0.020f
#endif

/*
 * Maximum vertical distance from the active guidance_v height
 * setpoint permitted before visual-servo activation.
 *
 * 0.050 m = 5 cm.
 */
#ifndef VS_SETTLE_VERTICAL_POS_MAX
#define VS_SETTLE_VERTICAL_POS_MAX 0.050f
#endif

// define and initialise global variables
float fps = 0;
float end_time = 0;
float m_dt;
float pitch_sp = 0;
float roll_sp = 0;
float thrust_set = 0;
float true_distance = 0;
int8_t set_point_count = 0;
bool landing = FALSE;
bool switching = FALSE;
float switch_time_start = 0.0;
float switch_time_end = 0.0;
float start_color_count = 0;
float switch_distance = 10;
// To begin the first PID phase for Ablation experiments
bool reset_switch_time_end_bool = FALSE;
bool first_interation = FALSE;

float vs_enable_time = 0.0f;

int switch_count = 0;
float divsp_list[4] = {0.037963f, 0.105616f, 0.174661f, 0.523801f};

/*
 * Internal state for the 3-state centroid/OF/OFD Kalman filter.
 *
 * Existing public/logged fields are retained for compatibility:
 *   kf_x1 / kf_x1_pred -> OF / predicted OF
 *   kf_x2 / kf_x2_pred -> OFD / predicted OFD
 *   kf_p11..p22        -> OF/OFD covariance sub-block
 *
 * The complete state/covariance is mirrored into VisualServoing
 * diagnostic fields, while this compact internal matrix is used for
 * the actual KF arithmetic.
 */
static float kf3_centroid = 0.0f;
static float kf3_centroid_pred = 0.0f;
static float kf3_p[3][3] = {{0.0f}};

// Setup the message for the logger
static void send_vs_attitude(struct transport_tx *trans, struct link_device *dev)
{
  struct FloatEulers *attitude = stateGetNedToBodyEulers_f();
  pprz_msg_send_VISUAL_SERVOING(trans, dev, AC_ID,
                                &(attitude->theta),
                                &(attitude->phi),
                                &visual_servoing.divergence,
                                &visual_servoing.true_divergence,
                                &fps,
                                &visual_servoing.box_centroid_x,
                                &visual_servoing.box_centroid_y,
                                &visual_servoing.distance_est,
                                &true_distance,
                                &visual_servoing.color_count,
                                &(stateGetAccelNed_f()->x),
                                &visual_servoing.divergence_sp,
                                &visual_servoing.div_err_sum,
                                &visual_servoing.mu_x,
                                &visual_servoing.p_output,
                                &visual_servoing.i_output,
                                &visual_servoing.pid_on,
                                &visual_servoing.of_y,
                                &visual_servoing.of_y_d);
}

// This call back will be used to receive the color count and centroid from the orange detector
#ifndef ORANGE_AVOIDER_VISUAL_DETECTION_ID
#error This module requires two color filters, as such you have to define ORANGE_AVOIDER_VISUAL_DETECTION_ID to the orange filter
#error Please define ORANGE_AVOIDER_VISUAL_DETECTION_ID to be COLOR_OBJECT_DETECTION1_ID or COLOR_OBJECT_DETECTION2_ID in your airframe
#endif
/* Wrap-aware system epoch and a short native-rate gyro/command history. */
static bool vs_clock_initialized, vs_source_initialized, vs_was_module;
static uint32_t vs_clock_last, vs_source_last;
static double vs_clock_seconds;
struct VsContext { double t, yaw, K, command; };
static struct VsContext vs_context[1024];
static unsigned vs_context_head, vs_context_count;

double visual_servoing_time_s(uint32_t stamp_us)
{
#ifdef VS_SIM_NO_EXT_POSE
  /* Even the legacy-clock comparison logs estimator time in Gazebo SI seconds. */
  if (sim_clock_bridge.ready) {
    const uint32_t pair_us=(uint32_t)(uint64_t)llround(sim_clock_bridge.system_s*1.e6);
    return sim_clock_bridge.gazebo_s+
      (int32_t)(stamp_us-pair_us)*1.e-6/sim_clock_bridge.system_per_gazebo;
  }
#endif
  if (!vs_clock_initialized) {
    vs_clock_initialized=true; vs_clock_last=stamp_us; vs_clock_seconds=stamp_us*1.e-6;
  } else {
    const int32_t d=(int32_t)(stamp_us-vs_clock_last);
    if (d>0) { vs_clock_seconds+=d*1.e-6; vs_clock_last=stamp_us; }
  }
  return vs_clock_seconds+(int32_t)(stamp_us-vs_clock_last)*1.e-6;
}
static void vs_context_add(double t)
{
  const struct VsContext c={t,stateGetBodyRates_f()->r,visual_servoing.ol_y_OF_gain,
    visual_servoing.applied_command_valid ? visual_servoing.mu_y_control : 0};
  if (vs_context_count && vs_context[(vs_context_head+1023)%1024].t==t) {
    vs_context[(vs_context_head+1023)%1024]=c; return;
  }
  vs_context[vs_context_head]=c; vs_context_head=(vs_context_head+1)%1024;
  if (vs_context_count<1024) { vs_context_count++; }
}
static bool vs_context_at(double t,struct VsContext *out)
{
  if (vs_context_count<2) { return false; }
  const unsigned first=(vs_context_head+1024-vs_context_count)%1024;
  struct VsContext a=vs_context[first];
  if (t<a.t) { return false; }
  for (unsigned i=1;i<vs_context_count;i++) {
    const struct VsContext b=vs_context[(first+i)%1024];
    if (t<=b.t && b.t>a.t) {
      const double f=(t-a.t)/(b.t-a.t);
      *out=(struct VsContext){t,a.yaw+f*(b.yaw-a.yaw),a.K+f*(b.K-a.K),
                             a.command+f*(b.command-a.command)};
      return true;
    }
    a=b;
  }
  return false;
}
static void vs_range_frame(uint32_t now_us)
{
  const double now=visual_servoing_time_s(now_us);
  const double capture=visual_servoing_time_s(visual_servoing.vision_stamp_us);
  struct VsContext gyro, command;
  if (!vs_context_at(capture,&gyro) ||
      !vs_context_at(capture-VS_OBS_NORMALIZATION_DELAY_S,&command)) { return; }
  visual_servoing.observer_yaw_at_capture=gyro.yaw;
  const double F=VS_OBS_OF_GAIN*(-visual_servoing.of_scale*visual_servoing.of_y+gyro.yaw);
  vs_dobs_frame(&vs_distance_observer,capture,now,visual_servoing.color_count,F,
                 command.K,command.command);
  visual_servoing.divergence=vs_distance_observer.oe_output;
}

static abi_event color_detection_ev;

static void color_detection_cb(uint8_t __attribute__((unused)) sender_id, uint32_t stamp, int16_t pixel_x, int16_t pixel_y,
    int16_t __attribute__((unused)) pixel_width, int16_t __attribute__((unused)) pixel_height,
    int32_t quality, int16_t __attribute__((unused)) extra)
{
  const int32_t delta=(int32_t)(stamp-vs_source_last);
  if (vs_source_initialized && delta<=0) {
    if (!delta) { visual_servoing.vision_duplicate_count++; }
    else { visual_servoing.vision_backward_count++; }
    return;
  }
  vs_source_last=stamp; vs_source_initialized=true;
  visual_servoing.vision_capture_raw_us=stamp;
#ifdef VS_SIM_NO_EXT_POSE
  visual_servoing.vision_stamp_us=sim_clock_capture_to_sys_us(stamp);
#else
  /* The AP detector publishes the Bebop frame-ready stamp in AP system time. */
  visual_servoing.vision_stamp_us=stamp;
#endif
  visual_servoing.vision_receive_us=get_sys_time_usec();

  visual_servoing.color_count = (float)quality;

  visual_servoing.box_centroid_x = (float)pixel_x;

  visual_servoing.box_centroid_y = (float)pixel_y;

  /*
   * Increment last so the observer sees a complete new sample.
   */
  visual_servoing.vision_sequence++;
}

// struct containing most relevant parameters
struct VisualServoing visual_servoing;

struct VsImagePositionSample {
  uint32_t capture_us;
  float centroid_px;
};

struct VsImagePositionReference {
  struct VsImagePositionSample samples[VS_LAT_IMAGE_POS_REF_MAX_SAMPLES];
  uint8_t sample_count;
  uint8_t next_sample;
  float setpoint_px;
  bool valid;
};

static struct VsImagePositionReference lateral_image_reference;

#ifndef VS_SIM_NO_EXT_POSE
#define VS_NAV_REPLAY_WINDOW_S 0.30
#define VS_NAV_REPLAY_CAPACITY 256U

struct VsNavReplaySample {
  double time_s;
  float requested_roll_accel;
  float right_velocity;
};

static struct {
  struct VsNavReplaySample samples[VS_NAV_REPLAY_CAPACITY];
  unsigned next;
  unsigned count;
} nav_replay;

static void visual_servoing_record_nav_sample(uint32_t now_us, float requested_roll)
{
  const struct VsNavReplaySample sample = {
    .time_s = visual_servoing_time_s(now_us),
    .requested_roll_accel = 9.81f * tanf(requested_roll),
    .right_velocity = visual_servoing.settle_right_velocity,
  };
  if (!isfinite(sample.time_s) || !isfinite(sample.requested_roll_accel) ||
      !isfinite(sample.right_velocity)) {
    nav_replay.count = 0U;
    return;
  }

  if (nav_replay.count) {
    const unsigned last = (nav_replay.next + VS_NAV_REPLAY_CAPACITY - 1U) % VS_NAV_REPLAY_CAPACITY;
    const double dt = sample.time_s - nav_replay.samples[last].time_s;
    if (dt == 0.0) {
      nav_replay.samples[last] = sample;
      return;
    }
    if (dt < 0.0 || dt > VS_MODEL_COMMAND_MAX_GAP_S) {
      nav_replay.count = 0U;
    }
  }

  nav_replay.samples[nav_replay.next] = sample;
  nav_replay.next = (nav_replay.next + 1U) % VS_NAV_REPLAY_CAPACITY;
  if (nav_replay.count < VS_NAV_REPLAY_CAPACITY) {
    nav_replay.count++;
  }
}

static void visual_servoing_replay_nav_model(double entry_s)
{
  struct VsModel *model = &vs_distance_observer.model;
  const float trim_accel = visual_servoing.mu_y_trim;
  if (!model->ready || nav_replay.count < 2U || !isfinite(trim_accel)) {
    return;
  }

  unsigned count = nav_replay.count;
  unsigned first = (nav_replay.next + VS_NAV_REPLAY_CAPACITY - count) % VS_NAV_REPLAY_CAPACITY;
  const unsigned last = (nav_replay.next + VS_NAV_REPLAY_CAPACITY - 1U) % VS_NAV_REPLAY_CAPACITY;
  const double age = entry_s - nav_replay.samples[last].time_s;
  if (!(age >= 0.0 && age <= VS_MODEL_COMMAND_MAX_GAP_S)) {
    return;
  }

  while (count > 1U && nav_replay.samples[first].time_s < entry_s - VS_NAV_REPLAY_WINDOW_S) {
    first = (first + 1U) % VS_NAV_REPLAY_CAPACITY;
    count--;
  }

  const double first_query_s = entry_s - VS_OBS_ACCEL_ALIGNMENT_S - VS_MODEL_DELAY_S;
  if (count < 2U || nav_replay.samples[first].time_s > first_query_s) {
    return;
  }

  /*
   * Recording has already checked timestamps and continuity. Rebuild the
   * model from the earliest retained measured velocity, using the flight
   * trim as the common acceleration reference on both sides of entry.
   */
  const double warm_start_s = model->warm_start_s;
  const double warm_elapsed_s = model->warm_elapsed_s;
  const uint32_t sequence = model->sequence;
  model->seeded = false;
  model->ready = false;
  model->head = model->count = 0U;
  for (unsigned i = 0; i < count; i++) {
    const struct VsNavReplaySample *sample =
      &nav_replay.samples[(first + i) % VS_NAV_REPLAY_CAPACITY];
    vs_model_command_with_velocity(model, sample->time_s,
      sample->requested_roll_accel - trim_accel, sample->right_velocity, true);
  }

  /* NAV already completed the readiness interval with valid inputs. */
  model->warm_start_s = warm_start_s;
  model->warm_elapsed_s = warm_elapsed_s;
  model->sequence = sequence;
  model->ready = model->seeded && model->count == count;
}
#endif

void visual_servoing_module_init(void);

void visual_servoing_module_run(bool in_flight);

static void update_errors(float box_x_err, float box_y_err, float div_err, float dt);

#if 0
static void final_land_in_box(float start_time);
#endif

static float divergence_step(float switch_time, float magnitude);

static float reset_switch_time_end(float switch_time_end);

static void visual_servoing_kf_init(float centroid_meas);

static void visual_servoing_kf_update(float centroid_meas, float dt);

static void visual_servoing_kf_warmup_reset(void);

static void visual_servoing_kf_warmup_note_valid_frame(uint32_t now_us);

/*
 * ==============================================================
 * NAV-derived roll-trim estimator
 * ==============================================================
 */

/*
 * Project the NAV integral into body roll for the pre-roll model
 * and the simulation trim estimator.
 */
static bool visual_servoing_get_nav_roll_integral(float *roll_integral_out);


/*
 * Clear all state belonging to the current uninterrupted
 * roll-trim averaging interval.
 */
static void visual_servoing_reset_roll_trim_average(void);


/*
 * Add the current NAV-derived roll-trim sample to the running
 * average while the lateral roll-trim condition remains valid.
 */
static void visual_servoing_update_roll_trim_average(uint32_t now_us);

struct VsPitchTrimSample {
  uint32_t time_us;
  float pitch;
};

static struct {
  struct VsPitchTrimSample samples[VS_PITCH_TRIM_CAPACITY];
  unsigned first;
  unsigned count;
  float sum;
  float average;
  bool valid;
} nav_pitch_trim;

static void visual_servoing_reset_pitch_trim_average(void)
{
  nav_pitch_trim.first = 0U;
  nav_pitch_trim.count = 0U;
  nav_pitch_trim.sum = 0.0f;
  nav_pitch_trim.valid = false;
}

static void visual_servoing_drop_oldest_pitch_trim_sample(void)
{
  nav_pitch_trim.sum -= nav_pitch_trim.samples[nav_pitch_trim.first].pitch;
  nav_pitch_trim.first = (nav_pitch_trim.first + 1U) % VS_PITCH_TRIM_CAPACITY;
  nav_pitch_trim.count--;
}

static void visual_servoing_update_pitch_trim_average(uint32_t now_us)
{
  /* Full body-axis NAV pitch request sent to the attitude controller. */
  float sample = ANGLE_FLOAT_OF_BFP(stab_att_sp_euler.theta);
  if (!isfinite(sample)) {
    visual_servoing_reset_pitch_trim_average();
    return;
  }

  if (nav_pitch_trim.count > 0U) {
    const unsigned last = (nav_pitch_trim.first + nav_pitch_trim.count - 1U) % VS_PITCH_TRIM_CAPACITY;
    const uint32_t gap_us = now_us - nav_pitch_trim.samples[last].time_us;
    if (gap_us == 0U) {
      return;
    }
    if (gap_us > VS_PITCH_TRIM_MAX_SAMPLE_GAP_US) {
      visual_servoing_reset_pitch_trim_average();
    }
  }

  if (nav_pitch_trim.count == VS_PITCH_TRIM_CAPACITY) {
    visual_servoing_drop_oldest_pitch_trim_sample();
  }
  BoundAbs(sample, RadOfDeg(VS_PITCH_TRIM_ABS_MAX_DEG));
  const unsigned next = (nav_pitch_trim.first + nav_pitch_trim.count) % VS_PITCH_TRIM_CAPACITY;
  nav_pitch_trim.samples[next] = (struct VsPitchTrimSample){ .time_us = now_us, .pitch = sample };
  nav_pitch_trim.sum += sample;
  nav_pitch_trim.count++;

  /* Keep one sample at or before the window start to verify coverage. */
  while (nav_pitch_trim.count > 1U &&
         now_us - nav_pitch_trim.samples[(nav_pitch_trim.first + 1U) % VS_PITCH_TRIM_CAPACITY].time_us
         >= VS_PITCH_TRIM_AVG_TIME_US) {
    visual_servoing_drop_oldest_pitch_trim_sample();
  }

  const struct VsPitchTrimSample *oldest = &nav_pitch_trim.samples[nav_pitch_trim.first];
  const uint32_t span_us = now_us - oldest->time_us;
  const bool oldest_outside_window = span_us > VS_PITCH_TRIM_AVG_TIME_US;
  const unsigned samples_in_window = nav_pitch_trim.count - oldest_outside_window;
  nav_pitch_trim.valid = span_us >= VS_PITCH_TRIM_AVG_TIME_US &&
                         samples_in_window >= VS_PITCH_TRIM_MIN_SAMPLES;
  if (nav_pitch_trim.valid) {
    const float sum_in_window = nav_pitch_trim.sum - (oldest_outside_window ? oldest->pitch : 0.0f);
    nav_pitch_trim.average = sum_in_window / (float)samples_in_window;
  }
}

/*
 * Capture forward-position, heading and hover-trim references
 * when visual-servoing mode is entered.
 */
static void visual_servoing_capture_reference(void);

/*
 * Evaluate the settle-before-activation gate while standard NAV
 * remains active.
 */
static void visual_servoing_update_activation(uint32_t now_us);

/*
 * Clear optic-flow states after startup, target loss,
 * invalid frame timing or external-pose loss.
 */
static void visual_servoing_reset_of_state(void);

/*
 * Process each VISUAL_DETECTION callback exactly once.
 */
static void visual_servoing_process_new_vision_sample(
    uint32_t now_us);

/*
 * Rate-limit changes in horizontal acceleration commands.
 */
static float visual_servoing_slew(float current, float target, float rate_limit, float dt);

/*
 * Initialisation function
 */
void visual_servoing_module_init(void)
{
  lateral_image_reference = (struct VsImagePositionReference){0};
  memset(&visual_servoing,0,sizeof(visual_servoing));
  vs_dobs_init(&vs_distance_observer);
  vs_clock_initialized=vs_source_initialized=vs_was_module=false;
  vs_context_head=vs_context_count=0;

  visual_servoing.dt = 0.065;
  visual_servoing.mu_x = 0;
  visual_servoing.mu_y = 0;
  visual_servoing.mu_z = 0;
  visual_servoing.nominal_throttle = VS_NOM_THROTTLE;
  visual_servoing.divergence_sp = VS_SET_POINT;
  visual_servoing.set_point = VS_SET_POINT;
  visual_servoing.divergence = 0;
  visual_servoing.true_divergence = 0;
  visual_servoing.raw_divergence = 0;
  visual_servoing.ol_x_pgain = VS_OL_X_PGAIN;
  visual_servoing.ol_x_igain = VS_OL_X_IGAIN;                     
  visual_servoing.ol_y_OF_gain = VS_OL_Y_OF_GAIN;
  visual_servoing.ol_y_YAW_gain = VS_OL_Y_YAW_GAIN;
  visual_servoing.ol_y_OA_gain = VS_OL_Y_OA_GAIN;    
  visual_servoing.ol_z_pgain = VS_OL_Z_PGAIN;                            
  visual_servoing.ol_z_dgain = VS_OL_Z_DGAIN;             
  visual_servoing.ol_z_pff = VS_OL_Z_PFF;
  visual_servoing.height_setpoint = VS_OL_Z_SP;
  visual_servoing.height_error = 0;
  visual_servoing.prev_height_error = 0;       
  visual_servoing.previous_box_x_err = 0;
  visual_servoing.box_x_err_sum = 0;
  visual_servoing.box_x_err_d = 0;
  visual_servoing.previous_box_y_err = 0;
  visual_servoing.box_y_err_sum = 0;
  visual_servoing.box_y_err_d = 0;
  visual_servoing.div_err = 0;
  visual_servoing.previous_div_err = 0;
  visual_servoing.div_err_sum = 0;
  visual_servoing.lp_const = VS_LP_CONST;
  visual_servoing.switch_magnitude = VS_SWITCH_MAGNITUDE;
  visual_servoing.switch_decay = VS_SWITCH_DECAY;
  visual_servoing.distance_est = VS_OBS_INITIAL_R_M;
  visual_servoing.theta_offset = VS_THETA_OFFSET;
  visual_servoing.manual_switching = VS_MANUAL_SWITCHING;
  visual_servoing.approach_mode = VS_APPROACH_MODE;
  visual_servoing.ablation_mode = VS_ABLATION_MODE;
  visual_servoing.new_set_point = VS_NEW_SET_POINT;
  visual_servoing.color_count_threshold = VS_CC_THRESHOLD;
  visual_servoing.pitch_sum = 0;
  visual_servoing.delta_pixels = 0;
  visual_servoing.color_count = 0;
  visual_servoing.p_output = 0;
  visual_servoing.i_output = 0;
  visual_servoing.pid_on = 2;
  visual_servoing.time_since_last = 0.0;
  visual_servoing.vel_x = 0;
  visual_servoing.vel_x_sp = VS_OL_X_VEL_SP;
  visual_servoing.Kp_vx = VS_OL_X_VEL_PGAIN;
  visual_servoing.mu_vx_ff = 0.0;
  visual_servoing.err_vx = 0.0;
  visual_servoing.raw_of_y = 0;
  visual_servoing.of_y = 0;
  visual_servoing.raw_of_y_d = 0;
  visual_servoing.of_y_d = 0;
  visual_servoing.prev_box_centroid_y = 0;
  visual_servoing.prev_of_y = 0;
  visual_servoing.prev_raw_of_y = 0;
  // 3-state centroid / optic-flow Kalman filter diagnostics
  visual_servoing.kf_x1 = 0.0f;
  visual_servoing.kf_x2 = 0.0f;
  visual_servoing.kf_x1_pred = 0.0f;
  visual_servoing.kf_x2_pred = 0.0f;

  visual_servoing.kf_centroid = 0.0f;
  visual_servoing.kf_centroid_pred = 0.0f;
  visual_servoing.kf_innov_centroid = 0.0f;

  visual_servoing.kf_p11 = VS_KF3_INITIAL_OF_STD_PX_S * VS_KF3_INITIAL_OF_STD_PX_S;
  visual_servoing.kf_p12 = 0.0f;
  visual_servoing.kf_p21 = 0.0f;
  visual_servoing.kf_p22 = VS_KF3_INITIAL_OFD_STD_PX_S2 * VS_KF3_INITIAL_OFD_STD_PX_S2;

  visual_servoing.kf_p00 = VS_KF3_SIGMA_C_PX * VS_KF3_SIGMA_C_PX;
  visual_servoing.kf_p01 = 0.0f;
  visual_servoing.kf_p02 = 0.0f;
  visual_servoing.kf_p10 = 0.0f;
  visual_servoing.kf_p20 = 0.0f;

  /* q11/q22 are updated each camera frame from the jerk model. */
  visual_servoing.kf_q11 = 0.0f;
  visual_servoing.kf_q22 = 0.0f;

  /* r11 now denotes centroid measurement variance [px^2]. */
  visual_servoing.kf_r11 = VS_KF3_SIGMA_C_PX * VS_KF3_SIGMA_C_PX;
  visual_servoing.kf_r22 = 0.0f;

  visual_servoing.kf_initialized = FALSE;
  visual_servoing.lp_of_b0 = 0.46515307f;
  visual_servoing.lp_of_b1 = 0.93030615f;
  visual_servoing.lp_of_b2 = 0.46515307f;
  visual_servoing.lp_of_a1 = 0.6202041028f;
  visual_servoing.lp_of_a2 = 0.240408205f;

  visual_servoing.yaw_vel = 0.0f;

  visual_servoing.pose_loss_start_us = 0U;
  visual_servoing.pose_loss_elapsed = 0.0f;
  visual_servoing.pose_loss_too_long = false;

  /*
  * Forward-position PID controller parameters.
  */

  visual_servoing.fwd_kp = VS_FWD_KP;

  visual_servoing.fwd_kd = VS_FWD_KD;

  visual_servoing.fwd_ki = VS_FWD_KI;

  visual_servoing.fwd_max_accel = VS_FWD_MAX_ACCEL;

  visual_servoing.fwd_i_max_accel = VS_FWD_I_MAX_ACCEL;

  /*
   * Lateral controller parameters.
   */
  visual_servoing.of_scale = VS_OF_SCALE;

  visual_servoing.lat_max_accel = VS_LAT_MAX_ACCEL;

  visual_servoing.lat_fallback_kd = VS_LAT_FALLBACK_KD;

  visual_servoing.accel_slew = VS_FWD_ACCEL_SLEW;
  visual_servoing.lat_accel_slew = VS_LAT_ACCEL_SLEW;

  /* Phase state only: ON/OFF, frequency and amplitude are VS_* macros. */
  visual_servoing.self_oscillation_phase = 0.0f;
  visual_servoing.mu_y_active = 0.0f;

  /*
   * Vision-validity parameters.
   */
  visual_servoing.vision_min_dt = VS_VISION_MIN_DT;

  visual_servoing.vision_max_dt = VS_VISION_MAX_DT;

  visual_servoing.vision_timeout = VS_VISION_TIMEOUT;

  visual_servoing.vision_min_streak = VS_VISION_MIN_STREAK;

  /*
   * Initial attitude limits.
   */
  visual_servoing.max_pitch_deg = VS_MAX_PITCH_DEG;

  visual_servoing.max_roll_deg = VS_MAX_ROLL_DEG;

  /*
   * Vision timestamp and sequence initialization.
   */
  visual_servoing.vision_stamp_us = 0;
  visual_servoing.vision_sequence = 0;
  visual_servoing.processed_vision_sequence = 0;
  visual_servoing.previous_vision_stamp_us = 0;
  visual_servoing.have_vision_stamp=false;
  visual_servoing.last_valid_vision_rx_us = 0;
  visual_servoing.last_control_time_us = 0;

  visual_servoing.vision_new_frame = false;
  visual_servoing.vision_valid = false;
  visual_servoing.have_previous_valid_target = false;
  visual_servoing.of_ready = false;
  visual_servoing.pose_ok = false;
  visual_servoing.using_of_control = false;
  visual_servoing.using_lateral_fallback = false;

  /*
   * Settle-before-activation configuration.
   */
  visual_servoing.settle_fwd_speed_max = VS_SETTLE_FWD_SPEED_MAX;

  visual_servoing.settle_right_speed_max = VS_SETTLE_RIGHT_SPEED_MAX;

  visual_servoing.settle_raw_right_speed_max = VS_SETTLE_RAW_RIGHT_SPEED_MAX;

  visual_servoing.settle_vertical_speed_max = VS_SETTLE_VERTICAL_SPEED_MAX;

  visual_servoing.settle_dwell_time = VS_SETTLE_DWELL_TIME;

  visual_servoing.settle_horizontal_pos_max = VS_SETTLE_HORIZONTAL_POS_MAX;

  visual_servoing.settle_vertical_pos_max = VS_SETTLE_VERTICAL_POS_MAX;

  visual_servoing.settle_right_pos_max = VS_SETTLE_RIGHT_POS_MAX;

  /*
   * Settle-before-activation state.
   */
  visual_servoing.activation_state = VS_ACTIVATION_IDLE;

  visual_servoing.activation_requested = false;

  visual_servoing.settle_condition = false;

  visual_servoing.settle_ready = false;

  visual_servoing.mode_switch_issued = false;

  visual_servoing.settle_condition_start_us = 0U;

  visual_servoing.settle_elapsed = 0.0f;

  visual_servoing.settle_forward_velocity = 0.0f;

  visual_servoing.settle_right_velocity = 0.0f;

  visual_servoing.settle_vertical_velocity = 0.0f;

  /*
   * Roll-trim estimator.
   *
   * No valid pre-entry NAV roll-bias estimate exists at module
   * initialization.
   */
  visual_servoing_reset_roll_trim_average();
  visual_servoing_reset_pitch_trim_average();

  /*
   * Position-gate state.
   */
  visual_servoing.settle_ref_n = 0.0f;
  visual_servoing.settle_ref_e = 0.0f;
  visual_servoing.settle_ref_height = 0.0f;

  visual_servoing.settle_horizontal_position_error = 0.0f;

  visual_servoing.settle_right_position_error = 0.0f;

  visual_servoing.settle_vertical_position_error = 0.0f;


  visual_servoing.settle_velocity_ok = false;

  visual_servoing.settle_position_ok = false;


  visual_servoing.settle_horizontal_position_ok = false;

  visual_servoing.settle_right_position_ok = false;

  visual_servoing.settle_vertical_position_ok = false;

  /*
   * Settle-velocity filter initialization.
   */
  visual_servoing.settle_forward_velocity_filtered = 0.0f;
  visual_servoing.settle_right_velocity_filtered = 0.0f;
  visual_servoing.settle_vertical_velocity_filtered = 0.0f;

  visual_servoing.settle_filter_last_time_us = 0U;
  visual_servoing.settle_filter_initialized = false;

  visual_servoing.vision_valid_streak = 0;
  visual_servoing.vision_dt = 0.0f;
  visual_servoing.vision_age = 1000.0f;
  visual_servoing.control_dt = 0.0f;

  visual_servoing.kf_warmup_start_us = 0U;
  visual_servoing.kf_warmup_valid_frames = 0U;
  visual_servoing.kf_warmup_elapsed = 0.0f;
  visual_servoing.kf_warmup_ready = false;

  /*
   * Reference-frame and controller diagnostics.
   */
  visual_servoing.heading_ref = 0.0f;

  visual_servoing.forward_axis_n = 1.0f;
  visual_servoing.forward_axis_e = 0.0f;

  visual_servoing.forward_position_ref = 0.0f;
  visual_servoing.forward_position = 0.0f;
  visual_servoing.forward_velocity = 0.0f;
  visual_servoing.forward_error = 0.0f;
  visual_servoing.right_velocity = 0.0f;

  visual_servoing.pitch_trim = 0.0f;
  visual_servoing.roll_trim = 0.0f;
  visual_servoing.mu_x_trim = 0.0f;
  visual_servoing.mu_y_trim = 0.0f;

  /*
  * Forward PID state and diagnostics.
  */
  visual_servoing.forward_error_integral = 0.0f;

  visual_servoing.forward_p_cmd = 0.0f;

  visual_servoing.forward_d_cmd = 0.0f;

  visual_servoing.forward_i_cmd = 0.0f;

  visual_servoing.forward_accel_unbounded = 0.0f;

  visual_servoing.forward_accel_cmd = 0.0f;

  visual_servoing.forward_i_limited = false;

  visual_servoing.forward_accel_saturated = false;

  visual_servoing.of_scaled = 0.0f;

  visual_servoing.mu_x_control = 0.0f;
  visual_servoing.mu_y_of = 0.0f;
  visual_servoing.mu_y_yaw = 0.0f;
  visual_servoing.mu_y_fallback = 0.0f;
  visual_servoing.mu_y_control = 0.0f;

  visual_servoing.mu_x_target = 0.0f;
  visual_servoing.mu_y_target = 0.0f;

  visual_servoing.pitch_sp_cmd = 0.0f;
  visual_servoing.roll_sp_cmd = 0.0f;
  visual_servoing.yaw_sp_cmd = 0.0f;

  // bind our colorfilter callbacks to receive the color filter outputs
  AbiBindMsgVISUAL_DETECTION(ORANGE_AVOIDER_VISUAL_DETECTION_ID, &color_detection_ev, color_detection_cb);

  register_periodic_telemetry(DefaultPeriodic, PPRZ_MSG_ID_VISUAL_SERVOING, send_vs_attitude);
} 

static void reset_all_vars(void)
{
  visual_servoing.set_point = VS_SET_POINT;
  visual_servoing.dt = 0.065;
  visual_servoing.mu_x = 0;
  visual_servoing.mu_y = 0;
  visual_servoing.mu_z = 0;
  visual_servoing.divergence = 0;
  visual_servoing.true_divergence = 0;
  visual_servoing.raw_divergence = 0;
  visual_servoing.previous_box_x_err = 0;
  visual_servoing.box_x_err_sum = 0;
  visual_servoing.box_x_err_d = 0;
  visual_servoing.previous_box_y_err = 0;
  visual_servoing.box_y_err_sum = 0;
  visual_servoing.box_y_err_d = 0;
  visual_servoing.height_setpoint = VS_OL_Z_SP;
  visual_servoing.height_error = 0;
  visual_servoing.prev_height_error = 0;      
  visual_servoing.div_err = 0;
  visual_servoing.previous_div_err = 0;
  visual_servoing.div_err_sum = 0;
  visual_servoing.distance_est = VS_OBS_INITIAL_R_M;
  pitch_sp = 0;
  roll_sp = 0;

  set_point_count = 0;
  visual_servoing.divergence_sp = VS_SET_POINT;
  visual_servoing.p_output = 0;
  visual_servoing.i_output = 0;
  visual_servoing.pid_on = 0;
  visual_servoing.vel_x = 0;
  visual_servoing.vel_x_sp = VS_OL_X_VEL_SP;
  visual_servoing.Kp_vx = VS_OL_X_VEL_PGAIN;
  visual_servoing.mu_vx_ff = 0.0;
  visual_servoing.err_vx = 0.0;
  /*
   * Preserve a completed VS_SETTLE KF3 pre-roll across NAV -> MODULE.
   * This is the onboard equivalent of the 2 s MATLAB pre-roll.
   *
   * If MODULE is entered manually without a valid warm estimator, the
   * capture-reference function below will explicitly clear the estimator.
   */
  if (!visual_servoing.kf_warmup_ready) {
    visual_servoing_reset_of_state();
  }

  visual_servoing.lp_of_b0 = 0.46515307f;
  visual_servoing.lp_of_b1 = 0.93030615f;
  visual_servoing.lp_of_b2 = 0.46515307f;
  visual_servoing.lp_of_a1 = 0.6202041028f;
  visual_servoing.lp_of_a2 = 0.240408205f;

  visual_servoing.yaw_vel = 0.0f;

  vs_enable_time = (float)get_sys_time_usec() / 1e6;
  landing = FALSE;
  switch_time_start = 0.0;
  switch_time_end = 0.0;
  visual_servoing.pitch_sum = 0;
  switch_distance = 10;
  switching = FALSE;
  first_interation = FALSE;
  reset_switch_time_end_bool = FALSE;
  switch_count = 0;

  /* Begin each MODULE entry from zero H1 phase. */
  visual_servoing.self_oscillation_phase = 0.0f;
  visual_servoing.mu_y_active = 0.0f;

  /*
   * Capture the current hover reference, heading and trim only
   * after all legacy controller states have been reset.
   */
  visual_servoing_capture_reference();
}

void visual_servoing_request_start(void)
{
  /*
   * Make repeated requests harmless.
   *
   * Flight-plan functions can sometimes be evaluated repeatedly,
   * so an existing SETTLE/READY/ACTIVE state must not restart the
   * one-second timer.
   */
  if (
      visual_servoing.activation_state == VS_ACTIVATION_SETTLE ||
      visual_servoing.activation_state == VS_ACTIVATION_READY ||
      visual_servoing.activation_state == VS_ACTIVATION_ACTIVE
  ) {
    return;
  }

  /*
   * ============================================================
   * Start a fresh NAV roll-trim estimate
   * ============================================================
   *
   * This line executes only for a genuinely new activation
   * request.
   *
   * Repeated presses while already SETTLE/READY/ACTIVE return
   * above and therefore do NOT destroy the current average.
   */
  visual_servoing_reset_roll_trim_average();
  visual_servoing_reset_pitch_trim_average();
  lateral_image_reference.valid = false;

  /*
   * ============================================================
   * Capture the existing NAV target
   * ============================================================
   *
   * The experimental workflow is:
   *
   *   INIT2 -> stay WP_2 -> VS_SETTLE
   *
   * Therefore guidance_h.sp.pos is already WP_2 when this
   * function is called.
   *
   * Capture the commanded NAV position, NOT the instantaneous
   * aircraft position.
   */

  visual_servoing.settle_ref_n = POS_FLOAT_OF_BFP(guidance_h.sp.pos.x);

  visual_servoing.settle_ref_e = POS_FLOAT_OF_BFP(guidance_h.sp.pos.y);

  /*
   * guidance_v uses NED-z:
   *
   *   z < 0 means above the origin.
   *
   * Store the desired height as a positive number.
   */
  visual_servoing.settle_ref_height = -POS_FLOAT_OF_BFP(guidance_v_z_sp);

  visual_servoing.settle_horizontal_position_error = 0.0f;

  visual_servoing.settle_right_position_error = 0.0f;

  visual_servoing.settle_vertical_position_error = 0.0f;


  visual_servoing.settle_velocity_ok = false;

  visual_servoing.settle_position_ok = false;


  visual_servoing.settle_horizontal_position_ok = false;

  visual_servoing.settle_right_position_ok = false;

  visual_servoing.settle_vertical_position_ok = false;
  /*
   * Arm the state machine.
   *
   * Do not change AP mode here. Standard NAV must continue holding
   * the aircraft while the observer evaluates the conditions.
   */
  vs_dobs_init(&vs_distance_observer);
  visual_servoing.have_oscillation_onset=false;
  visual_servoing.applied_command_valid=false;
  visual_servoing.have_vision_stamp=false;
  visual_servoing.activation_requested = true;

  visual_servoing.activation_state = VS_ACTIVATION_SETTLE;

  /*
   * Start a fresh two-second visual-estimator pre-roll.
   *
   * Standard NAV remains in control during this complete interval. The
   * first new camera frame establishes a clean timing baseline; following
   * valid frames initialize and converge KF3 in shadow mode.
   */
  visual_servoing.processed_vision_sequence = visual_servoing.vision_sequence;
  visual_servoing.previous_vision_stamp_us = 0U;
    visual_servoing.have_vision_stamp=false;
  visual_servoing.last_valid_vision_rx_us = 0U;
  visual_servoing.vision_new_frame = false;
  visual_servoing.vision_valid = false;
  visual_servoing.vision_dt = 0.0f;
  visual_servoing.vision_age = 1000.0f;
  visual_servoing_reset_of_state();
  visual_servoing_kf_warmup_reset();

  visual_servoing.settle_condition = false;

  visual_servoing.settle_ready = false;

  visual_servoing.mode_switch_issued = false;

  visual_servoing.settle_condition_start_us = 0U;

  visual_servoing.settle_elapsed = 0.0f;

  visual_servoing.settle_forward_velocity = 0.0f;

  visual_servoing.settle_right_velocity = 0.0f;

  visual_servoing.settle_vertical_velocity = 0.0f;

  visual_servoing.settle_filter_initialized = false;
  visual_servoing.settle_filter_last_time_us = get_sys_time_usec();

  visual_servoing.settle_forward_velocity_filtered = 0.0f;

  visual_servoing.settle_right_velocity_filtered = 0.0f;

  visual_servoing.settle_vertical_velocity_filtered = 0.0f;
  
}


void visual_servoing_cancel_request(void)
{
  lateral_image_reference.valid = false;
#ifndef VS_SIM_NO_EXT_POSE
  nav_replay.count = 0U;
#endif
  visual_servoing_reset_pitch_trim_average();
  visual_servoing.mu_y_control=0;
  visual_servoing.applied_command_valid=false;
  visual_servoing.have_oscillation_onset=false;
  vs_distance_observer.armed=false;
  vs_dobs_reset_range(&vs_distance_observer,VS_OBS_MODE_EXIT);
  vs_model_command(&vs_distance_observer.model,0,0,false,false);

  visual_servoing.self_oscillation_phase = 0.0f;
  visual_servoing.mu_y_active = 0.0f;
  /*
   * Clear all request and timing state.
   *
   * The caller remains responsible for selecting AP_MODE_NAV when
   * cancelling an already-active visual-servo run.
   */
  visual_servoing.activation_requested = false;

  visual_servoing.activation_state = VS_ACTIVATION_IDLE;

  visual_servoing_kf_warmup_reset();

  visual_servoing.settle_condition = false;

  visual_servoing.settle_ready = false;

  visual_servoing.mode_switch_issued = false;

  visual_servoing.settle_condition_start_us = 0U;

  visual_servoing.settle_elapsed = 0.0f;

  visual_servoing.settle_filter_initialized = false;
  visual_servoing.settle_filter_last_time_us = get_sys_time_usec();

  visual_servoing.settle_forward_velocity_filtered = 0.0f;

  visual_servoing.settle_right_velocity_filtered = 0.0f;

  visual_servoing.settle_vertical_velocity_filtered = 0.0f;

  visual_servoing.settle_horizontal_position_error = 0.0f;

  visual_servoing.settle_right_position_error = 0.0f;

  visual_servoing.settle_vertical_position_error = 0.0f;


  visual_servoing.settle_velocity_ok = false;

  visual_servoing.settle_position_ok = false;


  visual_servoing.settle_horizontal_position_ok = false;

  visual_servoing.settle_right_position_ok = false;

  visual_servoing.settle_vertical_position_ok = false;
}


bool visual_servoing_is_ready(void)
{
  return visual_servoing.settle_ready;
}


bool visual_servoing_is_active(void)
{
  return guidance_h.mode == GUIDANCE_H_MODE_MODULE;
}

static float visual_servoing_slew(float current, float target, float rate_limit, float dt)
{
  /*
   * Return the current command if timing or input is invalid.
   */
  if (!isfinite(current) || !isfinite(target) || !isfinite(rate_limit) || !isfinite(dt) || rate_limit <= 0.0f || dt <= 0.0f) {
    return current;
  }

  float delta = target - current;

  const float max_delta = rate_limit * dt;

  Bound(
    delta,
    -max_delta,
    max_delta
  );

  return current + delta;
}

static void visual_servoing_reset_of_state(void)
{
  vs_distance_observer.have_oe_time=false;
  vs_distance_observer.oe.initialized=0;
  vs_distance_observer.of_head=vs_distance_observer.of_count=0;
  vs_dobs_reset_range(&vs_distance_observer,VS_OBS_VISION_GAP);

  visual_servoing.raw_of_y = 0.0f;
  visual_servoing.of_y = 0.0f;

  visual_servoing.raw_of_y_d = 0.0f;
  visual_servoing.of_y_d = 0.0f;

  visual_servoing.prev_raw_of_y = 0.0f;
  visual_servoing.prev_of_y = 0.0f;

  kf3_centroid = 0.0f;
  kf3_centroid_pred = 0.0f;

  visual_servoing.kf_centroid = 0.0f;
  visual_servoing.kf_centroid_pred = 0.0f;
  visual_servoing.kf_innov_centroid = 0.0f;

  for (uint8_t i = 0U; i < 3U; i++) {
    for (uint8_t j = 0U; j < 3U; j++) {
      kf3_p[i][j] = 0.0f;
    }
  }

  visual_servoing.kf_x1 = 0.0f;
  visual_servoing.kf_x2 = 0.0f;

  visual_servoing.kf_x1_pred = 0.0f;
  visual_servoing.kf_x2_pred = 0.0f;

  visual_servoing.kf_p00 = 0.0f;
  visual_servoing.kf_p01 = 0.0f;
  visual_servoing.kf_p02 = 0.0f;
  visual_servoing.kf_p10 = 0.0f;
  visual_servoing.kf_p11 = 0.0f;
  visual_servoing.kf_p12 = 0.0f;
  visual_servoing.kf_p20 = 0.0f;
  visual_servoing.kf_p21 = 0.0f;
  visual_servoing.kf_p22 = 0.0f;

  visual_servoing.kf_q11 = 0.0f;
  visual_servoing.kf_q22 = 0.0f;
  visual_servoing.kf_r11 = VS_KF3_SIGMA_C_PX * VS_KF3_SIGMA_C_PX;
  visual_servoing.kf_r22 = 0.0f;

  visual_servoing.kf_initialized = false;

  visual_servoing.have_previous_valid_target = false;
  visual_servoing.vision_valid_streak = 0;
  visual_servoing.of_ready = false;

  visual_servoing.using_of_control = false;

  /* Any loss of visual continuity during VS_SETTLE restarts pre-roll. */
  visual_servoing_kf_warmup_reset();
}

static void visual_servoing_kf_warmup_reset(void)
{
  lateral_image_reference.sample_count = 0U;
  lateral_image_reference.next_sample = 0U;
  visual_servoing.kf_warmup_start_us = 0U;
  visual_servoing.kf_warmup_valid_frames = 0U;
  visual_servoing.kf_warmup_elapsed = 0.0f;
  visual_servoing.kf_warmup_ready = false;
}

static void visual_servoing_kf_warmup_note_valid_frame(uint32_t now_us)
{
  /* Pre-roll is relevant only while waiting in the NAV settle state. */
  if (visual_servoing.activation_state != VS_ACTIVATION_SETTLE &&
      visual_servoing.activation_state != VS_ACTIVATION_READY) {
    return;
  }

  if (visual_servoing.kf_warmup_start_us == 0U) {
    visual_servoing.kf_warmup_start_us = now_us;
  }

  if (visual_servoing.kf_warmup_valid_frames < UINT32_MAX) {
    visual_servoing.kf_warmup_valid_frames++;
  }

  visual_servoing.kf_warmup_elapsed =
    1.0e-6f * (float)(now_us - visual_servoing.kf_warmup_start_us);

  visual_servoing.kf_warmup_ready =
    visual_servoing.kf_initialized &&
    visual_servoing.vision_valid &&
    visual_servoing.of_ready &&
    visual_servoing.kf_warmup_elapsed >= VS_KF3_WARMUP_TIME &&
    visual_servoing.kf_warmup_valid_frames >= VS_KF3_WARMUP_MIN_FRAMES;

  if (VS_SELF_OSC && VS_LAT_IMAGE_POS_KP > 0.0f && visual_servoing.of_ready &&
      visual_servoing.kf_initialized && isfinite(visual_servoing.kf_centroid)) {
    const uint8_t slot = lateral_image_reference.next_sample;
    lateral_image_reference.samples[slot] = (struct VsImagePositionSample){
      .capture_us = visual_servoing.vision_stamp_us,
      .centroid_px = visual_servoing.kf_centroid,
    };
    lateral_image_reference.next_sample = (slot + 1U) % VS_LAT_IMAGE_POS_REF_MAX_SAMPLES;
    if (lateral_image_reference.sample_count < VS_LAT_IMAGE_POS_REF_MAX_SAMPLES) {
      lateral_image_reference.sample_count++;
    }
  }
}

static void visual_servoing_capture_image_position_reference(uint32_t now_us)
{
  float sum_px = 0.0f;
  uint8_t recent_samples = 0U;
  if (VS_SELF_OSC && VS_LAT_IMAGE_POS_KP > 0.0f && visual_servoing.kf_warmup_ready &&
      visual_servoing.vision_valid && visual_servoing.of_ready) {
    for (uint8_t i = 0U; i < lateral_image_reference.sample_count; i++) {
      const struct VsImagePositionSample *sample = &lateral_image_reference.samples[i];
      if (now_us - sample->capture_us <= VS_LAT_IMAGE_POS_REF_WINDOW_US) {
        sum_px += sample->centroid_px;
        recent_samples++;
      }
    }
  }
  lateral_image_reference.valid = recent_samples >= VS_LAT_IMAGE_POS_REF_MIN_SAMPLES;
  if (lateral_image_reference.valid) {
    lateral_image_reference.setpoint_px = sum_px / recent_samples;
  }
  lateral_image_reference.sample_count = 0U;
  lateral_image_reference.next_sample = 0U;
}

static float visual_servoing_image_position_accel(void)
{
  if (VS_LAT_IMAGE_POS_KP <= 0.0f || !lateral_image_reference.valid ||
      !visual_servoing.vision_valid || !visual_servoing.kf_initialized ||
      !isfinite(visual_servoing.kf_centroid)) {
    return 0.0f;
  }
  /* In the AP camera coordinates, rightward motion increases centroid_y. */
  float accel = VS_LAT_IMAGE_POS_KP * (lateral_image_reference.setpoint_px - visual_servoing.kf_centroid);
  BoundAbs(accel, VS_LAT_IMAGE_POS_MAX_ACCEL);
  return accel;
}

/*
 * ==============================================================
 * NAV-derived roll-trim estimator
 * ==============================================================
 */

static bool visual_servoing_get_nav_roll_integral(float *roll_integral_out)
{
  /*
   * Caller must provide storage for the result.
   */
  if (roll_integral_out == NULL) {
    return false;
  }


  /*
   * ============================================================
   * 1. Read the persistent NAV horizontal integral contribution
   * ============================================================
   *
   * guidance_h_i_cmd_diag is expressed as an earth-frame NED
   * angular command:
   *
   *   x = north component
   *   y = east component
   *
   * It is already stored in INT32_ANGLE_FRAC, therefore
   * ANGLE_FLOAT_OF_BFP() converts it directly to radians.
   *
   * IMPORTANT:
   * Do NOT use guidance_h_trim_att_integrator here. That is the
   * higher-resolution internal integrator state and is not directly
   * an angle in INT32_ANGLE_FRAC.
   */

  const float trim_i_n = ANGLE_FLOAT_OF_BFP(guidance_h_i_cmd_diag.x);

  const float trim_i_e = ANGLE_FLOAT_OF_BFP(guidance_h_i_cmd_diag.y);


  /*
   * ============================================================
   * 2. Read current measured yaw
   * ============================================================
   *
   * Paparazzi's standard horizontal guidance rotates the NED
   * command into the body frame using measured yaw.
   *
   * We reproduce that same transformation here.
   */

  const float psi = stateGetNedToBodyEulers_f()->psi;


  /*
   * Reject invalid estimator/guidance values.
   */
  if (!isfinite(trim_i_n) || !isfinite(trim_i_e) || !isfinite(psi)) {
    return false;
  }


  const float sin_psi = sinf(psi);
  const float cos_psi = cosf(psi);


  /*
   * ============================================================
   * 3. Convert earth-frame NAV integral into body-frame roll
   * ============================================================
   *
   * Same convention that your previous instantaneous trim
   * implementation used:
   *
   *   roll =
   *       -sin(psi) * trim_i_n
   *       +cos(psi) * trim_i_e
   */

  float sample = -sin_psi * trim_i_n +  cos_psi * trim_i_e;


  if (!isfinite(sample)) {
    return false;
  }


  /*
   * ============================================================
   * 4. Safety bound
   * ============================================================
   *
   * We do not want one abnormal NAV-integrator value to create
   * an extreme MODULE feed-forward trim.
   */

  BoundAbs(
    sample,
    RadOfDeg(
      VS_ROLL_TRIM_ABS_MAX_DEG
    )
  );


  /*
   * Return the valid bounded sample.
   */
  *roll_integral_out = sample;

  return true;
}


/*
 * ==============================================================
 * Reset the current averaging interval
 * ==============================================================
 */

static void visual_servoing_reset_roll_trim_average(void)
{
#ifndef VS_SIM_NO_EXT_POSE
  nav_replay.count = 0U;
#endif
  /*
   * Latest instantaneous sample.
   */
  visual_servoing.roll_trim_sample = 0.0f;


  /*
   * Running accumulator.
   */
  visual_servoing.roll_trim_sum = 0.0f;


  /*
   * Until valid NAV samples exist, expose the fallback value in
   * roll_trim_average for diagnostics.
   *
   * IMPORTANT:
   * roll_trim_average_valid remains false, therefore this fallback
   * is NOT treated as a measured estimate.
   */
  visual_servoing.roll_trim_average = RadOfDeg(VS_ROLL_TRIM_FALLBACK_DEG);


  /*
   * No samples accumulated.
   */
  visual_servoing.roll_trim_sample_count = 0U;


  /*
   * No averaging window active.
   */
  visual_servoing.roll_trim_avg_start_us = 0U;


  /*
   * No elapsed averaging time.
   */
  visual_servoing.roll_trim_avg_elapsed = 0.0f;


  /*
   * The average cannot be used for MODULE entry yet.
   */
  visual_servoing.roll_trim_average_valid = false;
}


/*
 * ==============================================================
 * Update the average during one valid SETTLE observer cycle
 * ==============================================================
 */

static void visual_servoing_update_roll_trim_average(uint32_t now_us)
{
#ifdef VS_SIM_NO_EXT_POSE
  float sample = 0.0f;
  const bool sample_valid = visual_servoing_get_nav_roll_integral(&sample);
#else
  /* While NAV/HOVER owns guidance, phi is its full body-roll request. */
  const float requested_roll = ANGLE_FLOAT_OF_BFP(stab_att_sp_euler.phi);
  float sample = requested_roll;
  const bool sample_valid = isfinite(sample);
  BoundAbs(sample, RadOfDeg(VS_ROLL_TRIM_ABS_MAX_DEG));
#endif

  if (!sample_valid) {
    visual_servoing_reset_roll_trim_average();
    return;
  }

#ifndef VS_SIM_NO_EXT_POSE
  if (VS_SELF_OSC) {
    visual_servoing_record_nav_sample(now_us, requested_roll);
  }
#endif

  /*
   * First valid sample of this uninterrupted averaging interval.
   */
  if (visual_servoing.roll_trim_avg_start_us == 0U) 
  {visual_servoing.roll_trim_avg_start_us =
      now_us;
  }


  /*
   * Store latest instantaneous sample for diagnostics.
   */
  visual_servoing.roll_trim_sample = sample;


  /*
   * Accumulate.
   */
  visual_servoing.roll_trim_sum += sample;


  visual_servoing.roll_trim_sample_count++;


  /*
   * Arithmetic mean in radians.
   */
  visual_servoing.roll_trim_average = visual_servoing.roll_trim_sum / (float) visual_servoing.roll_trim_sample_count;


  /*
   * Wrap-safe timer.
   *
   * Unsigned uint32 subtraction is appropriate for normal
   * get_sys_time_usec() wraparound.
   */
  visual_servoing.roll_trim_avg_elapsed = 1.0e-6f * (float)(now_us - visual_servoing.roll_trim_avg_start_us);


  /*
   * The average becomes usable only when BOTH conditions hold:
   *
   *   1. enough uninterrupted time has elapsed;
   *   2. enough actual samples were accumulated.
   */
  visual_servoing.roll_trim_average_valid = (visual_servoing.roll_trim_avg_elapsed >= VS_ROLL_TRIM_AVG_TIME)
      &&
      (visual_servoing.roll_trim_sample_count >= VS_ROLL_TRIM_MIN_SAMPLES);
}

static void visual_servoing_capture_reference(void)
{
  const struct NedCoor_f *position = stateGetPositionNed_f();

  /*
  * ============================================================
  * Capture heading and persistent horizontal hover trim
  * ============================================================
  */

  /*
  * Keep the previous standard-guidance heading setpoint as the
  * fixed visual-servo heading reference.
  *
  * This also defines the fixed forward axis used by the forward
  * position controller.
  */
  visual_servoing.heading_ref = ANGLE_FLOAT_OF_BFP(stab_att_sp_euler.psi);

  /*
   * ============================================================
   * Freeze the NAV-derived roll trim
   * ============================================================
   *
   * Normal path:
   *
   *   VS_SETTLE
   *      -> complete velocity + position gate
   *      -> average pre-switch NAV roll samples
   *      -> roll_trim_average_valid
   *      -> AP_MODE_MODULE
   *      -> this function
   *
   * Therefore the normal automatic path should always enter this
   * function with a valid roll_trim_average.
   */

  if (visual_servoing.roll_trim_average_valid) {

    /*
     * Freeze the measured average for the complete ACTIVE period.
     */
    visual_servoing.roll_trim = visual_servoing.roll_trim_average;

  } else {

    /*
     * Fallback only.
     *
     * This protects an unexpected manual MODULE entry that bypasses
     * VS_SETTLE.
     */
    visual_servoing.roll_trim = RadOfDeg(VS_ROLL_TRIM_FALLBACK_DEG);
  }


  /* Freeze the pitch feedforward at MODULE entry. */
  #ifdef VS_SIM_NO_EXT_POSE
    visual_servoing.pitch_trim = 0.0f;
  #elif VS_PITCH_TRIM_FROM_NAV
    visual_servoing.pitch_trim = nav_pitch_trim.valid
      ? nav_pitch_trim.average
      : RadOfDeg(VS_PITCH_TRIM_FALLBACK_DEG);
  #else
    visual_servoing.pitch_trim = RadOfDeg(VS_FIXED_PITCH_TRIM_DEG);
  #endif


  /*
   * Final defensive bounds.
   */
  BoundAbs(
    visual_servoing.pitch_trim,
    RadOfDeg(VS_PITCH_TRIM_ABS_MAX_DEG)
  );

  #ifdef VS_ROLL_TRIM_OVERRIDE_DEG
    visual_servoing.roll_trim = RadOfDeg(VS_ROLL_TRIM_OVERRIDE_DEG);
  #endif  

  BoundAbs(
    visual_servoing.roll_trim,
    RadOfDeg(VS_ROLL_TRIM_ABS_MAX_DEG)
  );

  /*
   * Define the experiment's fixed forward axis in NED.
   */
  visual_servoing.forward_axis_n = cosf(visual_servoing.heading_ref);

  visual_servoing.forward_axis_e = sinf(visual_servoing.heading_ref);

  /*
   * Project the current NED position onto the fixed entry-heading
   * forward direction.
   *
   * No corresponding lateral-position reference is captured.
   */
  visual_servoing.forward_position_ref = visual_servoing.forward_axis_n * position->x + visual_servoing.forward_axis_e * position->y;

  visual_servoing.forward_position = visual_servoing.forward_position_ref;

  visual_servoing.forward_velocity = 0.0f;
  visual_servoing.forward_error = 0.0f;
  visual_servoing.right_velocity = 0.0f;

  /*
   * Convert the captured attitude trim to horizontal acceleration
   * vector components.
   *
   * Later:
   *
   *   pitch = atan2(mu_x, g)
   *   roll  = atan2(mu_y, g)
   *
   * so g*tan(trim angle) reconstructs the old trim setpoint.
   */
  visual_servoing.mu_x_trim = 9.81f * tanf(visual_servoing.pitch_trim);

  visual_servoing.mu_y_trim = 9.81f * tanf(visual_servoing.roll_trim);

  visual_servoing.mu_x = visual_servoing.mu_x_trim;

  visual_servoing.mu_y = visual_servoing.mu_y_trim;

  /*
   * mu_z is diagnostic only after this modification.
   */
  visual_servoing.mu_z = 9.81f;

  pitch_sp = visual_servoing.pitch_trim;

  roll_sp = visual_servoing.roll_trim;

  /*
   * Reset control timing.
   */
  visual_servoing.last_control_time_us = get_sys_time_usec();

  visual_servoing.control_dt = 0.0f;

  /*
   * Preserve a completed KF3 pre-roll across NAV -> MODULE.
   *
   * During normal automatic activation the observer has already run KF3
   * for at least VS_KF3_WARMUP_TIME while NAV owned the aircraft. Keep
   * the state, covariance, previous centroid and previous frame timestamp
   * so the first ACTIVE frame is a normal continuation of that estimate.
   *
   * A manual MODULE entry that bypasses VS_SETTLE has no valid pre-roll;
   * in that exceptional path, start the visual estimator from scratch.
   */
  if (!visual_servoing.kf_warmup_ready ||
      !visual_servoing.kf_initialized ||
      !visual_servoing.have_previous_valid_target) {

    visual_servoing.processed_vision_sequence = visual_servoing.vision_sequence;
    visual_servoing.previous_vision_stamp_us = 0U;
    visual_servoing.have_vision_stamp=false;
    visual_servoing.last_valid_vision_rx_us = 0U;
    visual_servoing.vision_new_frame = false;
    visual_servoing.vision_valid = false;
    visual_servoing.vision_dt = 0.0f;
    visual_servoing.vision_age = 1000.0f;

    visual_servoing_reset_of_state();
  }

  visual_servoing_capture_image_position_reference(get_sys_time_usec());
  visual_servoing.pose_ok = visual_servoing_pose_available();

  /*
  * ============================================================
  * Reset forward PID state at every module entry
  * ============================================================
  *
  * The new integral must never be carried from one visual-servo
  * activation to another. Each activation captures a new position
  * reference and must begin with zero accumulated position error.
  */
  visual_servoing.forward_error_integral = 0.0f;

  visual_servoing.forward_p_cmd = 0.0f;

  visual_servoing.forward_d_cmd = 0.0f;

  visual_servoing.forward_i_cmd = 0.0f;

  visual_servoing.forward_accel_unbounded = 0.0f;

  visual_servoing.forward_accel_cmd = 0.0f;

  visual_servoing.forward_i_limited = false;

  visual_servoing.forward_accel_saturated = false;

  visual_servoing.mu_x_control = 0.0f;

  visual_servoing.mu_y_of = 0.0f;
  visual_servoing.mu_y_yaw = 0.0f;
  visual_servoing.mu_y_fallback = 0.0f;
  visual_servoing.mu_y_control = 0.0f;

  visual_servoing.mu_x_target = visual_servoing.mu_x_trim;

  visual_servoing.mu_y_target = visual_servoing.mu_y_trim;
}

static void visual_servoing_process_new_vision_sample(uint32_t now_us)
{
  visual_servoing.vision_new_frame = false;

  /*
   * No new callback has arrived.
   */
  if (visual_servoing.vision_sequence == visual_servoing.processed_vision_sequence) {
    return;
  }

  /*
   * Claim this sample exactly once.
   */
  const uint32_t skipped=visual_servoing.vision_sequence-visual_servoing.processed_vision_sequence;
  if (skipped>1) { visual_servoing.vision_skipped_count+=skipped-1; }
  visual_servoing.vision_process_us=now_us;
  visual_servoing.processed_vision_sequence = visual_servoing.vision_sequence;

  visual_servoing.vision_new_frame = true;

  const uint32_t current_stamp_us = visual_servoing.vision_stamp_us;

  /*
   * The first frame after mode entry only establishes a timestamp
   * baseline. It cannot provide optic flow because no previous
   * post-entry target sample exists.
   */
  if (!visual_servoing.have_vision_stamp) {
    visual_servoing.have_vision_stamp=true;
    visual_servoing.previous_capture_raw_us=visual_servoing.vision_capture_raw_us;
    visual_servoing.previous_vision_stamp_us = current_stamp_us;

    visual_servoing.vision_valid = false;

    visual_servoing_reset_of_state();

    return;
  }

  /*
   * Unsigned subtraction also behaves correctly through a normal
   * uint32 timestamp wrap.
   */
  const int32_t signed_frame_dt=(int32_t)(current_stamp_us-visual_servoing.previous_vision_stamp_us);
  if (signed_frame_dt<=0) { visual_servoing.vision_backward_count++; return; }
  const uint32_t frame_dt_us=(uint32_t)signed_frame_dt;

  visual_servoing.previous_vision_stamp_us = current_stamp_us;

  visual_servoing.vision_dt = 1.0e-6f * (float)frame_dt_us;
#ifdef VS_SIM_NO_EXT_POSE
  visual_servoing.vision_dt=1.e-6f*(uint32_t)(visual_servoing.vision_capture_raw_us-visual_servoing.previous_capture_raw_us);
  visual_servoing.previous_capture_raw_us=visual_servoing.vision_capture_raw_us;
#endif

  /*
   * Keep the legacy dt field synchronized for telemetry and
   * existing logger compatibility.
   */
  visual_servoing.dt = visual_servoing.vision_dt;

  const bool valid_dt =
      isfinite(visual_servoing.vision_dt)
    && visual_servoing.vision_dt >= visual_servoing.vision_min_dt
    && visual_servoing.vision_dt <= visual_servoing.vision_max_dt;

  if (valid_dt) {
    fps = 1.0f / visual_servoing.vision_dt;
  } else {
    fps = 0.0f;
  }

  /*
   * Reuse the existing configurable CC threshold.
   *
   * Do not assume that the apparent 0-7 values in the old log
   * represent the true detector quality; that CSV had a formatting
   * mismatch. Calibrate CC_THRESHOLD using corrected shadow-mode
   * logging.
   */
  const bool valid_target = valid_dt
    && isfinite(visual_servoing.box_centroid_y)
    && visual_servoing.color_count >= visual_servoing.color_count_threshold
    && (int32_t)(now_us-current_stamp_us)>=0
    && visual_servoing_time_s(now_us)-visual_servoing_time_s(current_stamp_us)<=visual_servoing.vision_timeout;

  if (!valid_target) {
    visual_servoing.vision_valid = false;

    visual_servoing_reset_of_state();

    return;
  }

  visual_servoing.vision_valid = true;

  /*
   * Use onboard time to monitor how long control has gone without
   * a valid accepted target sample.
   */
  visual_servoing.last_valid_vision_rx_us = visual_servoing.vision_receive_us;
  visual_servoing.vision_accepted_sequence++;

  /*
   * First valid target after startup or target loss:
   * establish centroid history without generating a false OF spike.
   */
  if (!visual_servoing.have_previous_valid_target) {
    visual_servoing.prev_box_centroid_y = visual_servoing.box_centroid_y;

    visual_servoing.prev_raw_of_y = 0.0f;
    visual_servoing.prev_of_y = 0.0f;

    visual_servoing_kf_init(visual_servoing.box_centroid_y);

    visual_servoing.have_previous_valid_target = true;

    visual_servoing.vision_valid_streak = 1;
    visual_servoing.of_ready = false;

    visual_servoing_kf_warmup_note_valid_frame(now_us);
    vs_range_frame(now_us);

    return;
  }

  /*
   * Centroid optic flow in pixels per second.
   */
  visual_servoing.raw_of_y =
    (visual_servoing.box_centroid_y - visual_servoing.prev_box_centroid_y) / visual_servoing.vision_dt;

  /*
   * Raw OF and OF derivative are retained only as diagnostics.
   * KF3 itself measures centroid_y directly and estimates OF/OFD as
   * latent states, avoiding differentiated measurements in the update.
   */
  visual_servoing.raw_of_y_d =
    (visual_servoing.raw_of_y - visual_servoing.prev_raw_of_y) / visual_servoing.vision_dt;

  /*
   * Reject non-finite measurements before they reach the filter.
   */
  if (!isfinite(visual_servoing.raw_of_y) || !isfinite(visual_servoing.raw_of_y_d)) {
    visual_servoing.vision_valid = false;

    visual_servoing_reset_of_state();

    return;
  }

  visual_servoing_kf_update(
    visual_servoing.box_centroid_y,
    visual_servoing.vision_dt
  );

  visual_servoing.of_y = visual_servoing.kf_x1;

  visual_servoing.of_y_d = visual_servoing.kf_x2;

  visual_servoing.prev_box_centroid_y = visual_servoing.box_centroid_y;

  visual_servoing.prev_raw_of_y = visual_servoing.raw_of_y;

  visual_servoing.prev_of_y = visual_servoing.of_y;

  if (visual_servoing.vision_valid_streak < 255) {
    visual_servoing.vision_valid_streak++;
  }

  /*
   * Require several consecutive healthy frames before roll is
   * actuated from optic flow.
   */
  visual_servoing.of_ready = visual_servoing.vision_valid_streak >= visual_servoing.vision_min_streak;

  visual_servoing_kf_warmup_note_valid_frame(now_us);
  vs_range_frame(now_us);
}

static void visual_servoing_update_activation(uint32_t now_us)
{
  /*
   * If MODULE already owns horizontal guidance, activation has
   * completed.
   */
  if (guidance_h.mode == GUIDANCE_H_MODE_MODULE) {
    visual_servoing.activation_state = VS_ACTIVATION_ACTIVE;
    return;
  }

  /*
   * If MODULE was active but another block has since returned the
   * aircraft to NAV, return the activation state to IDLE.
   */
  if (
      visual_servoing.activation_state == VS_ACTIVATION_ACTIVE && guidance_h.mode != GUIDANCE_H_MODE_MODULE
  ) {
    visual_servoing_cancel_request();

    return;
  }

  /*
   * No request is pending.
   */
  if (!visual_servoing.activation_requested) {
    return;
  }

  /*
   * The gate may operate while normal NAV or HOVER owns the
   * horizontal controller.
   *
   * Your STDBY flight-plan block normally uses NAV.
   */
  const bool allowed_horizontal_mode = guidance_h.mode == GUIDANCE_H_MODE_NAV || guidance_h.mode == GUIDANCE_H_MODE_HOVER;

  /*
   * The readiness check should never activate MODULE:
   *
   *   - before takeoff;
   *   - with stale external pose;
   *   - while an unexpected horizontal mode is active.
   */
  const bool gate_available = autopilot_in_flight() && visual_servoing.pose_ok && allowed_horizontal_mode;

  if (!gate_available) {

    visual_servoing.settle_condition = false;

    visual_servoing.settle_ready = false;

    visual_servoing.settle_condition_start_us = 0U;

    visual_servoing.settle_elapsed = 0.0f;


    visual_servoing.settle_velocity_ok = false;

    visual_servoing.settle_position_ok = false;


    visual_servoing.settle_horizontal_position_ok = false;

    visual_servoing.settle_right_position_ok = false;

    visual_servoing.settle_vertical_position_ok = false;


    visual_servoing_reset_roll_trim_average();
    visual_servoing_reset_pitch_trim_average();

    return;
  }
  const struct NedCoor_f *speed = stateGetSpeedNed_f();

  /*
   * Use the measured aircraft yaw to express the NED velocity in
   * the actual body-forward/body-right frame.
   *
   * This is only a readiness measurement. It is not copied into
   * the visual-servo controller.
   */
  const float psi = stateGetNedToBodyEulers_f()->psi;

  const float cos_psi = cosf(psi);

  const float sin_psi = sinf(psi);

  /*
   * NED velocity projected onto body-forward:
   *
   *   v_forward =
   *       cos(psi) * v_north
   *     + sin(psi) * v_east
   */
  visual_servoing.settle_forward_velocity = cos_psi * speed->x + sin_psi * speed->y;

  /*
   * NED velocity projected onto body-right:
   *
   *   v_right =
   *      -sin(psi) * v_north
   *      +cos(psi) * v_east
   */
  visual_servoing.settle_right_velocity = -sin_psi * speed->x + cos_psi * speed->y;

  /*
   * NED vertical speed:
   *
   *   positive = downward
   *   negative = upward
   */
  visual_servoing.settle_vertical_velocity = speed->z;

  float filter_dt = 1.0e-6f * (float)(now_us - visual_servoing.settle_filter_last_time_us);

  visual_servoing.settle_filter_last_time_us = now_us;

  if (!isfinite(filter_dt) || filter_dt <= 0.0f || filter_dt > 0.1f) {
    filter_dt = 1.0f / 128.0f;
  }

  const float tau = 1.0f / (2.0f * (float)M_PI * VS_SETTLE_FILTER_CUTOFF);

  const float alpha = filter_dt / (tau + filter_dt);

  if (!visual_servoing.settle_filter_initialized) {

  visual_servoing.settle_forward_velocity_filtered = visual_servoing.settle_forward_velocity;

  visual_servoing.settle_right_velocity_filtered = visual_servoing.settle_right_velocity;

  visual_servoing.settle_vertical_velocity_filtered = visual_servoing.settle_vertical_velocity;

  visual_servoing.settle_filter_initialized = true;

} else {

  visual_servoing.settle_forward_velocity_filtered += alpha * (visual_servoing.settle_forward_velocity - visual_servoing.settle_forward_velocity_filtered);

  visual_servoing.settle_right_velocity_filtered += alpha * (visual_servoing.settle_right_velocity - visual_servoing.settle_right_velocity_filtered);

  visual_servoing.settle_vertical_velocity_filtered += alpha * (visual_servoing.settle_vertical_velocity - visual_servoing.settle_vertical_velocity_filtered);
}
  /*
   * ============================================================
   * Position part of the activation gate
   * ============================================================
   */

  const struct NedCoor_f *position = stateGetPositionNed_f();

  /*
   * Horizontal displacement from the fixed NAV/INIT2 target.
   */
  const float position_error_n = position->x - visual_servoing.settle_ref_n;

  const float position_error_e = position->y - visual_servoing.settle_ref_e;

  visual_servoing.settle_horizontal_position_error = sqrtf(position_error_n * position_error_n + position_error_e * position_error_e);

  /*
   * ============================================================
   * Body-right position error
   * ============================================================
   *
   * Project the NED displacement from the fixed INIT2 target onto
   * the aircraft's measured body-right axis.
   *
   * This uses the same measured yaw transformation as the existing
   * right-velocity gate and as the NAV-derived body-roll trim.
   *
   * Positive:
   *   aircraft is to the right of the INIT2 target.
   *
   * Negative:
   *   aircraft is to the left of the INIT2 target.
   */
  visual_servoing.settle_right_position_error = -sin_psi * position_error_n +  cos_psi * position_error_e;

  /*
   * Convert NED-z into positive height.
   */
  const float current_height = -position->z;

  /*
   * Signed vertical error:
   *
   *   positive -> aircraft is too high
   *   negative -> aircraft is too low
   */
  visual_servoing.settle_vertical_position_error = current_height - visual_servoing.settle_ref_height;

  const bool forward_ok = fabsf(visual_servoing.settle_forward_velocity_filtered) <= visual_servoing.settle_fwd_speed_max;

  const bool right_ok = fabsf(visual_servoing.settle_right_velocity_filtered) <= visual_servoing.settle_right_speed_max;

  const bool raw_right_ok = fabsf(visual_servoing.settle_right_velocity) <= visual_servoing.settle_raw_right_speed_max;

  const bool vertical_ok = fabsf(visual_servoing.settle_vertical_velocity_filtered) <= visual_servoing.settle_vertical_speed_max;

  const bool horizontal_position_ok = visual_servoing.settle_horizontal_position_error <= visual_servoing.settle_horizontal_pos_max;

  const bool right_position_ok = fabsf(visual_servoing.settle_right_position_error) <= visual_servoing.settle_right_pos_max;

  const bool vertical_position_ok = fabsf(visual_servoing.settle_vertical_position_error) <= visual_servoing.settle_vertical_pos_max;

  visual_servoing.settle_velocity_ok = forward_ok && right_ok && raw_right_ok && vertical_ok;

  visual_servoing.settle_horizontal_position_ok = horizontal_position_ok;

  visual_servoing.settle_right_position_ok = right_position_ok;

  visual_servoing.settle_vertical_position_ok = vertical_position_ok;

  visual_servoing.settle_position_ok = horizontal_position_ok && right_position_ok && vertical_position_ok;

  visual_servoing.settle_condition = visual_servoing.settle_velocity_ok && visual_servoing.settle_position_ok;


  /*
   * ============================================================
   * Independent lateral roll-trim condition
   * ============================================================
   *
   * The roll-trim estimator depends only on lateral equilibrium:
   *
   *   filtered body-right velocity
   *   raw body-right velocity
   *   body-right position error
   *
   * Forward or vertical gate failures do NOT reset the roll-trim
   * averaging interval.
   *
   * A lateral failure DOES reset the roll-trim average.
   */

  const bool roll_trim_condition = right_ok && raw_right_ok && right_position_ok;

  /* Roll estimator depends ONLY on lateral equilibrium. */
  if (roll_trim_condition) 
  {
      visual_servoing_update_roll_trim_average(now_us);
  } else {
      visual_servoing_reset_roll_trim_average();
  }

  if (VS_PITCH_TRIM_FROM_NAV) {
    const float forward_position_error = cos_psi * position_error_n + sin_psi * position_error_e;
    const bool raw_forward_ok = fabsf(visual_servoing.settle_forward_velocity) <= visual_servoing.settle_fwd_speed_max;
    if (forward_ok && raw_forward_ok && fabsf(forward_position_error) <= visual_servoing.settle_horizontal_pos_max) {
      visual_servoing_update_pitch_trim_average(now_us);
    } else {
      visual_servoing_reset_pitch_trim_average();
    }
  }

  /* Full activation gate remains three-axis. */
  if (!visual_servoing.settle_condition) 
  {
      visual_servoing.settle_condition_start_us = 0U;
      visual_servoing.settle_elapsed = 0.0f;
      visual_servoing.settle_ready = false;
      return;
  }

  /* Track the full settle dwell independently of the trim windows. */
  if (visual_servoing.settle_condition_start_us == 0U) 
  {
      visual_servoing.settle_condition_start_us = now_us;
      visual_servoing.settle_elapsed = 0.0f;
      return;
  }

  visual_servoing.settle_elapsed =
      1.0e-6f * (float)(now_us - visual_servoing.settle_condition_start_us);

  if (visual_servoing.settle_elapsed < visual_servoing.settle_dwell_time) 
  {
      return;
  }

  /*
   * All independent entry requirements must now be ready:
   *
   *   1. mechanical settle dwell complete;
   *   2. NAV-derived roll trim and, when enabled, pitch trim valid;
   *   3. KF3 has accumulated a continuous two-second visual pre-roll;
   *   4. the B54 acceleration model is ready when self-oscillation is enabled.
   */
  if (!visual_servoing.roll_trim_average_valid ||
      (VS_PITCH_TRIM_FROM_NAV && !nav_pitch_trim.valid) ||
      !visual_servoing.kf_warmup_ready ||
      !visual_servoing.of_ready ||
      !visual_servoing.vision_valid ||
      (VS_SELF_OSC && !vs_distance_observer.model.ready))
  {
      return;
  }

  /* switch to MODULE */
  visual_servoing.settle_ready = true;

  visual_servoing.activation_state = VS_ACTIVATION_READY;

  /*
   * Issue the mode switch only once.
   */
  if (!visual_servoing.mode_switch_issued) {
    visual_servoing.mode_switch_issued = true;

    /*
     * Use the same coherent autopilot-mode transition that the
     * original flight-plan setModule() function used.
     *
     * Do not call guidance_h_mode_changed() directly. The complete
     * autopilot mode should remain consistent with the horizontal
     * guidance mode.
     */
    autopilot_static_set_mode(AP_MODE_MODULE);

    /*
     * autopilot_static_set_mode() normally changes the guidance
     * mode synchronously. If it was rejected for any reason, allow
     * another attempt on the next observer cycle.
     */
    if (guidance_h.mode != GUIDANCE_H_MODE_MODULE) {
      visual_servoing.mode_switch_issued = false;
    }
  }
}

static void visual_servoing_update_model_preroll(double now)
{
  struct VsModel *model = &vs_distance_observer.model;
#ifdef VS_SIM_NO_EXT_POSE
  /* Reproduce the stationary, zero-command initialization used for NPS. */
  const struct NedCoor_f *v=stateGetSpeedNed_f(), *p=stateGetPositionNed_f();
  const bool quiet=visual_servoing.activation_requested && visual_servoing_pose_available() &&
    hypotf(v->x,v->y)<0.03f && fabsf(v->z)<0.03f &&
    hypotf(p->x-visual_servoing.settle_ref_n,p->y-visual_servoing.settle_ref_e)<0.05f &&
    fabsf(-p->z-visual_servoing.settle_ref_height)<0.05f;
  vs_model_command(model, now, 0.0, quiet, true);
#else
  const bool nav_mode = guidance_h.mode == GUIDANCE_H_MODE_NAV ||
                        guidance_h.mode == GUIDANCE_H_MODE_HOVER;
  const bool valid_input = visual_servoing.activation_requested && nav_mode &&
                           autopilot_in_flight() && visual_servoing_pose_available();
  float nav_roll_integral;
  if (!valid_input || !visual_servoing_get_nav_roll_integral(&nav_roll_integral)) {
    vs_model_command(model, now, 0.0, false, false);
    return;
  }

  const struct NedCoor_f *v = stateGetSpeedNed_f();
  const float psi = stateGetNedToBodyEulers_f()->psi;
  const float velocity_right = -sinf(psi) * v->x + cosf(psi) * v->y;
  const float nav_roll = ANGLE_FLOAT_OF_BFP(stab_att_sp_euler.phi);
  /* The pre-roll model uses the NAV correction above the integral baseline. */
  const float lateral_command = 9.81f * (tanf(nav_roll) - tanf(nav_roll_integral));
  vs_model_command_with_velocity(model, now, lateral_command, velocity_right, valid_input);
#endif
}

void visual_servoing_observer_periodic(void)
{
  const uint32_t now_us = get_sys_time_usec();
  const double now=visual_servoing_time_s(now_us);
  const bool module=guidance_h.mode==GUIDANCE_H_MODE_MODULE;
  if (!module) {
    visual_servoing.applied_command_valid=false;
    if (vs_was_module) {
      vs_distance_observer.armed=false;
      vs_dobs_reset_range(&vs_distance_observer,VS_OBS_MODE_EXIT);
    }
    visual_servoing_update_model_preroll(now);
  }
  vs_was_module=module;
  vs_context_add(now);


  /*
   * Process each VISUAL_DETECTION callback at most once.
   *
   * This function is scheduled independently of the horizontal
   * guidance mode, so it also runs while the aircraft remains in
   * ordinary NAV/HOVER mode.
   */
  visual_servoing_process_new_vision_sample(now_us);

  /*
   * Age of the latest accepted visual target sample.
   */
  if (visual_servoing.last_valid_vision_rx_us == 0U) {
    visual_servoing.vision_age = 1000.0f;
  } else {
    visual_servoing.vision_age = (float)(now-visual_servoing_time_s(visual_servoing.vision_stamp_us));
  }

  /*
   * Never retain stale optic flow after target loss or a long
   * visual-processing gap.
   */
  visual_servoing.vision_source_age=visual_servoing.vision_age;
  visual_servoing.vision_receive_age=(float)(now-visual_servoing_time_s(visual_servoing.vision_receive_us));
  if (visual_servoing.vision_age > visual_servoing.vision_timeout) {
    if (visual_servoing.vision_valid || visual_servoing.kf_initialized) {
      visual_servoing_reset_of_state();
    }
    visual_servoing.vision_valid = false;
  }

  /*
   * Pose health is logged in shadow mode as well.
   *
   * The observer does not command the aircraft; this flag only
   * determines whether OF is permitted to become control-ready.
   */
  visual_servoing.pose_ok = visual_servoing_pose_available();

  /*
  * ==============================================================
  * Sustained external-pose-loss monitor
  * ==============================================================
  */

  if (visual_servoing.pose_ok) {

    /*
    * Pose recovered. A short dropout should not remain latched.
    */
    visual_servoing.pose_loss_start_us = 0U;
    visual_servoing.pose_loss_elapsed = 0.0f;
    visual_servoing.pose_loss_too_long = false;

  } else {

    if (visual_servoing.pose_loss_start_us == 0U) {

      /*
      * First unhealthy observer cycle.
      */
      visual_servoing.pose_loss_start_us = now_us;
      visual_servoing.pose_loss_elapsed = 0.0f;

    } else {

      visual_servoing.pose_loss_elapsed = 1.0e-6f * (float)(now_us - visual_servoing.pose_loss_start_us);
    }

    visual_servoing.pose_loss_too_long =
      visual_servoing.pose_loss_elapsed >=
      VS_POSE_LOSS_ABORT_TIME;
  }

  /*
  * Do not erase the visual estimate merely because external pose
  * is unavailable. The observer is also used for motors-off
  * vision calibration.
  *
  * Flight actuation remains protected because module_run() requires
  * both pose_ok and of_ready before applying optic-flow control.
  */
  if (!visual_servoing.pose_ok) {
    visual_servoing.using_of_control = false;
    visual_servoing.using_lateral_fallback = false;
  }

    /*
   * Evaluate automatic activation after pose health has been
   * updated.
   *
   * During SETTLE, this function only reads state. Standard NAV
   * continues producing the actual attitude commands.
   */
  visual_servoing_update_activation(now_us);

  /* Keep candidate diagnostics distinct from applied controller components. */
  const struct FloatRates *rates=stateGetBodyRates_f();
  visual_servoing.of_scaled=visual_servoing.of_scale*visual_servoing.of_y;
  visual_servoing.yaw_vel=rates->r;
  visual_servoing.shadow_mu_y_of=-visual_servoing.ol_y_OF_gain*visual_servoing.of_scale*visual_servoing.of_y;
  visual_servoing.shadow_mu_y_yaw=visual_servoing.ol_y_YAW_gain*rates->r;
  vs_dobs_propagate(&vs_distance_observer,now);
  visual_servoing.distance_est=vs_distance_observer.range_m;

}


void visual_servoing_module_run(bool in_flight)
{
  const uint32_t now_us = get_sys_time_usec();

  const struct NedCoor_f *position = stateGetPositionNed_f();

  const struct NedCoor_f *speed = stateGetSpeedNed_f();

  const struct FloatRates *rates = stateGetBodyRates_f();

  /*
   * ============================================================
   * 1. Calculate guidance-loop timing
   * ============================================================
   */

  const uint32_t control_dt_us = now_us - visual_servoing.last_control_time_us;

  visual_servoing.last_control_time_us = now_us;

  float control_dt = 1.0e-6f * (float)control_dt_us;

  /*
   * Reject startup, stall or otherwise unreasonable intervals.
   *
   * 0.002 s is approximately the expected 512 Hz control interval.
   */
  if (!isfinite(control_dt) || control_dt <= 0.0005f || control_dt > 0.05f) {
    control_dt = 0.002f;
  }

  visual_servoing.control_dt = control_dt;

  /*
   * ============================================================
   * 2. Process a genuinely new vision sample
   * ============================================================
   */

  /*
   * The same observer also runs periodically in normal NAV/HOVER.
   * The sequence counter prevents a camera frame from being
   * processed twice.
   */
  // visual_servoing_observer_periodic();

  /*
   * ============================================================
   * 4. Express motion in the fixed entry-heading frame
   * ============================================================
   */

  const float heading_cos = visual_servoing.forward_axis_n;

  const float heading_sin = visual_servoing.forward_axis_e;

  /*
   * Forward position along the heading captured at mode entry:
   *
   *   s_f = cos(psi_ref) * north
   *       + sin(psi_ref) * east
   */
  visual_servoing.forward_position = heading_cos * position->x + heading_sin * position->y;

  /*
   * Forward velocity along the same fixed axis.
   */
  visual_servoing.forward_velocity = heading_cos * speed->x + heading_sin * speed->y;

  /*
   * Rightward velocity:
   *
   *   v_right = -sin(psi_ref) * v_north
   *             +cos(psi_ref) * v_east
   */
  visual_servoing.right_velocity = -heading_sin * speed->x + heading_cos * speed->y;

  /*
   * ============================================================
   * 5. Forward position + velocity hold
   * ============================================================
   */

  /*
  * ============================================================
  * 5. Forward position PID hold
  * ============================================================
  */

  /*
  * Position error in the fixed entry-heading forward frame.
  *
  * Positive error means:
  *
  *   current forward position < captured reference
  *
  * so the aircraft needs positive physical forward acceleration.
  */
  visual_servoing.forward_error = visual_servoing.forward_position_ref - visual_servoing.forward_position;

  /*
  * Reset per-cycle diagnostics before checking estimator health.
  */
  visual_servoing.forward_p_cmd = 0.0f;

  visual_servoing.forward_d_cmd = 0.0f;

  visual_servoing.forward_accel_unbounded = 0.0f;

  visual_servoing.forward_accel_cmd = 0.0f;

  visual_servoing.forward_accel_saturated = false;

  /*
  * Only update and apply the forward controller when:
  *
  *   1. the aircraft is actually in flight; and
  *   2. the external-pose estimator is healthy and fresh.
  *
  * A stale position must never be integrated.
  */
  if (in_flight && visual_servoing.pose_ok) {

    /*
    * Proportional contribution:
    *
    *   positive position error
    *       -> positive desired forward acceleration
    */
    visual_servoing.forward_p_cmd = visual_servoing.fwd_kp * visual_servoing.forward_error;

    /*
    * Derivative contribution.
    *
    * This uses measured forward velocity rather than a numerical
    * derivative of position error:
    *
    *   positive forward velocity
    *       -> negative acceleration contribution
    */
    visual_servoing.forward_d_cmd = -visual_servoing.fwd_kd * visual_servoing.forward_velocity;

    /*
    * ==========================================================
    * Candidate integral update
    * ==========================================================
    *
    * Build a candidate state first. Do not immediately overwrite
    * the real integral state because the candidate may push the
    * total controller farther into saturation.
    */
    if (visual_servoing.fwd_ki > 1.0e-6f && isfinite(control_dt) && control_dt > 0.0f) {

      float candidate_error_integral = visual_servoing.forward_error_integral + visual_servoing.forward_error * control_dt;

      /*
      * Convert the candidate state to its acceleration
      * contribution.
      */
      float candidate_i_cmd = visual_servoing.fwd_ki * candidate_error_integral;

      /*
      * Apply the dedicated integral-output limit.
      *
      * Clamp the acceleration contribution first, then reconstruct
      * the corresponding integral state. This guarantees that the
      * stored state and logged I command remain consistent.
      */
      Bound(
        candidate_i_cmd,
        -visual_servoing.fwd_i_max_accel,
        visual_servoing.fwd_i_max_accel
      );

      candidate_error_integral = candidate_i_cmd / visual_servoing.fwd_ki;

      /*
      * Evaluate the complete candidate PID output before accepting
      * the new integral state.
      */
      const float candidate_accel_unbounded = visual_servoing.forward_p_cmd + visual_servoing.forward_d_cmd + candidate_i_cmd;

      const bool candidate_saturates_positive = candidate_accel_unbounded > visual_servoing.fwd_max_accel;

      const bool candidate_saturates_negative = candidate_accel_unbounded < -visual_servoing.fwd_max_accel;

      /*
      * Conditional-integration anti-windup.
      *
      * Reject an update only when it would drive the controller
      * farther into the same saturation:
      *
      *   positive output saturation + positive error
      *   negative output saturation + negative error
      *
      * An error with the opposite sign is still accepted because
      * it unwinds the existing integral and helps leave saturation.
      */
      const bool candidate_winds_further_into_saturation =
        (candidate_saturates_positive && visual_servoing.forward_error > 0.0f) || (candidate_saturates_negative && visual_servoing.forward_error < 0.0f);

      if (!candidate_winds_further_into_saturation) {
        visual_servoing.forward_error_integral = candidate_error_integral;
      }
    }
    else {
      /*
      * A disabled or invalid integral gain must not leave an old
      * integral state active.
      */
      visual_servoing.forward_error_integral = 0.0f;
    }

    /*
    * Calculate the accepted integral contribution.
    */
    visual_servoing.forward_i_cmd = visual_servoing.fwd_ki * visual_servoing.forward_error_integral;

    /*
    * Apply the I limit again as final numerical protection.
    */
    Bound(
      visual_servoing.forward_i_cmd,
      -visual_servoing.fwd_i_max_accel,
      visual_servoing.fwd_i_max_accel
    );

    /*
    * Keep the stored integral exactly consistent with the bounded
    * acceleration contribution.
    */
    if (visual_servoing.fwd_ki > 1.0e-6f) {
      visual_servoing.forward_error_integral = visual_servoing.forward_i_cmd / visual_servoing.fwd_ki;
    }

    /*
    * Report whether the dedicated integral limit is active.
    */
    visual_servoing.forward_i_limited = fabsf(visual_servoing.forward_i_cmd) >= (visual_servoing.fwd_i_max_accel - 1.0e-5f);

    /*
    * Complete physical forward acceleration before total limiting.
    */
    visual_servoing.forward_accel_unbounded = visual_servoing.forward_p_cmd + visual_servoing.forward_d_cmd + visual_servoing.forward_i_cmd;

    visual_servoing.forward_accel_cmd = visual_servoing.forward_accel_unbounded;

    /*
    * Bound the complete P + D + I acceleration command.
    */
    Bound(
      visual_servoing.forward_accel_cmd,
      -visual_servoing.fwd_max_accel,
      visual_servoing.fwd_max_accel
    );

    /*
    * Record complete-controller saturation separately from the
    * dedicated I limit.
    */
    visual_servoing.forward_accel_saturated = fabsf(visual_servoing.forward_accel_unbounded - visual_servoing.forward_accel_cmd) > 1.0e-5f;
  }
  else {
    /*
    * External pose is stale or the aircraft is not in flight.
    *
    * Freeze the stored integral state. Do not accumulate stale
    * position error and do not apply the forward controller.
    *
    * forward_i_cmd remains available as a diagnostic showing the
    * frozen integrator state, but forward_accel_cmd is zero.
    */
    visual_servoing.forward_i_cmd = visual_servoing.fwd_ki * visual_servoing.forward_error_integral;

    Bound(
      visual_servoing.forward_i_cmd,
      -visual_servoing.fwd_i_max_accel,
      visual_servoing.fwd_i_max_accel
    );

    visual_servoing.forward_i_limited = fabsf(visual_servoing.forward_i_cmd) >= (visual_servoing.fwd_i_max_accel - 1.0e-5f);

    visual_servoing.forward_accel_unbounded = 0.0f;

    visual_servoing.forward_accel_cmd = 0.0f;

    visual_servoing.forward_accel_saturated = false;
  }

  /*
   * Paparazzi/Bebop sign convention:
   *
   * negative pitch commands forward acceleration.
   *
   * Therefore a positive desired physical forward acceleration
   * becomes a negative mu_x correction.
   */
  visual_servoing.mu_x_control = -visual_servoing.forward_accel_cmd;

  visual_servoing.mu_x_target = visual_servoing.mu_x_trim + visual_servoing.mu_x_control;

  /*
   * Smoothly transition from standard-hover trim to the new
   * forward-controller output.
   */
  visual_servoing.mu_x =
    visual_servoing_slew(
      visual_servoing.mu_x,
      visual_servoing.mu_x_target,
      visual_servoing.accel_slew,
      control_dt
    );

  /*
   * Preserve legacy forward diagnostics where useful.
   */
  visual_servoing.vel_x = -visual_servoing.forward_velocity;

  visual_servoing.err_vx = -visual_servoing.forward_velocity;

  visual_servoing.mu_vx_ff = 0.0f;

  /*
   * ============================================================
   * 6. Lateral optic-flow + yaw-rate controller
   * ============================================================
   */

  visual_servoing.yaw_vel = rates->r;
  visual_servoing.of_scaled = visual_servoing.of_scale * visual_servoing.of_y;

  visual_servoing.mu_y_of = 0.0f;
  visual_servoing.mu_y_yaw = 0.0f;
  visual_servoing.mu_y_fallback = 0.0f;
  visual_servoing.mu_y_active = 0.0f;    /* Combined H1+H2, before total limiting */
  visual_servoing.using_of_control = false;
  visual_servoing.using_lateral_fallback = false;

  if (VS_USE_OF_LATERAL_CONTROL && visual_servoing.pose_ok && visual_servoing.of_ready) {
    /* Original responsive OF + yaw controller. */
    visual_servoing.mu_y_of = -visual_servoing.ol_y_OF_gain * visual_servoing.of_scaled;
    visual_servoing.mu_y_yaw = visual_servoing.ol_y_YAW_gain * visual_servoing.yaw_vel;
    visual_servoing.mu_y_control = visual_servoing.mu_y_of + visual_servoing.mu_y_yaw;

    /* Inject H1 + H2 only while the ORIGINAL OF controller is healthy.
     * One oscillator phase, no separate ON/OFF API or second phase clock:
     *   H1 = A1*cos(phi)
     *   H2 = A2*cos(2*phi + phi2), exactly double H1 frequency.
     * mu_y_active is the COMBINED addition; existing logger stays valid.
     */
    if (VS_SELF_OSC && in_flight) {
      const float phi = visual_servoing.self_oscillation_phase;
      const float h1 = VS_SELF_OSC_AMPLITUDE * cosf(phi);
      const float h2 = VS_SELF_OSC_H2_AMPLITUDE *
                       cosf(2.0f * phi + VS_SELF_OSC_H2_PHASE_RAD);
      if (!visual_servoing.have_oscillation_onset) {
        visual_servoing.have_oscillation_onset=true;
        visual_servoing.oscillation_onset_s=visual_servoing_time_s(now_us);
        vs_dobs_arm(&vs_distance_observer,visual_servoing.oscillation_onset_s);
      }
      visual_servoing.mu_y_active = h1 + h2;
      visual_servoing.mu_y_control += visual_servoing.mu_y_active;
      visual_servoing.mu_y_control += visual_servoing_image_position_accel();
    }

    visual_servoing.using_of_control = true;
  }
  else if (visual_servoing.pose_ok) {
    /* No valid OF: original lateral-velocity damping only; never inject H1/H2. */
    visual_servoing.mu_y_fallback = -visual_servoing.lat_fallback_kd * visual_servoing.right_velocity;
    visual_servoing.mu_y_control = visual_servoing.mu_y_fallback;
    visual_servoing.using_lateral_fallback = true;
  }
  else {
    /* Stale pose: original behaviour, return toward captured roll trim. */
    visual_servoing.mu_y_control = 0.0f;
  }

  /* Free-running common H1/H2 clock: temporary vision loss masks injection but
   * must not restart the cosine at a positive peak when vision returns.
   * MODULE entry and cancel_request still reset phase to zero.
   */
  if (VS_SELF_OSC && in_flight) {
    visual_servoing.self_oscillation_phase +=
        2.0f * (float)M_PI * VS_SELF_OSC_FREQ_HZ * control_dt;
    if (visual_servoing.self_oscillation_phase >= 2.0f * (float)M_PI) {
      visual_servoing.self_oscillation_phase -= 2.0f * (float)M_PI;
    }
  }

  /* Apply the common acceleration and slew bounds to all lateral terms. */
  visual_servoing.mu_y_unbounded=visual_servoing.mu_y_control;
  Bound(visual_servoing.mu_y_control,
        -visual_servoing.lat_max_accel, visual_servoing.lat_max_accel);
  visual_servoing.lat_total_limited=visual_servoing.mu_y_unbounded!=visual_servoing.mu_y_control;
  visual_servoing.applied_command_valid=in_flight && visual_servoing.pose_ok;
  visual_servoing.command_stamp_us=now_us;
  visual_servoing.command_sequence++;
  const double command_time_s = visual_servoing_time_s(now_us);
#ifdef VS_SIM_NO_EXT_POSE
  vs_model_command(&vs_distance_observer.model, command_time_s,
                   visual_servoing.mu_y_control, visual_servoing.applied_command_valid, false);
#else
  vs_model_command_with_velocity(&vs_distance_observer.model, command_time_s,
                                 visual_servoing.mu_y_control, visual_servoing.right_velocity,
                                 visual_servoing.applied_command_valid);
#endif
  vs_context_add(command_time_s);
  visual_servoing.mu_y_target = visual_servoing.mu_y_trim + visual_servoing.mu_y_control;
  visual_servoing.mu_y = visual_servoing_slew(
      visual_servoing.mu_y, visual_servoing.mu_y_target,
      visual_servoing.lat_accel_slew, control_dt);
  visual_servoing.lat_slew_limited=fabsf(visual_servoing.mu_y-visual_servoing.mu_y_target)>1.e-6f;

  /*
   * ============================================================
   * 7. Vertical diagnostics only
   * ============================================================
   *
   * The visual module no longer controls thrust.
   */

  const float height = -position->z;

  /*
   * Standard guidance_v stores z in NED, where positive z is down.
   */
  visual_servoing.height_setpoint = -POS_FLOAT_OF_BFP(guidance_v_z_sp);

  visual_servoing.height_error = visual_servoing.height_setpoint - height;

  /*
   * Retain mu_z only as a diagnostic nominal-gravity value.
   */
  visual_servoing.mu_z = 9.81f;

  /*
   * Record the command already produced by guidance_v.
   *
   * Do not write it here.
   */
  thrust_set = (float)stabilization_cmd[COMMAND_THRUST];

  /*
   * ============================================================
   * 8. Convert horizontal acceleration vectors to attitude
   * ============================================================
   */

  pitch_sp = atan2f(visual_servoing.mu_x, 9.81f);

  roll_sp = atan2f(visual_servoing.mu_y, 9.81f);

  /*
   * The original code allowed 80 degrees of roll.
   * That is inappropriate for the first indoor hover test.
   */
  BoundAbs(pitch_sp, RadOfDeg(visual_servoing.max_pitch_deg));

  visual_servoing.roll_limited=fabsf(roll_sp)>RadOfDeg(visual_servoing.max_roll_deg);
  BoundAbs(roll_sp, RadOfDeg(visual_servoing.max_roll_deg));

  visual_servoing.pitch_sp_cmd = pitch_sp;

  visual_servoing.roll_sp_cmd = roll_sp;

  visual_servoing.yaw_sp_cmd = visual_servoing.heading_ref;
#if VS_COMMAND_TRACE
  logger_file_command_trace();
#endif

  /*
   * ============================================================
   * 9. Send roll, pitch and fixed heading to INDI
   * ============================================================
   */

  struct Int32Eulers rpy = {
    .phi = 
    ANGLE_BFP_OF_REAL(roll_sp),

    .theta = 
    ANGLE_BFP_OF_REAL(pitch_sp),

    .psi =
      ANGLE_BFP_OF_REAL(visual_servoing.heading_ref)
  };

  stabilization_indi_set_rpy_setpoint_i(&rpy);

  stabilization_attitude_run(in_flight);

  /*
   * Deliberately absent:
   *
   *   stabilization_cmd[COMMAND_THRUST] = ...
   *
   * Standard guidance_v is the only thrust-command owner.
   */
}

/**
 * Updates the integral and differential errors for PID control and sets the previous error
 * @param[in] err: the error of the divergence and divergence setpoint
 * @param[in] dt:  time difference since last update
 */
void update_errors(float box_x_err, float box_y_err, float div_err, float dt)
{
  float lp_factor = dt / 0.02;
  Bound(lp_factor, 0.f, 1.f);

  // maintain the controller errors:
  // Error of box x coordinate
  visual_servoing.box_x_err_sum += box_x_err;
  visual_servoing.box_x_err_d = ((box_x_err - visual_servoing.previous_box_x_err) / dt);
  visual_servoing.previous_box_x_err = box_x_err;

  // Error of box y coordinate
  visual_servoing.box_y_err_sum += box_y_err;
  visual_servoing.box_y_err_d = ((box_y_err - visual_servoing.previous_box_y_err) / dt);
  visual_servoing.previous_box_y_err = box_y_err;

  // Error of divergence
  visual_servoing.div_err_sum += div_err;
}

#if 0
/**
 * Execute the final landing procedure to land in the box when a certain distance from the target is reached
 */
void final_land_in_box(float start_time)
{
  float c_time = (float)get_sys_time_usec() / 1e6;
  float d_time = c_time - start_time;
  // first 2 seconds accelerate forward
  if (d_time <= 3.0f){
    pitch_sp = -0.08;
    roll_sp = 0;
    thrust_set = visual_servoing.nominal_throttle * MAX_PPRZ * 0.99;
  }
  // then, 1 second descending
  if (3.0f < d_time && d_time <= 5.0f){
    pitch_sp = -0.03;
    roll_sp = 0;
    thrust_set = visual_servoing.nominal_throttle * MAX_PPRZ * 0.91;
  }
  // kill throttle
  if (d_time > 7.00f){
    autopilot_set_kill_throttle(true);
  }
}
  #endif

/**
 * Three-state centroid -> optic-flow Kalman filter.
 *
 * State:
 *
 *   x = [ centroid_y ; OF_y ; OFD_y ]
 *
 * Measurement:
 *
 *   z = centroid_y
 *
 * Dynamics over one measured camera interval dt:
 *
 *   F = [ 1  dt  0.5 dt^2 ]
 *       [ 0   1      dt    ]
 *       [ 0   0       1    ]
 *
 * White image jerk drives process uncertainty:
 *
 *   G = [ dt^3/6 ; dt^2/2 ; dt ]
 *   Q = sigma_jerk^2 * G G'
 *
 * Only centroid is measured, so H = [1 0 0]. The public kf_x1/kf_x2
 * fields retain their historical meanings as filtered OF and OFD.
 */

static void visual_servoing_kf_init(float centroid_meas)
{
  if (!isfinite(centroid_meas)) {
    return;
  }

  kf3_centroid = centroid_meas;
  kf3_centroid_pred = centroid_meas;

  visual_servoing.kf_centroid = centroid_meas;
  visual_servoing.kf_centroid_pred = centroid_meas;
  visual_servoing.kf_innov_centroid = 0.0f;

  visual_servoing.kf_x1 = 0.0f;   /* OF [px/s] */
  visual_servoing.kf_x2 = 0.0f;   /* OFD [px/s^2] */
  visual_servoing.kf_x1_pred = 0.0f;
  visual_servoing.kf_x2_pred = 0.0f;

  for (uint8_t i = 0U; i < 3U; i++) {
    for (uint8_t j = 0U; j < 3U; j++) {
      kf3_p[i][j] = 0.0f;
    }
  }

  kf3_p[0][0] = VS_KF3_SIGMA_C_PX * VS_KF3_SIGMA_C_PX;
  kf3_p[1][1] = VS_KF3_INITIAL_OF_STD_PX_S * VS_KF3_INITIAL_OF_STD_PX_S;
  kf3_p[2][2] = VS_KF3_INITIAL_OFD_STD_PX_S2 * VS_KF3_INITIAL_OFD_STD_PX_S2;

  /* Expose the full posterior covariance for diagnostics/logging. */
  visual_servoing.kf_p00 = kf3_p[0][0];
  visual_servoing.kf_p01 = kf3_p[0][1];
  visual_servoing.kf_p02 = kf3_p[0][2];
  visual_servoing.kf_p10 = kf3_p[1][0];
  visual_servoing.kf_p11 = kf3_p[1][1];
  visual_servoing.kf_p12 = kf3_p[1][2];
  visual_servoing.kf_p20 = kf3_p[2][0];
  visual_servoing.kf_p21 = kf3_p[2][1];
  visual_servoing.kf_p22 = kf3_p[2][2];

  visual_servoing.kf_q11 = 0.0f;
  visual_servoing.kf_q22 = 0.0f;
  visual_servoing.kf_r11 = VS_KF3_SIGMA_C_PX * VS_KF3_SIGMA_C_PX;
  visual_servoing.kf_r22 = 0.0f;

  visual_servoing.kf_initialized = TRUE;
}

static void visual_servoing_kf_update(float centroid_meas, float dt)
{
  if (!visual_servoing.kf_initialized ||
      !isfinite(centroid_meas) ||
      !isfinite(dt) ||
      dt < 1.0e-5f) {
    return;
  }

  const float dt2 = dt * dt;
  const float dt3 = dt2 * dt;

  const float F[3][3] = {
    {1.0f, dt,   0.5f * dt2},
    {0.0f, 1.0f, dt},
    {0.0f, 0.0f, 1.0f}
  };

  const float G[3] = {
    dt3 / 6.0f,
    0.5f * dt2,
    dt
  };

  const float sigma_j2 =
    VS_KF3_SIGMA_JERK_PX_S3 * VS_KF3_SIGMA_JERK_PX_S3;

  float Q[3][3];
  for (uint8_t i = 0U; i < 3U; i++) {
    for (uint8_t j = 0U; j < 3U; j++) {
      Q[i][j] = sigma_j2 * G[i] * G[j];
    }
  }

  /* Current complete state. */
  const float x[3] = {
    kf3_centroid,
    visual_servoing.kf_x1,
    visual_servoing.kf_x2
  };

  /* State prediction. */
  float x_pred[3] = {0.0f, 0.0f, 0.0f};
  for (uint8_t i = 0U; i < 3U; i++) {
    for (uint8_t j = 0U; j < 3U; j++) {
      x_pred[i] += F[i][j] * x[j];
    }
  }

  kf3_centroid_pred = x_pred[0];
  visual_servoing.kf_centroid_pred = x_pred[0];
  visual_servoing.kf_x1_pred = x_pred[1];
  visual_servoing.kf_x2_pred = x_pred[2];

  /* P_pred = F P F' + Q. */
  float FP[3][3] = {{0.0f}};
  float P_pred[3][3] = {{0.0f}};

  for (uint8_t i = 0U; i < 3U; i++) {
    for (uint8_t j = 0U; j < 3U; j++) {
      for (uint8_t k = 0U; k < 3U; k++) {
        FP[i][j] += F[i][k] * kf3_p[k][j];
      }
    }
  }

  for (uint8_t i = 0U; i < 3U; i++) {
    for (uint8_t j = 0U; j < 3U; j++) {
      for (uint8_t k = 0U; k < 3U; k++) {
        P_pred[i][j] += FP[i][k] * F[j][k];
      }
      P_pred[i][j] += Q[i][j];
    }
  }

  /* Scalar centroid innovation because H = [1 0 0]. */
  const float innovation = centroid_meas - x_pred[0];
  visual_servoing.kf_innov_centroid = innovation;

  const float R = VS_KF3_SIGMA_C_PX * VS_KF3_SIGMA_C_PX;
  const float S = P_pred[0][0] + R;

  if (!isfinite(S) || S <= 1.0e-9f) {
    /* Defensive fallback: keep prediction and covariance. */
    kf3_centroid = x_pred[0];
    visual_servoing.kf_x1 = x_pred[1];
    visual_servoing.kf_x2 = x_pred[2];

    for (uint8_t i = 0U; i < 3U; i++) {
      for (uint8_t j = 0U; j < 3U; j++) {
        kf3_p[i][j] = P_pred[i][j];
      }
    }
  } else {
    /* K = P_pred H' / S = first column(P_pred) / S. */
    float K[3];
    for (uint8_t i = 0U; i < 3U; i++) {
      K[i] = P_pred[i][0] / S;
    }

    /* State correction. */
    kf3_centroid = x_pred[0] + K[0] * innovation;
    visual_servoing.kf_x1 = x_pred[1] + K[1] * innovation;
    visual_servoing.kf_x2 = x_pred[2] + K[2] * innovation;

    /*
     * Joseph covariance update for numerical robustness:
     *
     *   P = (I-KH) P_pred (I-KH)' + K R K'
     */
    float i_kh[3][3] = {
      {1.0f - K[0], 0.0f, 0.0f},
      {-K[1],       1.0f, 0.0f},
      {-K[2],       0.0f, 1.0f}
    };

    float ikh_p[3][3] = {{0.0f}};
    float P_new[3][3] = {{0.0f}};

    for (uint8_t i = 0U; i < 3U; i++) {
      for (uint8_t j = 0U; j < 3U; j++) {
        for (uint8_t k = 0U; k < 3U; k++) {
          ikh_p[i][j] += i_kh[i][k] * P_pred[k][j];
        }
      }
    }

    for (uint8_t i = 0U; i < 3U; i++) {
      for (uint8_t j = 0U; j < 3U; j++) {
        for (uint8_t k = 0U; k < 3U; k++) {
          P_new[i][j] += ikh_p[i][k] * i_kh[j][k];
        }
        P_new[i][j] += K[i] * R * K[j];
      }
    }

    /* Symmetrize explicitly to suppress floating-point drift. */
    for (uint8_t i = 0U; i < 3U; i++) {
      for (uint8_t j = 0U; j < 3U; j++) {
        kf3_p[i][j] = 0.5f * (P_new[i][j] + P_new[j][i]);
      }
    }
  }

  /* Expose posterior centroid and full covariance for diagnostics/logging. */
  visual_servoing.kf_centroid = kf3_centroid;

  visual_servoing.kf_p00 = kf3_p[0][0];
  visual_servoing.kf_p01 = kf3_p[0][1];
  visual_servoing.kf_p02 = kf3_p[0][2];
  visual_servoing.kf_p10 = kf3_p[1][0];
  visual_servoing.kf_p11 = kf3_p[1][1];
  visual_servoing.kf_p12 = kf3_p[1][2];
  visual_servoing.kf_p20 = kf3_p[2][0];
  visual_servoing.kf_p21 = kf3_p[2][1];
  visual_servoing.kf_p22 = kf3_p[2][2];

  /* Expose corresponding process-noise diagonals and centroid R. */
  visual_servoing.kf_q11 = Q[1][1];
  visual_servoing.kf_q22 = Q[2][2];
  visual_servoing.kf_r11 = R;
  visual_servoing.kf_r22 = 0.0f;
}

/**
 * Make a standardized step in divergence
 */
float divergence_step(float switch_time, float mag)
{
  float current_time = (float)get_sys_time_usec() / 1e6;
  float delta_time = current_time - switch_time;
  float accel_x;

// Ablation mode 0: normal visual servo approach, 1: increase wrt time / current measurement
  if (visual_servoing.ablation_mode == 0){
    // Initial acceleration is equal to the given magnitude
    if (delta_time < 0.5f){
      accel_x = -mag;
    }
    // Exponential decay from initial magnitude
    else {accel_x = -mag * expf(-visual_servoing.switch_decay * delta_time);}

    // Switch ends after 2.5 seconds or when divergence > 0.3
    float end = 1.7;
    if (delta_time >= end || visual_servoing.divergence > 0.5){
      float new_sp = visual_servoing.divergence;
      visual_servoing.delta_pixels = (sqrtf(visual_servoing.color_count) - sqrtf(start_color_count)) / delta_time;
      visual_servoing.divergence_sp = new_sp;
      visual_servoing.set_point = new_sp;
      visual_servoing.div_err = 0;
    // Non-adaptive integral control  
//      visual_servoing.div_err_sum = 0;
    // Adaptive integral feedforward term
      if (visual_servoing.divergence_sp < 0.1){
        visual_servoing.div_err_sum = 50;
      }
      else if (visual_servoing.divergence_sp < 0.25){
        visual_servoing.div_err_sum = 40;
      }
      else if (visual_servoing.divergence_sp < 0.4){
        visual_servoing.div_err_sum = 30;
      }
      else {visual_servoing.div_err_sum = 20;
      }

  //    visual_servoing.ol_x_pgain = 0.16 / (new_sp * new_sp);
      visual_servoing.ol_x_pgain = 0.80 / new_sp;
  //    visual_servoing.ol_x_pgain = 20.0;
      switch_distance = 0.09f* powf(-visual_servoing.pitch_sum, 0.483f) * powf(new_sp, -1.02f);
      switch_time_end = current_time;
      switching = FALSE;
    }
  }

  if(visual_servoing.ablation_mode == 1){
    accel_x = -0.2;
    if (switching || visual_servoing.divergence > 0.5){
//      float new_sp = visual_servoing.divergence_sp + 0.05;
//      float new_sp = visual_servoing.divergence;
      float new_sp = divsp_list[switch_count];
      switch_count += 1;

      visual_servoing.delta_pixels = (sqrtf(visual_servoing.color_count) - sqrtf(start_color_count)) / delta_time;
      visual_servoing.divergence_sp = new_sp;
      visual_servoing.set_point = new_sp;
      visual_servoing.div_err = 0;
    // Non-adaptive integral control  
//      visual_servoing.div_err_sum = 0;
    // Adaptive integral feedforward term
      if (visual_servoing.divergence_sp < 0.1){
        visual_servoing.div_err_sum = 50;
      }
      else if (visual_servoing.divergence_sp < 0.25){
        visual_servoing.div_err_sum = 40;
      }
      else if (visual_servoing.divergence_sp < 0.4){
        visual_servoing.div_err_sum = 30;
      }
      else {visual_servoing.div_err_sum = 20;
      }

  //    visual_servoing.ol_x_pgain = 0.16 / (new_sp * new_sp);
      visual_servoing.ol_x_pgain = 0.80 / new_sp;
  //    visual_servoing.ol_x_pgain = 20.0;
      switch_distance = 0.09f* powf(-visual_servoing.pitch_sum, 0.483f) * powf(new_sp, -1.02f);
      switch_time_end = current_time;
      switching = FALSE;
    }
  }

  return accel_x;
}

/** Function to reset switch_time_end as 0 at the first interation to enter the PID phase at the beginning
 * 
 */
float reset_switch_time_end(float switchTimeEnd){
  if (reset_switch_time_end_bool){
    if (first_interation){

      switchTimeEnd = (float)get_sys_time_usec() / 1e6;

      if (visual_servoing.divergence_sp < 0.1){
        visual_servoing.div_err_sum = 50;
      }
      else if (visual_servoing.divergence_sp < 0.25){
        visual_servoing.div_err_sum = 40;
      }
      else if (visual_servoing.divergence_sp < 0.4){
        visual_servoing.div_err_sum = 30;
      }
      else {visual_servoing.div_err_sum = 20;
      }

      visual_servoing.ol_x_pgain = 0.80 / VS_SET_POINT;

      first_interation = FALSE;
    }
  }

  return switchTimeEnd;
}

bool visual_servoing_pose_loss_too_long(void)
{
  return visual_servoing.pose_loss_too_long;
}

////////////////////////////////////////////////////////////////////
// Call our controller
// Implement own Horizontal loops
void guidance_h_module_init(void)
{
  visual_servoing_module_init();
}

void guidance_h_module_enter(void)
{
  visual_servoing.module_entry_s=visual_servoing_time_s(get_sys_time_usec());
  const struct NedCoor_f *p=stateGetPositionNed_f(), *v=stateGetSpeedNed_f();
  visual_servoing.entry_n=p->x; visual_servoing.entry_e=p->y; visual_servoing.entry_height=-p->z;
  visual_servoing.entry_vn=v->x; visual_servoing.entry_ve=v->y; visual_servoing.entry_vd=v->z;
  visual_servoing.have_oscillation_onset=false;

  /*
   * Capture the actual visual-servo reference only now, after the
   * settle gate has completed and Paparazzi has selected MODULE.
   */
  reset_all_vars();

#ifndef VS_SIM_NO_EXT_POSE
  if (VS_SELF_OSC && visual_servoing.activation_state == VS_ACTIVATION_READY &&
      visual_servoing.roll_trim_average_valid) {
    visual_servoing_replay_nav_model(visual_servoing.module_entry_s);
  }
  nav_replay.count = 0U;
#endif

  /*
   * Mark activation complete.
   *
   * Clear activation_requested so leaving MODULE later cannot
   * automatically cause an unintended re-entry.
   */
  visual_servoing.activation_state =
    VS_ACTIVATION_ACTIVE;

  visual_servoing.activation_requested = false;

  visual_servoing.mode_switch_issued = false;
}

void guidance_h_module_read_rc(void)
{
  
}

void guidance_h_module_run(bool in_flight)
{
  // Call full inner-/outerloop / horizontal-/vertical controller:
  visual_servoing_module_run(in_flight);
}
/* Explicit camera reset. A single out-of-order frame never silently resets the stream. */
void visual_servoing_reset_vision_stream(void)
{
  color_object_detector_reset_stream();
  vs_source_initialized=false;
  visual_servoing.have_vision_stamp=false;
  visual_servoing.processed_vision_sequence=visual_servoing.vision_sequence;
  visual_servoing_reset_of_state();
}
bool visual_servoing_experiment_done(void)
{
  const double now=visual_servoing_time_s(get_sys_time_usec());
  if (visual_servoing.have_oscillation_onset) {
    return now-visual_servoing.oscillation_onset_s>=30.;
  }
  return now-visual_servoing.module_entry_s>=75.;
}
