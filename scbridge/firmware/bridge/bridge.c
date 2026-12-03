/*
 * bridge.c â€” SC -> Xbox 360 bridge, M0.3 "dongle" build
 *
 * Core split (same topology as the Waveshare host_hid_to_device_cdc demo):
 *   core0: native USB dev (roothub port 0) â€” Xbox 360 (XInput) device on Type-C
 *   core1: PIO-USB host   (roothub port 1) â€” Steam Controller (Triton) on Type-A
 *
 * Data flow:
 *   SC (Type-A) --0x42 reports--> core1 (host) --parse--> x360_state (shared)
 *   core0 (device) --answers IN polls--> host PC with the 20-byte X360 state
 *   host PC --OUT (8-B rumble)--> core0 (device) --parse--> sc_rumble_* (shared)
 *   core1 (host) --OUT EP 0x80--> SC haptics, re-sent every 40 ms while active
 *   core1 (host) --SET_REPORT feature 0x01--> SC handshake, at mount + every 3 s
 *
 * M0.3 was basic 1:1 passthrough (buttons / triggers / sticks). M1 adds a
 * rate-based gyro -> right-stick mapping on top of the physical right stick,
 * plus trackpad/IMU telemetry on the CDC diagnostic build.
 *
 * Cross-core synchronization is lock-free (volatile + data-then-flag). The two
 * cores share one coherent SRAM; a torn 20-byte read produces a state that is
 * at most one SC report old in a few bytes, which is imperceptible and
 * self-corrects on the next report. No OS mutex is used (bare metal, and we
 * must stay safe inside TinyUSB callbacks).
 */

#include <string.h>
#include <stdio.h>
#include <math.h>

#include "hardware/timer.h"
#include "hardware/clocks.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/bootrom.h"

#include "pio_usb.h"
#include "tusb.h"

#include "fw_config.h"

//--------------------------------------------------------------------
// Tunables
//--------------------------------------------------------------------
#define HANDSHAKE_INTERVAL_US  (250u * 1000u)   // 250 ms: the lizard-mode watchdog
                                                // may be much faster than SDL's 3 s
#define RUMBLE_RESEND_US       (40u * 1000u)    // 40 ms (SC HW watchdog ~50 ms)
#define RUMBLE_MIN_INTERVAL_US (10u * 1000u)    // coalesce rapid host changes
#define SC_VID                 0x28DEu          // Valve
#define SC_PID_TRITON          0x1302u          // 2026 wired
#define SC_PID_2015            0x1102u          // 2015 wired (3 interfaces)
#define SC_PID_2015_WIRELESS   0x1142u          // 2015 wireless receiver (5 itfs)

// X360 report sizes
#define X360_IN_LEN            20
#define X360_OUT_LEN           8

// One-off diagnostic: tick on any host rumble delivery. 0 in every normal build.
// Flip to 1, build, and flash the result only to answer "does the host deliver
// rumble at all, and by which route?" - a sustained buzz means the path works,
// a short 150 ms tick alone means delivery works but the bytes are elsewhere.
#ifndef RUMBLE_TICK_PROBE
#define RUMBLE_TICK_PROBE      0
#endif

//--------------------------------------------------------------------
// M1: Steam Controller IMU -> right stick
//--------------------------------------------------------------------
// Confirmed Triton report layout (TritonMTUFull_t; report[1] is seq_num):
//   [2..5]    buttons (u32)
//   [6..7]    left trigger  (s16, 0..32767)
//   [8..9]    right trigger (s16, 0..32767)
//   [10..17]  left/right stick X,Y (s16)
//   [18..23]  left pad X,Y (s16) + pressure (u16)
//   [24..29]  right pad X,Y (s16) + pressure (u16)
//   [30..33]  IMU timestamp (u32, microseconds, ~4032 us -> ~248 Hz)
//   [34..39]  accel X,Y,Z (s16, +-2 g  -> 16384 LSB per g)
//   [40..45]  gyro  X,Y,Z (s16, +-2000 deg/s -> 0.061035 deg/s per LSB)
//   [46..53]  quaternion W,X,Y,Z (s16, Q15)
//
// Axis roles in SDL's sensor frame (X right, Y up, Z toward the user):
//   yaw   = sGyroZ -> report[44]  (turn left/right)
//   pitch = sGyroX -> report[40]  (tilt up/down)
//   roll  = -sGyroY -> report[42]
//
// Mapping model: rate-based. Stick deflection is proportional to angular
// velocity, so it springs back to centre by itself when rotation stops.
//
// Yaw is taken as the gyro component along the measured gravity vector
// (accelerometer at rest reads +1 g along "up"). That makes yaw work for any
// grip angle, instead of only when the controller is held flat. Pitch is the
// body X axis, which stays left-right (horizontal) in every grip.
//
// Sign conventions (right-handed body frame: +Z up out of the face, +X right,
// +Y toward the TV when the controller lies flat):
//   * turning LEFT is a positive rotation about +Z, and must push the stick
//     LEFT  -> GYRO_YAW_SIGN = -1
//   * tilting the nose UP is a positive rotation about +X, and must push the
//     stick UP -> GYRO_PITCH_SIGN = +1
#define GYRO_TO_STICK       1        // 0 = leave the right stick untouched
#define GYRO_SCALE_DPS      (2000.0f / 32768.0f)  // deg/s per LSB
#define GYRO_DEADZONE_DPS   2.5f     // compile-time default, overridden by config
#define GYRO_SMOOTH_DIV     4.0f     // one-pole low-pass (bigger = smoother)
#define GYRO_ACCEL_DIV      16.0f    // slower low-pass for the gravity direction
// Yaw/pitch direction are profile flags (FW_FLAG_YAW_INVERT / PITCH_INVERT);
// the signs below are the defaults that those flags flip from.
#define GYRO_YAW_SIGN       (-1.0f)  // flip to +1 if yaw is inverted
#define GYRO_PITCH_SIGN     (+1.0f)  // flip to -1 if pitch is inverted

// --- Runtime-tunable output rate -----------------------------------------
// These start from the profile (fw_config) and can still be changed live with
// the trim chord, which is handy while dialling a profile in.
//   gyro gain  = right-stick counts per deg/s        (bigger = faster turn)
//   pad gain   = stick fraction per pad-width/second (bigger = faster turn)
#define GYRO_GAIN_MIN       20.0f
#define GYRO_GAIN_MAX       640.0f
#define PAD_GAIN_MIN        0.02f
#define PAD_GAIN_MAX        2.0f
#define TRIM_STEP_GYRO      1.05f    // multiplier per repeat tick
#define TRIM_STEP_PAD       1.10f
#define TRIM_REPEAT_US      40000u   // one adjustment per 40 ms while held
#define TRIM_HOLD_US        250000u  // chord must be held this long to engage

// Steam Controller button bits (SDL TritonButtons) used by the built-in chords.
// The user-facing mapping table lives in fw_config->btn_map; these fixed bits
// are only for the trim and bootloader chords, so a remap can never break them.
#define SC_BTN_A            0x00000001u
#define SC_BTN_B            0x00000002u
#define SC_BTN_X            0x00000004u
#define SC_BTN_Y            0x00000008u
#define SC_BTN_R3           0x00000020u
#define SC_BTN_VIEW         0x00000040u   // right small centre button
#define SC_BTN_R4           0x00000080u   // right back grip, upper
#define SC_BTN_R5           0x00000100u   // right back grip, lower
#define SC_BTN_RB           0x00000200u
#define SC_BTN_MENU         0x00004000u   // left small centre button
#define SC_BTN_L3           0x00008000u
#define SC_BTN_STEAM        0x00010000u   // "..."
#define SC_BTN_L4           0x00020000u   // left back grip, upper
#define SC_BTN_L5           0x00040000u   // left back grip, lower
#define SC_BTN_LB           0x00080000u
// Digital "trigger fully pressed" bits, set by the controller at the end of each
// trigger's stroke. SDL calls them clicks, but the 2026 controller has no
// physical click - the firmware derives the bit from the analog position. That
// makes it an independent, always-present proof of a full pull, unlike the
// lizard-mode mouse bits.
#define SC_BTN_RT_FULL     0x00800000u
#define SC_BTN_LT_FULL     0x08000000u
// D-pad bits in the same 2026 (SDL TritonButtons) order as the profile map.
#define SC_BTN_DPAD_DOWN   0x00000400u
#define SC_BTN_DPAD_RIGHT  0x00000800u
#define SC_BTN_DPAD_LEFT   0x00001000u
#define SC_BTN_DPAD_UP     0x00002000u

// Trigger rest offsets come from the profile (per-unit calibration).
// Top-of-travel latch: see trig_to_u8 / TRIG_FULL_ON.
#define TRIG_FULL_ON        247
#define TRIG_FULL_OFF       235
#define TRIG_LATCH_HOLD     3      // reports below the band before release (~12 ms)

static float gyro_yaw_gain;          // set from the profile at boot
static float gyro_pitch_gain;
// The 2026 derives yaw by projecting the gyro onto gravity, which follows the
// controller's roll. The 2015's accelerometer is too noisy for that (it swings
// thousands of LSB while the controller is merely rotating), so its yaw comes
// straight from gyro Z, as sc-controller does. Set at mount.
static bool  gyro_yaw_project = true;
// Falling-edge guard on the triggers. Kept up here because the once-a-second
// diagnostic line prints its state. See trig_guard_apply for the reasoning.
static bool trig_guard = true;       // runtime toggle: 't' on the console
// SC handshake helpers, forward-declared because the diagnostic console (further
// down) can send one on demand and toggle the aggressive variant.
static bool hs_aggressive;
// The controller wants the report ID INSIDE the data stage: 64 bytes total,
// first byte 0x01. Verified from a Windows host with hidapi (the call SDL
// makes): 64 bytes with the ID first returns OK, the same payload without the
// ID (63 bytes) returns error. That single byte is why every handshake this
// project sent was STALLed.
static bool hs_incl_id = true;   // 'i' toggles (diagnostic)
static uint8_t hs_id = 0x01;     // report ID (adopted from the probe)
static uint16_t hs_len = 63;     // payload bytes after the ID; 'l' cycles 63/64/65
static volatile uint8_t dd_state;   // descriptor pull state (0 = idle)
static volatile bool dd_pending;    // pull requested, waiting for the console
// Handshake plumbing shared with the descriptor/interface sweep (below).
static uint8_t hs_itf = 0xFFu;   // interface that accepts it (0xFF = unknown)
static void hs_send(uint8_t itf_num, tuh_xfer_cb_t cb);
static uint8_t hs_resolve_itf(void);
static volatile bool kp_want;    // 'k' control-request probe running
#if CFG_TUD_CDC
static uint8_t hs_sweep_itf;
static void hs_sweep_cb(tuh_xfer_t *xfer);
#endif
static void send_handshake_to_sc(void);
// SET_REPORT result, from our own control transfer so the failure CODE is
// visible: 0 = success, 1 = failed, 2 = stalled.
static volatile uint8_t  hs_last_rc = 0xFFu;
static volatile uint32_t hs_ok_n, hs_fail_n;
static volatile bool     hs_busy;
// Feature reports declared by the controller's own HID report descriptor. Read
// at mount so the handshake length and report ID come from the device instead
// of from a guess (the guess was stalling 100 % of the time).
#if CFG_TUD_CDC
static volatile bool desc_pending;
static uint8_t  feat_n;
static uint8_t  feat_id[6];
static uint16_t feat_bits[6];
static uint8_t  desc_itf_num, desc_class, desc_sub, desc_proto;
static uint16_t desc_len_seen;
#endif
static float gyro_deadzone_dps = GYRO_DEADZONE_DPS;
static float gyro_smooth_div = GYRO_SMOOTH_DIV;
// Per-pad tuning and state live next to the pad mapper below.

// The gyro can be gated so it only drives the stick while a trigger is held
// (either one, or both); the right pad never gates it. Both the gate and the
// threshold come from the profile.
#define GYRO_CAL_SAMPLES    128u     // ~0.5 s of *consecutive still* samples
#define GYRO_CAL_DELTA_LSB  40.0f    // sample-to-sample jump that means "moving"
#define GYRO_CAL_STILL_LSB  600.0f   // absolute cap: > ~37 deg/s is not rest
#define GYRO_TRACK_LSB      400.0f   // auto-centre gate: treat as "at rest"
#define GYRO_TRACK_RATE     0.0006f  // bias drift per sample (~7 s at 248 Hz)

// Per-model overrides, set at mount. The 2015's IMU is noisier (40+ LSB jumps
// at rest are normal, so calibration never completed) and its trackpads report
// a coarser position, which mouse-mode differentiation turns into saturation.
static float   gyro_cal_delta   = GYRO_CAL_DELTA_LSB;
static uint8_t gyro_cal_samples = GYRO_CAL_SAMPLES;
static bool    pad_is_2015;               // coarser pads: calmer mouse output

static bool     gyro_cal_done;
static uint16_t gyro_cal_n;
static float    gyro_cal_sum[3];
static float    accel_cal_sum[3];
static float    gyro_bias[3];
static float    gyro_lpf[3];
static float    accel_lpf[3];
static float    gyro_prev[3];      // previous raw sample (stillness detector)
static bool     gyro_prev_valid;

// Post-deadzone angular rates (deg/s), published for the diagnostic log.
static float    gyro_last_yaw_dps;
static float    gyro_last_pitch_dps;
// True when the trigger gate is currently letting the gyro drive the stick.
static bool     gyro_last_live;
// Raw trigger values from the most recent report (diagnostic log).
static int16_t  trig_last_l, trig_last_r;
static uint8_t  trig_out_l,  trig_out_r;   // mapped 0..255 (after the latch)
// Back-grip bitfield: 1=R4 2=R5 4=L4 8=L5 (diagnostic log).
static uint8_t  grip_last;
// Raw Steam Controller button word and trim-chord state (diagnostic log).
static uint32_t btn_last;
static uint8_t  trim_state;   // bit0 = gyro chord, bit1 = pad chord
// Set when a calibration window completes, so the log can confirm the new bias.
static bool     gyro_zeroed_evt;
// Clone-packet rejection (see gyro_to_stick): the controller sometimes repeats
// the previous IMU sample in a fresh state report. Applying the low-pass to the
// same sample twice makes the output hiccup, which Valve fixed client-side in
// May 2026 by ignoring those reports. Track the last timestamp and the output
// it produced, and cap the run so a stuck timestamp cannot freeze the gyro.
static uint32_t gyro_last_ts;
static bool     gyro_ts_valid;
static uint8_t  gyro_clone_run;
static int16_t  gyro_out_last[2];
static volatile uint32_t diag_clones;   // clone samples skipped (diagnostic)
// core0 sets this when the user presses 'c' on the CDC console (core1 consumes).
static volatile bool gyro_recal_req;
// core1 sets this when the LB+RB+Steam chord (or 'b' on the console) asks for
// the ROM USB bootloader; core0 acts on it in the main loop.
static volatile bool boot_requested;

static inline int16_t rd_s16(const uint8_t *r, int o) {
  return (int16_t)(r[o] | (r[o + 1] << 8));
}

static inline void wr_s16(uint8_t *r, int o, int16_t v) {
  r[o]     = (uint8_t)((uint16_t)v & 0xffu);
  r[o + 1] = (uint8_t)((uint16_t)v >> 8);
}

// Deadzone + gain + clamp for one axis.
static int16_t gyro_rate_to_stick(float dps, float gain) {
  float const a = (dps < 0.0f) ? -dps : dps;
  float const dz = gyro_deadzone_dps;
  if (a <= dz) return 0;
  float const over = a - dz;
  // Ramp the gain in across the first deadzone-width above the edge. Without
  // this the stick jumps by hundreds of counts the instant noise crosses the
  // threshold, which reads as a twitch at centre.
  float t = (dz > 0.0f) ? over / dz : 1.0f;
  if (t > 1.0f) t = 1.0f;
  float m = over * gain * (0.35f + 0.65f * t);
  if (m > 32767.0f) m = 32767.0f;
  return (int16_t)((dps < 0.0f) ? -m : m);
}

static void gyro_cal_reset(void) {
  gyro_cal_done   = false;
  gyro_cal_n      = 0;
  gyro_prev_valid = false;
  gyro_ts_valid   = false;
  gyro_clone_run  = 0;
  for (int i = 0; i < 3; i++) {
    gyro_cal_sum[i]  = 0.0f;
    accel_cal_sum[i] = 0.0f;
  }
}

// Produce stick offsets from the IMU block. Called once per report on core1.
static void gyro_to_stick(const uint8_t *report, int16_t *out_x, int16_t *out_y) {
  *out_x = 0;
  *out_y = 0;

  // A "clone" report repeats the previous IMU timestamp, so it carries no new
  // motion. Feed it through the filter and the same sample is smoothed twice;
  // with a variable host poll rate that shows up as gyro micro-stutter. Reuse
  // the previous result instead, up to a few in a row (a stuck timestamp must
  // not freeze the gyro).
  uint32_t const imu_ts = (uint32_t)report[30] | ((uint32_t)report[31] << 8) |
                          ((uint32_t)report[32] << 16) | ((uint32_t)report[33] << 24);
  if (!gyro_recal_req && imu_ts != 0u && gyro_ts_valid &&
      imu_ts == gyro_last_ts && gyro_clone_run < 4u) {
    gyro_clone_run++;
    diag_clones++;
    *out_x = gyro_out_last[0];
    *out_y = gyro_out_last[1];
    return;
  }
  gyro_clone_run = 0;
  if (imu_ts != 0u) {
    gyro_last_ts = imu_ts;
    gyro_ts_valid = true;
  }

  float const g[3] = {
    (float)rd_s16(report, 40),  // gyro X -> pitch axis
    (float)rd_s16(report, 42),  // gyro Y
    (float)rd_s16(report, 44),  // gyro Z
  };
  float const a[3] = {
    (float)rd_s16(report, 34),  // accel X
    (float)rd_s16(report, 36),  // accel Y
    (float)rd_s16(report, 38),  // accel Z
  };

  if (gyro_recal_req) {          // 'c' pressed on the console
    gyro_recal_req = false;
    gyro_cal_reset();
  }

  // Calibration: average GYRO_CAL_SAMPLES consecutive samples that look still.
  // The controller is usually still *moving* when it is first plugged in, so a
  // fixed window straight after mount bakes a large offset into the bias and
  // the stick then sits off-centre forever. Instead, reject any window that
  // contains motion and start over until the user holds still.
  //
  // "Still" is decided from sample-to-sample change rather than absolute
  // magnitude, because the gyro's own zero-rate offset can be large: a
  // constant bias passes this test, a rotation does not.
  if (!gyro_cal_done) {
    // Nothing drives the stick until the bias is known; keep the clone cache
    // consistent with that so a repeated sample cannot replay an old output.
    gyro_out_last[0] = 0;
    gyro_out_last[1] = 0;
    bool still = true;
    if (gyro_prev_valid) {
      for (int i = 0; i < 3; i++) {
        float const d = g[i] - gyro_prev[i];
        if (d > gyro_cal_delta || d < -gyro_cal_delta) still = false;
      }
    } else {
      gyro_prev_valid = true;
    }
    for (int i = 0; i < 3; i++) gyro_prev[i] = g[i];

    float const gmag2 = g[0]*g[0] + g[1]*g[1] + g[2]*g[2];
    float const amag2 = a[0]*a[0] + a[1]*a[1] + a[2]*a[2];
    // accel magnitude must be 0.8..1.2 g (13107..19661 LSB), i.e. not in
    // freefall and not being shoved.
    if (!still || gmag2 > GYRO_CAL_STILL_LSB * GYRO_CAL_STILL_LSB ||
        amag2 < 171966464.0f || amag2 > 386547056.0f) {
      gyro_cal_n = 0;
      for (int i = 0; i < 3; i++) {
        gyro_cal_sum[i]  = 0.0f;
        accel_cal_sum[i] = 0.0f;
      }
      return;
    }
    for (int i = 0; i < 3; i++) {
      gyro_cal_sum[i]  += g[i];
      accel_cal_sum[i] += a[i];
    }
    if (++gyro_cal_n >= gyro_cal_samples) {
      for (int i = 0; i < 3; i++) {
        gyro_bias[i] = gyro_cal_sum[i]  / (float)gyro_cal_samples;
        gyro_lpf[i]  = gyro_bias[i];
        accel_lpf[i] = accel_cal_sum[i] / (float)GYRO_CAL_SAMPLES;
      }
      gyro_cal_done    = true;
      gyro_zeroed_evt  = true;
    }
    return;
  }

  for (int i = 0; i < 3; i++) {
    gyro_lpf[i]  += (g[i] - gyro_lpf[i]) / gyro_smooth_div;
    accel_lpf[i] += (a[i] - accel_lpf[i]) / GYRO_ACCEL_DIV;
  }

  // Slow auto-centre: while the controller looks stationary, let the bias
  // follow the measured rate so any residual offset decays away instead of
  // holding the stick off-centre. The gate is wide enough to recover from a
  // poor initial calibration, and slow enough not to eat deliberate motion.
  for (int i = 0; i < 3; i++) {
    float const d = gyro_lpf[i] - gyro_bias[i];
    if (d < GYRO_TRACK_LSB && d > -GYRO_TRACK_LSB) gyro_bias[i] += d * GYRO_TRACK_RATE;
  }

  // Gravity direction in body frame (accelerometer reads +1 g along "up").
  float const ax = accel_lpf[0], ay = accel_lpf[1], az = accel_lpf[2];
  float const an2 = ax*ax + ay*ay + az*az;

  float yaw_rate;
  if (gyro_yaw_project && an2 > 1000000.0f) {   // |accel| > 1000 LSB: trust it
    float const inv = 1.0f / sqrtf(an2);
    yaw_rate = ((gyro_lpf[0] - gyro_bias[0]) * ax +
                (gyro_lpf[1] - gyro_bias[1]) * ay +
                (gyro_lpf[2] - gyro_bias[2]) * az) * inv;
  } else {
    yaw_rate = gyro_lpf[2] - gyro_bias[2];   // body Z (2015, or no accel)
  }
  float const pitch_rate = gyro_lpf[0] - gyro_bias[0];

  float const yaw_sign   = (fw_config->flags & FW_FLAG_YAW_INVERT)   ? +1.0f : GYRO_YAW_SIGN;
  float const pitch_sign = (fw_config->flags & FW_FLAG_PITCH_INVERT) ? -1.0f : GYRO_PITCH_SIGN;
  float const yaw   = yaw_rate   * GYRO_SCALE_DPS * yaw_sign;
  float const pitch = pitch_rate * GYRO_SCALE_DPS * pitch_sign;

  gyro_last_yaw_dps   = yaw;
  gyro_last_pitch_dps = pitch;

  *out_x = gyro_rate_to_stick(yaw,   gyro_yaw_gain);
  *out_y = gyro_rate_to_stick(pitch, gyro_pitch_gain);
  gyro_out_last[0] = *out_x;
  gyro_out_last[1] = *out_y;
}

//--------------------------------------------------------------------
// M1: Steam Controller trackpads -> sticks
//   right pad -> right stick (aiming)   left pad -> left stick (movement)
//--------------------------------------------------------------------
// TritonMTUFull_t pad block (report indices include the 0x42 report ID, which
// is byte 0; SDL overlays its struct at byte 1):
//   [18..19] left  pad X (s16)  [20..21] left  pad Y (s16)  [22..23] left  pressure (u16)
//   [24..25] right pad X (s16)  [26..27] right pad Y (s16)  [28..29] right pressure (u16)
//
// buttons bits (SDL TritonButtons):
//   0x00200000  right pad touched      0x00400000  right pad clicked
//   0x02000000  left  pad touched      0x04000000  left  pad clicked
//
// Pad axes per SDL: X positive = right, Y positive = up (away from the user).
// Both already match stick convention, and the pad centre is (0,0).
//
// Two mapping modes per pad, switchable at runtime on the CDC console:
//   ABS   pad position -> stick deflection. Hold a direction and the view
//         keeps turning; lifting the thumb springs the stick back to centre.
//   MOUSE finger velocity -> stick deflection. The view moves while the thumb
//         moves and stops when it stops (mouse-like), springing back to centre.
#define PAD_TO_STICK        1
#define PAD_MODE_ABS        1
#define PAD_MODE_MOUSE      2
#define PAD_MODE_OFF        0

#define PAD_DEADZONE        0.08f    // radial, as a fraction of the half-range
#define PAD_EXPONENT        1.6f     // response curve on the magnitude
#define PAD_ATTACK_TAU      0.010f   // s, smoothing while the finger is moving
#define PAD_RELEASE_TAU     0.035f   // s, spring back once the finger lifts
// Reports to ignore after every touch-down. The pad's first positions after
// contact are unreliable (the point jumps from 0 to where the thumb landed
// while pressure ramps) and the settling drift decays over ~50 ms, which MOUSE
// mode differentiates into a spike. 10 reports is ~40 ms.
#define PAD_WARM_SAMPLES    10
// Speed gate for MOUSE mode, in pad-widths per second (1 = ~30 mm/s). The
// profile supplies both ends; this comment explains why it exists.
//
// The pad's reported centroid drifts ~150 counts per report (~1.1 pad-widths/s)
// even with a still thumb, and at the stock gain that creep alone is 30-40 % of
// stick in a random direction. Below the gate the output is exactly zero; above
// it the response is the FULL original gain, not a reduced one.
//
// The first attempt subtracted the deadzone from the speed, which made the pad
// feel sticky: it removed a constant amount of velocity, so the whole middle of
// the range paid for it. Gating leaves everything above the threshold untouched.
// Two levels give hysteresis so the output cannot chatter on the boundary.

#define PAD_TOUCH_RIGHT     0x00200000u
#define PAD_TOUCH_LEFT      0x02000000u

// One pad's tuning, pushed in from the profile by config_apply(). The report
// offsets and the touch bit are fixed by the Triton layout.
typedef struct {
  volatile uint8_t mode;  // PAD_MODE_*; volatile so the CDC console can change it
  float    gain;          // stick fraction per pad-width/s (MOUSE)
  float    max_step;      // per-sample cap on normalised movement
  float    smooth_div;    // one-pole divisor on the position, 1 = raw
  float    gate_lo;       // MOUSE speed gate, pad-widths/s
  float    gate_hi;
  uint16_t x_off;         // report byte offset of the X axis
  uint16_t y_off;
  uint32_t touch_bit;     // SC button bit that means "finger down"
} pad_cfg_t;

// One pad's runtime state. pad_r drives the right stick, pad_l the left stick.
// Nothing is shared, so the two pads cannot interfere with each other.
typedef struct {
  uint8_t mode_seen;
  float   pos_lpf[2];     // low-passed pad position
  bool    pos_valid;
  float   out[2];         // smoothed stick output, -1..1
  float   prev[2];        // previous pad position, for MOUSE mode
  bool    prev_valid;
  uint8_t warm;           // reports left to ignore after touch-down
  bool    prev_touched;
  bool    gate;           // MOUSE mode: past the speed gate (with hysteresis)
  bool    touch_bit_seen; // has the touch bit ever read set?
  // Last values, published for the diagnostic log.
  int16_t last_x, last_y;
  int16_t last_rawx, last_rawy;
  bool    last_touched;
} pad_state_t;

static pad_cfg_t pad_cfg_r = { .x_off = 24, .y_off = 26,
                               .touch_bit = PAD_TOUCH_RIGHT };
static pad_cfg_t pad_cfg_l = { .x_off = 18, .y_off = 20,
                               .touch_bit = PAD_TOUCH_LEFT };
static pad_state_t pad_r, pad_l;

// Push the profile into the runtime variables. Called once from main(), on
// core0, before core1 starts using them.
static void config_apply(void) {
  gyro_yaw_gain      = (float)fw_config->gyro_yaw_gain;
  gyro_pitch_gain    = (float)fw_config->gyro_pitch_gain;
  gyro_deadzone_dps  = (float)fw_config->gyro_deadzone_x10 / 10.0f;
  gyro_smooth_div    = (float)fw_config->gyro_smooth;
  pad_cfg_r.mode       = fw_config->pad_mode;
  pad_cfg_r.gain       = (float)fw_config->pad_gain_x100 / 100.0f;
  pad_cfg_r.max_step   = (float)fw_config->pad_max_step_x1000 / 1000.0f;
  pad_cfg_r.smooth_div = (float)fw_config->pad_smooth;
  pad_cfg_r.gate_lo    = (float)fw_config->pad_vel_gate_lo_x100 / 100.0f;
  pad_cfg_r.gate_hi    = (float)fw_config->pad_vel_gate_hi_x100 / 100.0f;

  pad_cfg_l.mode       = fw_config->pad_l_mode;
  pad_cfg_l.gain       = (float)fw_config->pad_l_gain_x100 / 100.0f;
  pad_cfg_l.max_step   = (float)fw_config->pad_l_max_step_x1000 / 1000.0f;
  pad_cfg_l.smooth_div = (float)fw_config->pad_l_smooth;
  pad_cfg_l.gate_lo    = (float)fw_config->pad_l_vel_gate_lo_x100 / 100.0f;
  pad_cfg_l.gate_hi    = (float)fw_config->pad_l_vel_gate_hi_x100 / 100.0f;
}

// Map one trackpad onto one stick. Called once per report for each pad.
// Output is added to that stick and is independent of the gyro gate: a pad
// never enables or disables the gyro.
static void pad_to_stick(const pad_cfg_t *cfg, pad_state_t *st,
                         const uint8_t *report, uint32_t buttons,
                         int16_t *out_x, int16_t *out_y) {
  float const dt = 1.0f / 248.0f;

  st->last_rawx = rd_s16(report, cfg->x_off);
  st->last_rawy = rd_s16(report, cfg->y_off);
  // The touch bit is authoritative, but only once we have seen it work: if this
  // controller never sets it the pad would look untouched forever and produce no
  // output at all. So the "non-zero position means touched" fallback is used
  // only until the bit has been observed set once - after that, trusting it
  // exclusively is what makes touch-down detection (and the warm-up below)
  // reliable even if the pad keeps reporting a stale position after a lift.
  bool const touch_bit = (buttons & cfg->touch_bit) != 0;
  if (touch_bit) st->touch_bit_seen = true;
  st->last_touched = touch_bit ||
                     (!st->touch_bit_seen && cfg->mode == PAD_MODE_MOUSE &&
                      (st->last_rawx != 0 || st->last_rawy != 0));

  // Touch-down guard. The first reports after contact carry an unreliable
  // position: the point jumps from 0 to where the thumb landed while pressure
  // is still ramping, and MOUSE mode differentiates that into a full-scale
  // one-frame spike (the step clamp is far too loose to catch it: 0.08 per
  // 4 ms is already 20 units/s). So on every touch-down: drop the residual
  // output, restart the derivative, and ignore PAD_WARM_SAMPLES reports.
  if (st->last_touched && !st->prev_touched) {
    st->warm       = PAD_WARM_SAMPLES;
    st->out[0]     = st->out[1] = 0.0f;
    st->prev_valid = false;
    st->pos_valid  = false;
    st->gate       = false;
  }
  st->prev_touched = st->last_touched;
  bool const pad_warm_now = st->warm > 0u;
  if (pad_warm_now) st->warm--;

  // Reset the derivative state when the mode changes so MOUSE mode cannot
  // differentiate across a mode switch and fire a spike.
  if (cfg->mode != st->mode_seen) {
    st->mode_seen  = cfg->mode;
    st->prev_valid = false;
    st->pos_valid  = false;
    st->out[0] = st->out[1] = 0.0f;
  }

  if (cfg->mode == PAD_MODE_OFF) {
    st->out[0] = st->out[1] = 0.0f;
    st->prev_valid = false;
    *out_x = st->last_x = 0;
    *out_y = st->last_y = 0;
    return;
  }

  // Normalise to -1..1.
  float px = (float)st->last_rawx / 32768.0f;
  float py = (float)st->last_rawy / 32768.0f;
  // MOUSE mode differentiates the position, which turns the finite resolution
  // of the pad into velocity jitter. A light low-pass on the position first
  // (strength from the profile) removes most of that shimmer. The 2015's pads
  // report a coarser position, so they get a stronger filter and half the
  // mouse gain; without it any small movement saturates the stick.
  float sdiv = cfg->smooth_div;
  float gain_scale = 1.0f;
  if (pad_is_2015 && cfg->mode == PAD_MODE_MOUSE) {
    sdiv *= 4.0f;
    gain_scale = 0.35f;
  }
  if (sdiv > 1.0f) {
    if (!st->pos_valid) {
      st->pos_lpf[0] = px;
      st->pos_lpf[1] = py;
      st->pos_valid = true;
    } else {
      st->pos_lpf[0] += (px - st->pos_lpf[0]) / sdiv;
      st->pos_lpf[1] += (py - st->pos_lpf[1]) / sdiv;
    }
    px = st->pos_lpf[0];
    py = st->pos_lpf[1];
  } else {
    st->pos_valid = false;
  }

  float tx = 0.0f, ty = 0.0f;
  float tau;

  if (cfg->mode == PAD_MODE_ABS) {
    if (st->last_touched && !pad_warm_now) {
      // Radial deadzone so the centre is quiet, then a curve on the magnitude
      // so small deliberate movements stay precise.
      float const mag = sqrtf(px * px + py * py);
      if (mag > PAD_DEADZONE) {
        float m = (mag - PAD_DEADZONE) / (1.0f - PAD_DEADZONE);
        if (m > 1.0f) m = 1.0f;
        m = powf(m, PAD_EXPONENT);
        tx = px / mag * m;
        ty = py / mag * m;
      }
    }
    tau = (st->last_touched && !pad_warm_now) ? PAD_ATTACK_TAU : PAD_RELEASE_TAU;
  } else {  // PAD_MODE_MOUSE
    if (st->last_touched) {
      if (!pad_warm_now && st->prev_valid) {
        // Clamp the per-sample step so a jump from "no position" to a real one
        // (or a re-touch somewhere else) cannot fire a huge one-frame spike.
        float dx = px - st->prev[0];
        float dy = py - st->prev[1];
        if (dx >  cfg->max_step) dx =  cfg->max_step;
        if (dx < -cfg->max_step) dx = -cfg->max_step;
        if (dy >  cfg->max_step) dy =  cfg->max_step;
        if (dy < -cfg->max_step) dy = -cfg->max_step;
        // Speed in pad-widths per second, gated rather than subtracted: the
        // pad's centroid creep is silenced, and anything above the gate gets
        // the untouched gain.
        float vx = dx / dt;
        float vy = dy / dt;
        float const vm = sqrtf(vx * vx + vy * vy);
        if (cfg->gate_hi > 0.0f) {
          if (vm > cfg->gate_hi) {
            st->gate = true;
          } else if (vm < cfg->gate_lo) {
            st->gate = false;
          }
        } else {
          st->gate = true;          // profile disabled the gate
        }
        if (!st->gate) {
          vx = 0.0f;
          vy = 0.0f;
        }
        tx = vx * cfg->gain * gain_scale;
        ty = vy * cfg->gain * gain_scale;
        if (tx >  1.0f) tx =  1.0f;
        if (tx < -1.0f) tx = -1.0f;
        if (ty >  1.0f) ty =  1.0f;
        if (ty < -1.0f) ty = -1.0f;
      }
      st->prev[0] = px;
      st->prev[1] = py;
      st->prev_valid = true;
    } else {
      st->prev_valid = false;
      st->pos_valid  = false;
      st->gate       = false;
    }
    tau = PAD_ATTACK_TAU;
  }

  float k = dt / tau;
  if (k > 1.0f) k = 1.0f;
  st->out[0] += (tx - st->out[0]) * k;
  st->out[1] += (ty - st->out[1]) * k;

  int32_t sx = (int32_t)(st->out[0] * 32767.0f);
  int32_t sy = (int32_t)(st->out[1] * 32767.0f);
  if (sx >  32767) sx =  32767;
  if (sx < -32768) sx = -32768;
  if (sy >  32767) sy =  32767;
  if (sy < -32768) sy = -32768;
  *out_x = st->last_x = (int16_t)sx;
  *out_y = st->last_y = (int16_t)sy;
}

//--------------------------------------------------------------------
// Steam Controller host-side state (core1). Declared up here because the
// diagnostic summary prints which interface actually carries the state
// reports, and whether the handshake is aimed at the same one.
//--------------------------------------------------------------------
static uint8_t sc_dev;                 // SC HID device address
static uint8_t sc_itf;                 // SC HID instance we talk to
static bool    sc_mounted;             // SC (28DE:1302 / 28DE:1142) HID interface mounted
// Which controller is on the other end. Most of the pipeline is shared; the
// report parser, the handshake and the haptics are not.
enum { SC_MODEL_NONE = 0, SC_MODEL_TRITON, SC_MODEL_2015 };
static uint8_t sc_model;
// Mount churn is the signature of a power problem: if the controller browns out
// under sustained haptics it re-enumerates, and the state stream restarts.
static volatile uint32_t sc_mount_n, sc_umount_n;

//--------------------------------------------------------------------
// Lizard-mode mouse state (report 0x40). Available in EVERY build, because the
// trigger guard uses these bits as the authority on "still pressed" - in lizard
// mode the triggers are mouse buttons, and those bits never glitch even when
// the analog fields in the state report do.
//--------------------------------------------------------------------
static uint8_t  o40_btn;               // last mouse button byte
static uint8_t  mb_rt_bit = 0x01;      // bit for the right trigger (learned)
static uint8_t  mb_lt_bit = 0x02;      // bit for the left trigger (learned)
static bool     mb_rt_known, mb_lt_known;
static bool     mb_rt_down, mb_lt_down;

//--------------------------------------------------------------------
// Rumble counters (core1 writes, core0's console reads)
//--------------------------------------------------------------------
// Declared up here because the CDC console prints them, and the console code
// sits above the rest of the cross-core state.
static volatile uint32_t rumble_ok_n;      // output reports accepted by the SC
static volatile uint32_t rumble_fail_n;    // rejected (no OUT EP / send failed)
static volatile uint32_t rumble_rx_n;      // X360 OUT packets seen from the host
static volatile uint8_t  rumble_last_big, rumble_last_small;
static volatile uint32_t rumble_test_until_ms;  // CDC 'R' pulse; 0 = idle
static volatile bool     rumble_stress;    // CDC 'M': game-rate OUT flood
// Host -> controller rumble values. Declared up here because the console keys
// ('R', 'M') publish them and the console sits above the rest of the state.
static volatile uint8_t sc_rumble_big;            // X360 low-freq  (0..255)
static volatile uint8_t sc_rumble_small;          // X360 high-freq (0..255)
static volatile bool    rumble_changed;
// Non-zero rumble currently being driven. Declared here because the trigger
// diagnostics report whether a collapse happened while haptics were active.
static bool rumble_active;

//--------------------------------------------------------------------
// 2015 command channel (every build)
//
// The 2015's gamepad interface declares a 64-byte vendor input and a 64-byte
// vendor output report - no feature report, and no report IDs. The command
// therefore goes at byte 0 of a plain 64-byte SET_REPORT data stage; the
// 0x00-prefixed form used for the 2026 is ACKed and discarded here.
//--------------------------------------------------------------------
static bool    sc2015_init_busy;
static volatile uint8_t sc2015_last_rc;
// Bring-up state machine. The controller ignores (ACKs but discards) settings
// written before it starts streaming, and its stored config can be reverted
// between sessions, so the packet is sent after the first state report and
// repeated until the IMU actually produces data.
static uint8_t  sc2015_phase;      // 0 idle, 1 clear maps, 2 configure, 3 observe
static uint8_t  sc2015_try;        // configure attempts so far
static uint32_t sc2015_next_ms;
static bool     sc2015_imu_ok;     // a report carried non-zero accel/gyro
static bool     sc2015_seen_state; // at least one state report arrived
static bool     sc2015_haptics_done; // autonomous haptics disabled
static uint8_t  sc2015_mode;       // IMU mode value in the last packet
// IMU mode values to try: 0x1C = gyro|accel|quat, 0x18 = gyro|accel,
// 0x14 = gyro|quat. Which one this firmware accepts has varied between sessions.
static const uint8_t sc2015_imu_modes[3] = { 0x1c, 0x18, 0x14 };
#define SC2015_CFG_TRIES 6u

static void sc2015_arm(void) {
  sc2015_phase     = 1u;
  sc2015_try       = 0u;
  sc2015_imu_ok    = false;
  sc2015_seen_state = false;
  sc2015_haptics_done = false;
  sc2015_next_ms   = 0u;
  sc2015_mode      = 0u;
}

static void sc2015_init_complete(tuh_xfer_t *x) {
  sc2015_last_rc = (uint8_t)x->result;
  sc2015_init_busy = false;
#if CFG_TUD_CDC
  if (tud_cdc_connected()) {
    char b[72];
    int n = snprintf(b, sizeof(b), "\r-- 2015 cfg phase %u mode=%02x rc=%u\r\n",
                     (unsigned)sc2015_phase, (unsigned)sc2015_mode,
                     (unsigned)sc2015_last_rc);
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
#endif
}

static void sc2015_send(const uint8_t *cmd, uint8_t n) {
  static uint8_t buf[64];
  static tusb_control_request_t req;
  uint8_t itf_num = sc_itf;
  tuh_itf_info_t info;
  if (tuh_hid_itf_get_info(sc_dev, sc_itf, &info)) {
    itf_num = info.desc.bInterfaceNumber;
  }

  memset(buf, 0, sizeof(buf));
  memcpy(buf, cmd, (n > 64u) ? 64u : n);

  memset(&req, 0, sizeof(req));
  req.bmRequestType_bit.recipient = TUSB_REQ_RCPT_INTERFACE;
  req.bmRequestType_bit.type      = TUSB_REQ_TYPE_CLASS;
  req.bmRequestType_bit.direction = TUSB_DIR_OUT;
  req.bRequest = HID_REQ_CONTROL_SET_REPORT;
  req.wValue   = tu_htole16((uint16_t)(HID_REPORT_TYPE_FEATURE << 8));
  req.wIndex   = tu_htole16((uint16_t)itf_num);
  req.wLength  = tu_htole16(64);

  tuh_xfer_t xfer;
  memset(&xfer, 0, sizeof(xfer));
  xfer.daddr       = sc_dev;
  xfer.setup       = &req;
  xfer.buffer      = buf;
  xfer.complete_cb = sc2015_init_complete;
  if (tuh_control_xfer(&xfer)) {
    sc2015_init_busy = true;
  } else {
    sc2015_init_complete(&xfer);
  }
}

//--------------------------------------------------------------------
// M1-DIAG: CDC logging (core1 only; the device-side stack on core0 owns tud_task)
//--------------------------------------------------------------------
#if CFG_TUD_CDC
// Two output modes:
//   LIVE (default) - one fixed-width line, rewritten in place with a bare '\r',
//                    so you can press buttons and watch the numbers change
//                    without the screen scrolling.
//   SCROLL         - the detailed one-line-per-sample log.
#define DIAG_LOG_EVERY   16   // scroll mode: ~15 lines/s at 248 Hz
#define DIAG_LIVE_EVERY  4    // live mode:   ~62 updates/s
#define DIAG_LIVE_WIDTH  84   // pad every live line to this width to erase leftovers
// 1 = the old full hex dump + every decoded field (field-discovery mode).
// 0 = the bar-graph / live views.
#define DIAG_VERBOSE     0

static uint32_t diag_seq = 0;              // logged-line counter (core1)
static uint32_t diag_log_div = 0;          // report divider (core1)
static volatile uint32_t diag_reports = 0; // every 0x42 report seen (core1 -> core0)

// Peaks since boot / last 'z', so a single capture reveals the real travel of
// the triggers and the real usable range of the right trackpad.
static volatile uint16_t tpk_l, tpk_r;     // raw trigger peaks
static volatile uint16_t ppk_x, ppk_y;     // |right pad| peaks
static volatile uint16_t lpk_x, lpk_y;     // |left pad| peaks
static volatile uint16_t opk_x, opk_y;     // |pad contribution to the stick| peaks
static uint16_t rt_drop_n, rt_drop_lt_n;   // sudden RT collapses (total / while LT held)
static uint16_t rt_drop_hs;                 // ... and within 200 ms of a handshake
static uint16_t rt_drop_rumble_n;           // ... and while an SC output report was active
#if CFG_TUD_CDC
// A "bounce" is a fast drop followed by a fast recovery: the signature of a
// sensor glitch, as opposed to a finger actually releasing the trigger.
static int16_t  rt_ring[4];
static uint8_t  rt_ring_i;
static uint16_t rt_bounce_n;
// Sharp dips from a HIGH hold. This is the haptic-shake test: hold the trigger
// just short of full travel (where it is free to move) and turn on 'M'; if this
// counter climbs, the actuators are moving the trigger, not the transport.
static uint16_t rt_dip_n;
static int16_t  rt_dip_prev;
#endif

// RT dropout forensics. A collapse is only interesting if it RECOVERS, because
// a real finger release stays at zero. Recording the duration and the lowest
// value separates a 4 ms sensor glitch (bridgeable) from a half-second stall,
// and the context (pad touch, grips, report gap) says which combination of
// inputs provokes it.
static int16_t  rt_hold_raw;        // last raw RT while it looked healthy
static bool     rt_drop_open;
static uint32_t rt_drop_t0_us;
static int16_t  rt_drop_min;
static uint32_t rt_drop_max_ms;     // longest recovered collapse
static bool     rt_stuck_logged;
static uint32_t rt_last_us;         // last 0x42 state report
static uint32_t rt_gap_max_us;      // longest gap between state reports
static uint16_t lt_drop_n;          // same "sudden collapse" test on the left
static int16_t  lt_prev_raw;
static uint8_t  state_itf = 0xFFu;  // interface that actually carries 0x42
static uint32_t other_n;            // non-0x42 reports on that interface
static uint32_t o40_n;              // of those, how many were lizard-mode mouse
static uint8_t  other_id;
static uint8_t  other_len;          // length of the last non-0x42 report
static uint8_t  state_len_min = 0xFFu, state_len_max;

// Rolling raw RT history (last 32 reports) so a trigger collapse can be shown
// as a trace. The shape is the diagnosis: a finger ramps over several samples,
// an electrical drop is one sample to zero and stays there.
static int16_t  rt_hist[32];
static uint8_t  rt_hist_i;

// Previous 0x42 header bytes and the last companion (0x40) report, for the
// byte-for-byte comparison printed when a collapse starts.
static uint8_t  prev_rep[32];
static uint8_t  prev_rep_len;
static uint8_t  other_last[10];
static uint8_t  other_last_n;

// core0 toggles this with 'v'; core1 reads it to pick the output style.
static volatile bool diag_live = true;

// 15-cell bar with the centre marked; '=' fills from the centre toward the
// deflection. The fill is square-root scaled, because a linear bar spends most
// of its cells in the range games ignore: 4 cells out of 7 is already past a
// typical 25% in-game stick deadzone.
static void diag_bar(char *dst, int16_t v) {
  int const half = 7;
  float a = (float)((v < 0) ? -(int32_t)v : (int32_t)v);
  if (a > 32767.0f) a = 32767.0f;
  int pos = (int)(half * sqrtf(a / 32767.0f) + 0.5f);
  if (pos > half) pos = half;
  if (v < 0) pos = -pos;
  int i = 0;
  for (int c = 0; c < 15; c++) {
    if (c == half) dst[i++] = '|';
    else if (pos > 0 && c > half && c <= half + pos) dst[i++] = '=';
    else if (pos < 0 && c < half && c >= half + pos) dst[i++] = '=';
    else dst[i++] = '.';
  }
  dst[i] = '\0';
}

static inline int iround(float f) {
  return (int)(f < 0.0f ? f - 0.5f : f + 0.5f);
}

// The last 24 raw RT samples as percentages, oldest first. Printed under a
// collapse so the shape of the fall can be read: a finger ramps down over
// several samples, an electrical drop is one step to zero and then flat.
static void diag_rt_trace(void) {
  if (!tud_cdc_connected()) return;
  char b[144];
  int n = snprintf(b, sizeof(b), "   RT%%:");
  for (uint8_t k = 0; k < 24u; k++) {
    uint8_t const idx = (uint8_t)((rt_hist_i + 32u - 24u + k) & 31u);
    int32_t v = rt_hist[idx];
    if (v < 0) v = 0;
    n += snprintf(b + n, sizeof(b) - (size_t)n, " %3d", (int)(v * 100 / 32767));
    if (n > (int)sizeof(b) - 6) break;
  }
  n += snprintf(b + n, sizeof(b) - (size_t)n, "\n");
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
}

// Hex dump helper: "42 0a 00 00 ..." for up to `n` bytes.
static int diag_hex(char *b, size_t sz, uint8_t const *r, uint8_t n, int off) {
  int o = off;
  for (uint8_t k = 0; k < n && o < (int)sz - 4; k++) {
    o += snprintf(b + o, sz - (size_t)o, "%s%02x", k ? " " : "", r[k]);
  }
  return o;
}

// On the first report of a collapse: the previous state report and this one, so
// the two can be compared byte for byte. That distinguishes three very
// different faults at a glance:
//   only bytes 6..9 change to 0   -> the trigger FIELD is zeroed
//   everything shifts          -> the report layout changed
//   the whole payload zeros    -> the controller reset the frame
// The companion 0x40 report (one per state report while active) is printed too,
// because it appears at exactly the same time as the trigger zeros.
static void diag_rt_bytes(uint8_t const *now, uint16_t len) {
  if (!tud_cdc_connected()) return;
  char b[224];
  uint8_t const n = (uint8_t)((len < 32u) ? len : 32u);
  int o = snprintf(b, sizeof(b), "   was:");
  o = diag_hex(b, sizeof(b), prev_rep, prev_rep_len, o);
  o += snprintf(b + o, sizeof(b) - (size_t)o, "\n   now:");
  o = diag_hex(b, sizeof(b), now, n, o);
  o += snprintf(b + o, sizeof(b) - (size_t)o, "\n   o40:");
  o = diag_hex(b, sizeof(b), other_last, other_last_n, o);
  o += snprintf(b + o, sizeof(b) - (size_t)o, "\n");
  if (o > 0) tud_cdc_write(b, (uint32_t)o);
}

// An immediate line for a trigger dropout, with the context that matters: what
// the other hand was doing (left trigger, pad, grips) and whether the state
// stream itself stalled. Deliberately written as a normal line so it scrolls
// above the in-place live line instead of being overwritten by it.
static void diag_rt_event(const char *what, uint32_t ms, int16_t raw,
                          int16_t lt, bool pad_touch, uint8_t grips,
                          uint32_t btn, uint16_t len, uint8_t seq) {
  if (!tud_cdc_connected()) return;
  char b[208];
  int n = snprintf(b, sizeof(b),
                   "\r!! RT %s %ums raw=%d min=%d LT=%d pad=%c gr=%x "
                   "btn=%08x len=%u seq=%u rum=%c fp=%c%c gap=%ums\n",
                   what, (unsigned)ms, raw, rt_drop_min, lt,
                   pad_touch ? 'T' : '-', (unsigned)grips,
                   (unsigned)btn, (unsigned)len, (unsigned)seq,
                   (rumble_active || rumble_stress) ? 'R' : '-',
                   (btn & SC_BTN_RT_FULL) ? 'R' : '-',
                   (btn & SC_BTN_LT_FULL) ? 'L' : '-',
                   (unsigned)(rt_gap_max_us / 1000u));
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
  diag_rt_trace();
}

// Announce a non-0x42 report the first time its ID *and payload* show up, with
// length and bytes. An unknown ID (0x40, say) identifies itself this way, and
// tracking payload variants matters: if the one seen so far was constant it is
// a marker, if it changes with input it carries state.
#define OTHER_SEEN_MAX 8
static uint8_t o_seen_n;
static uint8_t o_seen_id[OTHER_SEEN_MAX];
static uint8_t o_seen_len[OTHER_SEEN_MAX];
static uint8_t o_seen_b[OTHER_SEEN_MAX][8];

static void diag_other_report(uint8_t id, uint16_t len, const uint8_t *r) {
  uint8_t const n = (uint8_t)((len < 8u) ? len : 8u);
  for (uint8_t k = 0; k < o_seen_n; k++) {
    if (o_seen_len[k] == n && memcmp(o_seen_b[k], r, n) == 0) return;
  }
  if (o_seen_n >= OTHER_SEEN_MAX) return;
  memcpy(o_seen_b[o_seen_n], r, n);
  o_seen_id[o_seen_n]  = id;
  o_seen_len[o_seen_n] = n;
  o_seen_n++;
  if (!tud_cdc_connected()) return;
  char b[176];
  int o = snprintf(b, sizeof(b), "\r!! new report variant #%u id=%02x len=%u bytes:",
                   (unsigned)o_seen_n, (unsigned)id, (unsigned)len);
  o = diag_hex(b, sizeof(b), r, n, o);
  o += snprintf(b + o, sizeof(b) - (size_t)o, "\n");
  if (o > 0) tud_cdc_write(b, (uint32_t)o);
}

//--------------------------------------------------------------------
// 2015 Steam Controller capture (diagnostic builds only)
//--------------------------------------------------------------------
// Offsets below are the ones in docs/SC2015-PROTOCOL.md, which are partly
// second-hand and explicitly marked as needing verification. This decoder prints
// them live so a real controller can confirm or correct every field: press one
// input at a time and watch which number moves.
//
//   report[0] = 0x01, 64 bytes total
//   [4..7]   sequence (u32)
//   [8..15]  buttons (u64)
//   [16..19] left pad X, Y (s16)     [20..23] right pad X, Y (s16)
//   [24..29] accel XYZ (s16)         [30..35] gyro XYZ (s16)
//   [36..43] quaternion WXYZ (s16)
//   [44..45] left trigger (u16)      [46..47] right trigger (u16)
//   [48..51] left stick X, Y (s16)
static bool    diag2015_hex;

// GET_REPORT is not implemented on the 2015's vendor interface (it answers with
// a zero-length packet), so there is no settings read-back; the state report
// itself is the confirmation that the settings took.


// GET_REPORT is not implemented on the 2015's vendor interface (it answers with
// a zero-length packet), so the read-back was dropped; the state report itself
// is the confirmation that the settings took.

static void diag_2015(const uint8_t *r, uint16_t len) {
  // Only the optional raw dump lives here now; the decoded line is printed by
  // handle_2015_state() at a readable 2 Hz.
  if (!tud_cdc_connected() || !diag2015_hex) return;
  // Header: u16 version (01 00), u8 type, u8 length. Type 1 is the controller
  // state; type 4 is the status report (battery/voltage) and repeats the same
  // version bytes, which is why filtering on r[0] alone printed nonsense.
  if (len < 48u || r[2] != 0x01u) return;
  {
    static uint32_t last_ms;
    uint32_t const ms = to_ms_since_boot(get_absolute_time());
    if ((uint32_t)(ms - last_ms) < 500u) return;
    last_ms = ms;
  }

  char b[256];
  uint16_t const cn = (uint16_t)((len < 64u) ? len : 64u);
  int o = snprintf(b, sizeof(b), "   hex:");
  for (uint16_t k = 0; k < cn && o < (int)sizeof(b) - 4; k++) {
    o += snprintf(b + o, sizeof(b) - (size_t)o, " %02x", r[k]);
  }
  o += snprintf(b + o, sizeof(b) - (size_t)o, "\n");
  if (o > 0) tud_cdc_write(b, (uint32_t)o);
}


// Once per second. In live mode this prints ABOVE the in-place line, which is
// redrawn right afterwards, so the counters are visible without switching to
// the scrolling view. That was the whole reason clone= was "missing": it only
// existed in the scrolling view, which is not the default.
static void diag_stats(uint32_t ms) {
  static uint32_t last_ms, last_count, last_clones, last_other, last_o40;
  if ((uint32_t)(ms - last_ms) < 1000u) return;
  uint32_t const count  = diag_reports;
  uint32_t const clones = diag_clones;
  uint32_t const other  = other_n;
  uint32_t const lz     = o40_n;
  char b[240];
  int n;
  if (diag_live) {
    // Kept under ~95 columns: the line is rewritten in place, so a wrapped line
    // would scroll and destroy the live display.
    n = snprintf(b, sizeof(b),
                 "\r-- r=%u c=%u d=%u/%u/%u lt=%u b=%u max=%u g=%u o=%u/%02x"
                 " lz=%u mb=%02x itf=%u/%u hs=%u/%u/%u t=%u",
                 (unsigned)(count - last_count), (unsigned)(clones - last_clones),
                 (unsigned)rt_drop_n, (unsigned)rt_drop_lt_n, (unsigned)rt_drop_hs,
                 (unsigned)lt_drop_n, (unsigned)rt_bounce_n,
                 (unsigned)rt_drop_max_ms, (unsigned)(rt_gap_max_us / 1000u),
                 (unsigned)(other - last_other), (unsigned)other_id,
                 (unsigned)(lz - last_o40), (unsigned)o40_btn,
                 (unsigned)state_itf, (unsigned)sc_itf,
                 (unsigned)hs_ok_n, (unsigned)hs_fail_n,
                 (unsigned)hs_last_rc,
                 (unsigned)trig_guard);
    while (n > 0 && n < DIAG_LIVE_WIDTH && n < (int)sizeof(b) - 2) b[n++] = ' ';
    if (n > 0 && n < (int)sizeof(b) - 1) b[n++] = '\n';
  } else {
    n = snprintf(b, sizeof(b),
                 "-- rate=%u/s total=%u clone=%u/s trgpk=(%d,%d) padpk=(%u,%u) "
                 "outpk=(%u,%u) rtdrop=(%u,%u,%u) ltdrop=%u rtbounce=%u "
                 "rtmax=%ums gap=%ums o=%u/%u/%02x itf=%u/%u len=%u-%u\r\n",
                 (unsigned)(count - last_count), (unsigned)count,
                 (unsigned)(clones - last_clones),
                 (int)(int16_t)tpk_l, (int)(int16_t)tpk_r,
                 (unsigned)ppk_x, (unsigned)ppk_y,
                 (unsigned)opk_x, (unsigned)opk_y,
                 (unsigned)rt_drop_n, (unsigned)rt_drop_lt_n, (unsigned)rt_drop_hs,
                 (unsigned)lt_drop_n, (unsigned)rt_bounce_n,
                 (unsigned)rt_drop_max_ms, (unsigned)(rt_gap_max_us / 1000u),
                 (unsigned)other, (unsigned)other_len, (unsigned)other_id,
                 (unsigned)state_itf, (unsigned)sc_itf,
                 (unsigned)state_len_min, (unsigned)state_len_max);
  }
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
  last_ms     = ms;
  last_count  = count;
  last_clones = clones;
  last_other  = other;
  last_o40    = lz;
}

// Log one SC input report. Called from tuh_hid_report_received_cb (core1).
// We write into the CDC TX ring; core0's tud_task() drains it to the host.
// rx/ry are the final right-stick values the X360 build would emit, so the bars
// show exactly what the gamepad does.
static void diag_log(const uint8_t *report, uint16_t len, int16_t rx, int16_t ry,
                     int16_t lx, int16_t ly) {
  diag_reports++;
  if (!tud_cdc_connected()) return;

  // One-shot confirmation that a calibration window completed.
  if (gyro_zeroed_evt) {
    gyro_zeroed_evt = false;
    char zb[96];
    int zn = snprintf(zb, sizeof(zb), "-- zeroed: bias=(%d,%d,%d) LSB\r\n",
                      iround(gyro_bias[0]), iround(gyro_bias[1]), iround(gyro_bias[2]));
    if (zn > 0) tud_cdc_write(zb, (uint32_t)zn);
  }

  if ((diag_log_div++ % (diag_live ? DIAG_LIVE_EVERY : DIAG_LOG_EVERY)) != 0) return;

  // Once per second, and in both views: rate, clone and trigger-dropout
  // counters. Kept on core1 so it can never interleave with a log line.
  diag_stats((uint32_t)to_ms_since_boot(get_absolute_time()));

  char buf[352];

#if DIAG_VERBOSE
  int n = snprintf(buf, sizeof(buf), "#%u len=%u ", (unsigned)(diag_seq++ % 100000u), (unsigned)len);

  // Raw hex dump of every byte the SC sent us.
  for (uint16_t i = 0; i < len && n + 3 <= (int)sizeof(buf); i++) {
    if ((i & 15) == 0 && i != 0) buf[n++] = ' ';
    int w = snprintf(&buf[n], sizeof(buf)-n, "%02X", report[i]);
    if (w > 0) n += w; else break;
  }

  // Decoded fields we already parse for X360 mapping.
  uint32_t sc_btn   = (uint32_t)report[2] | ((uint32_t)report[3]<<8) | ((uint32_t)report[4]<<16) | ((uint32_t)report[5]<<24);
  int16_t trigL     = (int16_t)(report[6]  | (report[7] <<8));
  int16_t trigR     = (int16_t)(report[8]  | (report[9] <<8));
  int16_t lsx       = (int16_t)(report[10]| (report[11]<<8));
  int16_t lsy       = (int16_t)(report[12]| (report[13]<<8));
  int16_t rsx       = (int16_t)(report[14]| (report[15]<<8));
  int16_t rsy       = (int16_t)(report[16]| (report[17]<<8));

  n += snprintf(&buf[n], sizeof(buf)-n, " btn=0x%08lx trig=(%d,%d) LS=(%d,%d) RS=(%d,%d)",
                (unsigned long)sc_btn, trigL, trigR, lsx, lsy, rsx, rsy);

  // TritonMTUFull_t IMU block: timestamp, accel XYZ, gyro XYZ, quat WXYZ.
  if (len >= 54 && n > 0 && n < (int)sizeof(buf) - 160) {
    uint32_t const ts = (uint32_t)report[30] | ((uint32_t)report[31] << 8) |
                        ((uint32_t)report[32] << 16) | ((uint32_t)report[33] << 24);
    int16_t const ax = rd_s16(report, 34), ay = rd_s16(report, 36), az = rd_s16(report, 38);
    int16_t const gx = rd_s16(report, 40), gy = rd_s16(report, 42), gz = rd_s16(report, 44);
    int16_t const qw = rd_s16(report, 46), qx = rd_s16(report, 48);
    int16_t const qy = rd_s16(report, 50), qz = rd_s16(report, 52);

    n += snprintf(&buf[n], sizeof(buf)-n,
                  " ts=%lu a=(%d,%d,%d) g=(%d,%d,%d) q=(%d,%d,%d,%d) stick=(%d,%d)"
                  " pR=(%d,%d,p%u)%c pL=(%d,%d)%c",
                  (unsigned long)ts, ax, ay, az, gx, gy, gz, qw, qx, qy, qz, rx, ry,
                  pad_r.last_rawx, pad_r.last_rawy,
                  (unsigned)(uint16_t)(report[28] | (report[29] << 8)),
                  pad_r.last_touched ? 'T' : '-',
                  pad_l.last_rawx, pad_l.last_rawy,
                  pad_l.last_touched ? 'T' : '-');
  }
#else
  (void)len;
  int n;

  if (!gyro_cal_done) {
    if (diag_live) {
      // Rewrite in place so a long wait does not scroll the banner away.
      n = snprintf(buf, sizeof(buf), "\rCALIBRATING - hold the controller still");
      while (n > 0 && n < DIAG_LIVE_WIDTH && n < (int)sizeof(buf) - 1) buf[n++] = ' ';
      if (n > 0) tud_cdc_write(buf, (uint32_t)n);
    } else {
      static uint32_t cal_msg_div;
      if ((cal_msg_div++ % 8u) == 0u) {
        n = snprintf(buf, sizeof(buf), "#%u  CALIBRATING - hold the controller still\r\n",
                     (unsigned)(diag_seq++ % 100000u));
        if (n > 0) tud_cdc_write(buf, (uint32_t)n);
      }
    }
    return;
  }

  if (diag_live) {
    // b = raw SC buttons   L/R = raw trigger > mapped byte   p = raw right pad
    // g = gyro gain yaw/pitch, pad gain*100   X/Y = final right stick
    n = snprintf(buf, sizeof(buf),
                 "\rb=%08lx L=%5d>%3u R=%5d>%3u p=%6d,%6d%c g=%d/%d/%d X=%6d Y=%6d",
                 (unsigned long)btn_last,
                 trig_last_l, (unsigned)trig_out_l,
                 trig_last_r, (unsigned)trig_out_r,
                 pad_r.last_rawx, pad_r.last_rawy, pad_r.last_touched ? 'T' : '-',
                 iround(gyro_yaw_gain), iround(gyro_pitch_gain),
                 iround(pad_cfg_r.gain * 100.0f), rx, ry);
  } else {
    char bx[20], by[20];
    diag_bar(bx, rx);
    diag_bar(by, ry);
    n = snprintf(buf, sizeof(buf),
                 "#%u X[%s]%6d  Y[%s]%6d  lX=%6d lY=%6d  yaw=%+5d pitch=%+5d  g=(%d,%d,%d) b=(%d,%d,%d)"
                 "  pR=(%d,%d)%c pL=(%d,%d)%c t=(%d,%d)>%u,%u%c gr=%x tr=%u gn=%d,%d pg=%d m%u btn=0x%08lx",
                 (unsigned)(diag_seq++ % 100000u), bx, rx, by, ry, lx, ly,
                 iround(gyro_last_yaw_dps), iround(gyro_last_pitch_dps),
                 rd_s16(report, 40), rd_s16(report, 42), rd_s16(report, 44),
                 iround(gyro_bias[0]), iround(gyro_bias[1]), iround(gyro_bias[2]),
                 pad_r.last_rawx, pad_r.last_rawy, pad_r.last_touched ? 'T' : '-',
                 pad_l.last_rawx, pad_l.last_rawy, pad_l.last_touched ? 'T' : '-',
                 trig_last_l, trig_last_r,
                 (unsigned)trig_out_l, (unsigned)trig_out_r,
                 gyro_last_live ? 'G' : '-',
                 (unsigned)grip_last, (unsigned)trim_state,
                 iround(gyro_yaw_gain), iround(gyro_pitch_gain),
                 iround(pad_cfg_r.gain * 100.0f),
                 (unsigned)pad_cfg_r.mode, (unsigned long)btn_last);
  }
#endif

  if (n < 0) return;

#if !DIAG_VERBOSE
  if (diag_live) {
    // Bare carriage return, no newline: the next update overwrites this line.
    // Pad to a fixed width so a shorter line erases the previous one fully.
    while (n < DIAG_LIVE_WIDTH && n < (int)sizeof(buf) - 1) buf[n++] = ' ';
    tud_cdc_write(buf, (uint32_t)n);
    return;
  }
#endif

  if (n > (int)sizeof(buf) - 3) n = (int)sizeof(buf) - 3;
  buf[n++] = '\r';
  buf[n++] = '\n';
  buf[n] = '\0';

  tud_cdc_write(buf, (uint32_t)n);
}

static void diag_banner(void) {
  if (!tud_cdc_connected()) return;
  const char *m[] = { "=== M1-DIAG: gyro + both trackpads -> sticks\r\n",
                     "LIVE LINE (rewritten in place):\r\n",
                     "  b=buttons L/R=raw triggers p=raw right pad (+T touched)\r\n",
                     "  g=gyro gain yaw/pitch, right pad gain*100  t=trim chord state\r\n",
                     "  X/Y = final right stick (what the gamepad would emit)\r\n",
                     "STATS, once a second just above the live line:\r\n",
                     "  r=reports/s c=clone/s d=rtdrop(a,b,c,d) lt=ltdrop b=bounce\r\n",
                     "  max=longest RT collapse gap=longest gap between reports\r\n",
                     "  o=other reports/s + ID/len  itf=state/handshake (must match)\r\n",
                     "  len=state report length range  t=trigger guard on/off\r\n",
                     "keys:  v = toggle live line / scrolling log\r\n",
                     "       t = trigger guard on/off (holds impossible falls)\r\n",
                     "       p = print peaks + rumble counters\r\n",
                     "       z = reset peaks\r\n",
                     "       c = re-zero gyro (hold still)\r\n",
                     "       R = rumble self-test (600 ms pulse, no game needed)\r\n",
                     "       M = rumble stress: 250 reports/s while you hold RT\r\n",
                     "       Y = 2015 controller: also dump raw report bytes\r\n",
                     "       S = print the raw D+/D- levels (2015 not enumerating?)\r\n",
                     "       (plug/replug the controller AFTER opening this console:\r\n",
                     "        every mount is logged with its VID:PID)\r\n",
                     "       1 = right pad ABS, 2 = right pad MOUSE (default), 0 = off\r\n",
                     "       3 = left  pad ABS (default), 4 = MOUSE, 5 = off\r\n",
                     "TRIM (hold 0.25 s): small button + LB + D-pad up/down = gyro rate\r\n",
                     "                   small button + RB + D-pad right/left = pad rate\r\n",
                     "GYRO IS GATED BY THE TRIGGERS: pull either one to aim.\r\n",
                     "\r\n" };
  for (int i = 0; i < (int)(sizeof(m)/sizeof(*m)); i++) tud_cdc_write_str(m[i]);
}

// diag_loop runs on core0 (device stack) and only handles console keys now.
// The once-per-second summary moved to core1 (diag_stats), so a stats line can
// never interleave with a log line written by the other core.

// Defined next to the rumble counters further down: those live with the other
// cross-core state, which is declared after this console code.
static void rumble_selftest_start(void);

// HCD attach/detach interrupt counters, defined in TinyUSB's pio_usb HCD port.
extern volatile uint32_t hcd_pio_attach_n;
extern volatile uint32_t hcd_pio_detach_n;

// Minimal HID report-descriptor walk: record every FEATURE report ID and its
// size in bits. The device knows how long its feature report is; guessing it is
// what produced 425 consecutive stalls.
static void scan_report_desc(uint8_t const *d, uint16_t len) {
  uint32_t size = 0, count = 0, id = 0;
  feat_n = 0;
  for (uint16_t i = 0; i + 1u < len; ) {
    uint8_t const b = d[i];
    uint8_t const n = (uint8_t)((b & 0x03u) == 3u ? 4u : (b & 0x03u));
    if ((b & 0xFCu) == 0x84u) {                       // Report ID
      id = d[i + 1];
    } else if ((b & 0xFCu) == 0x74u) {                // Report Size
      size = (n == 1u) ? d[i + 1]
           : (n == 2u) ? (uint32_t)(d[i + 1] | (d[i + 2] << 8)) : 0u;
    } else if ((b & 0xFCu) == 0x94u) {                // Report Count
      count = (n == 1u) ? d[i + 1]
            : (n == 2u) ? (uint32_t)(d[i + 1] | (d[i + 2] << 8)) : 0u;
    } else if ((b & 0xFCu) == 0xB0u && feat_n < 6u) { // Feature
      feat_id[feat_n]   = (uint8_t) id;
      feat_bits[feat_n] = (uint16_t)(size * count);
      feat_n++;
    }
    i = (uint16_t)(i + 1u + n);
    if (b == 0xFEu) break;                            // long item: stop
  }
  desc_pending = true;
}

static void probe_start(void);   // defined in the SC-side section

//--------------------------------------------------------------------
// Descriptor pull: configuration descriptor (interface list) and, for each
// interface, its HID report descriptor.
//
// The mount callback got neither (desc_len = 0), and the handshake is STALLed
// on the interface we think carries the state report. So ask for the
// descriptors directly and print them: the interface list says whether there is
// more than one interface (i.e. whether we are talking to the right one), and
// the report descriptor says which FEATURE reports exist and how long they are.
//--------------------------------------------------------------------
#define DD_CFG_LEN 512
#define DD_HID_LEN 512
static uint8_t  dd_cfg[DD_CFG_LEN];
static uint8_t  dd_hid[DD_HID_LEN];
static uint16_t dd_hid_len;
static volatile bool dd_busy;
static uint8_t  dd_itf_n;
static uint8_t  dd_itf_num[8];
static uint8_t  dd_itf_cls[8];
static uint8_t  dd_itf_sub[8];
static uint8_t  dd_itf_pro[8];
static uint8_t  dd_itf_eps[8];
static uint8_t  dd_itf_idx;

static void dd_print_hid(uint8_t itf, uint16_t len) {
  dd_hid_len = len;
  char b[128];
  int n = snprintf(b, sizeof(b), "\r-- itf %u report descriptor: %u bytes\r\n",
                   (unsigned)itf, (unsigned)len);
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
  feat_n = 0;
  scan_report_desc(dd_hid, len);
  desc_pending = false;        // we are printing it here, not from the mount path
  for (uint8_t k = 0; k < feat_n; k++) {
    n = snprintf(b, sizeof(b), "   feature id=%02x bits=%u (%u B)\r\n",
                 (unsigned)feat_id[k], (unsigned)feat_bits[k],
                 (unsigned)((feat_bits[k] + 7u) / 8u));
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
  if (feat_n == 0u) tud_cdc_write_str("   no feature reports declared\r\n");
  // Raw dump of the first 24 bytes, so the ids/sizes can be checked by eye.
  n = snprintf(b, sizeof(b), "   bytes:");
  for (uint16_t k = 0; k < 24u && k < len; k++) {
    n += snprintf(b + n, sizeof(b) - (size_t)n, " %02x", dd_hid[k]);
  }
  n += snprintf(b + n, sizeof(b) - (size_t)n, "\r\n");
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
}

static void dd_config_cb(tuh_xfer_t *xfer) {
  dd_busy = false;
  if (xfer->result != XFER_RESULT_SUCCESS) {
    char b[80];
    int n = snprintf(b, sizeof(b), "\r-- config descriptor FAILED rc=%u\r\n",
                     (unsigned)xfer->result);
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
    dd_state = 3;
    return;
  }
  uint16_t const total = (uint16_t)(dd_cfg[2] | (dd_cfg[3] << 8));
  uint16_t const have  = (uint16_t)((xfer->actual_len < DD_CFG_LEN)
                                    ? xfer->actual_len : DD_CFG_LEN);
  dd_itf_n = 0;
  uint16_t i = 0;
  while (i + 1u < have) {
    uint8_t const blen = dd_cfg[i];
    uint8_t const type = dd_cfg[i + 1u];
    if (blen < 2u) break;
    if (type == 0x04u && i + 8u < have && dd_itf_n < 8u) {   // interface
      dd_itf_num[dd_itf_n] = dd_cfg[i + 2u];
      dd_itf_cls[dd_itf_n] = dd_cfg[i + 5u];
      dd_itf_sub[dd_itf_n] = dd_cfg[i + 6u];
      dd_itf_pro[dd_itf_n] = dd_cfg[i + 7u];
      dd_itf_eps[dd_itf_n] = 0;
      dd_itf_n++;
    } else if (type == 0x05u && dd_itf_n > 0u) {             // endpoint
      dd_itf_eps[dd_itf_n - 1u]++;
    }
    i = (uint16_t)(i + blen);
  }
  char b[160];
  int n = snprintf(b, sizeof(b), "\r-- config: total=%u bytes, have=%u, %u interface(s)\r\n",
                   (unsigned)total, (unsigned)have, (unsigned)dd_itf_n);
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
  for (uint8_t k = 0; k < dd_itf_n; k++) {
    n = snprintf(b, sizeof(b), "   itf=%u class=%02x sub=%02x proto=%02x eps=%u\r\n",
                 (unsigned)dd_itf_num[k], (unsigned)dd_itf_cls[k],
                 (unsigned)dd_itf_sub[k], (unsigned)dd_itf_pro[k],
                 (unsigned)dd_itf_eps[k]);
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
  dd_itf_idx = 0;
  dd_state = 2;
}

static void dd_hid_cb(tuh_xfer_t *xfer) {
  dd_busy = false;
  uint8_t const itf = dd_itf_num[dd_itf_idx];
  if (xfer->result == XFER_RESULT_SUCCESS && xfer->actual_len > 0u) {
    dd_print_hid(itf, (uint16_t) xfer->actual_len);
  } else {
    char b[96];
    int n = snprintf(b, sizeof(b), "\r-- itf %u report descriptor FAILED rc=%u\r\n",
                     (unsigned)itf, (unsigned)xfer->result);
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
  dd_itf_idx++;
  dd_state = (dd_itf_idx < dd_itf_n) ? 2u : 3u;   // 3 = interface handshake sweep
}

static void dd_poll(uint32_t now_ms) {
  static uint32_t last_ms;
  static uint8_t  sweep_i;
  if (dd_busy) return;
  if (dd_state == 1u) {
    if (tuh_descriptor_get_configuration(sc_dev, 0, dd_cfg, DD_CFG_LEN,
                                         dd_config_cb, 0)) dd_busy = true;
  } else if (dd_state == 2u) {
    if (tuh_descriptor_get_hid_report(sc_dev, dd_itf_num[dd_itf_idx],
                                      HID_DESC_TYPE_REPORT, 0,
                                      dd_hid, DD_HID_LEN,
                                      dd_hid_cb, 0)) dd_busy = true;
  } else if (dd_state == 3u) {
    // Try the settings handshake on every interface the device declared.
    // The 2026's setting-9 handshake is meaningless to a 2015 and would poke
    // its gamepad interface with a foreign report layout, so skip it there.
    if (sc_model != SC_MODEL_TRITON) { dd_state = 4u; return; }
    if (sweep_i >= dd_itf_n) { dd_state = 4u; return; }
    if (hs_busy) return;
    if ((uint32_t)(now_ms - last_ms) < 200u) return;
    last_ms = now_ms;
    hs_sweep_itf = dd_itf_num[sweep_i];
    hs_send(hs_sweep_itf, hs_sweep_cb);
    if (hs_busy) sweep_i++;      // only advance once it was really submitted
  }
}

static void dd_start(void) {
  dd_state = 1;
  dd_busy  = false;
}

//--------------------------------------------------------------------
// Control-request probe ('k'): is it SET_REPORT specifically, or every HID
// class request?
//
// The descriptor declares feature report 1 at 63 bytes, we send exactly that,
// to the right interface, and the device STALLs. A GET_DESCRIPTOR control
// transfer works fine, so the control pipe and the data stages are healthy.
// This walks four requests and reports the result of each:
//   0  SET_IDLE      class OUT, no data stage   (does class-OUT work at all?)
//   1  SET_REPORT 1  class OUT, 63 bytes        (the handshake)
//   2  GET_REPORT 1  class IN, 63 bytes         (readable at all?)
//   3  GET_DESCRIPTOR device                   (baseline: known to work)
//--------------------------------------------------------------------
static volatile bool kp_busy;
static uint8_t  kp_i;
static uint32_t kp_last_ms;
static uint8_t  kp_buf[64];
static tusb_control_request_t kp_req;
static uint8_t  kp_setup[8];
static const char *kp_name(uint8_t i) {
  switch (i) {
    case 0: return "SET_IDLE";
    case 1: return "SET_REPORT feature id1";
    case 2: return "SET_REPORT feature id2";
    case 3: return "GET_REPORT feature id1";
    case 4: return "GET_DESCRIPTOR device";
    case 5: return "SET_REPORT OUTPUT-type id1";
    case 6: return "SET_REPORT feature id1 rcpt=dev";
    default: return "OUT interrupt report id1";
  }
}

static void kp_cb(tuh_xfer_t *xfer) {
  kp_busy = false;
  char b[144];
  int n = snprintf(b, sizeof(b), "-- probe %u %s rc=%u len=%u setup:",
                   (unsigned)(kp_i - 1u), kp_name((uint8_t)(kp_i - 1u)),
                   (unsigned)xfer->result, (unsigned)xfer->actual_len);
  for (uint8_t k = 0; k < 8u && n < (int)sizeof(b) - 4; k++) {
    n += snprintf(b + n, sizeof(b) - (size_t)n, " %02x", kp_setup[k]);
  }
  n += snprintf(b + n, sizeof(b) - (size_t)n, "\r\n");
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
}

static void kp_poll(uint32_t now_ms) {
  if (!kp_want || kp_busy) return;
  if (kp_i >= 8u) { kp_want = false; return; }
  if ((uint32_t)(now_ms - kp_last_ms) < 250u) return;
  kp_last_ms = now_ms;

  tuh_xfer_t xfer;
  memset(&xfer, 0, sizeof(xfer));
  memset(&kp_req, 0, sizeof(kp_req));
  xfer.daddr       = sc_dev;
  xfer.setup       = &kp_req;
  xfer.complete_cb = kp_cb;

  if (kp_i == 0u) {                     // SET_IDLE: class OUT, no data
    kp_req.bmRequestType_bit.recipient = TUSB_REQ_RCPT_INTERFACE;
    kp_req.bmRequestType_bit.type      = TUSB_REQ_TYPE_CLASS;
    kp_req.bmRequestType_bit.direction = TUSB_DIR_OUT;
    kp_req.bRequest = 0x0Au;
    kp_req.wValue   = 0;
    kp_req.wIndex   = tu_htole16((uint16_t) hs_resolve_itf());
    kp_req.wLength  = 0;
    xfer.buffer     = NULL;
  } else if (kp_i == 4u) {              // baseline: GET_DESCRIPTOR(device)
    kp_i++;
    memset(kp_setup, 0, sizeof(kp_setup));
    kp_setup[0] = 0x80; kp_setup[6] = 18;
    if (tuh_descriptor_get_device(sc_dev, kp_buf, 18, kp_cb, 0)) kp_busy = true;
    return;
  } else if (kp_i == 7u) {              // settings as an interrupt OUT report
    memset(kp_buf, 0, sizeof(kp_buf));
    kp_buf[0] = 0x87; kp_buf[1] = 0x06;
    kp_buf[2] = 0x09; kp_buf[4] = 0x30; kp_buf[5] = 0x18;
    bool const ok = tuh_hid_send_report(sc_dev, sc_itf, 0x01, kp_buf, 63);
    char b[128];
    int n = snprintf(b, sizeof(b),
                     "-- probe 7 OUT interrupt report id=01 submitted=%u\r\n",
                     (unsigned)ok);
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
    kp_i++;
    return;
  } else if (kp_i == 3u) {              // GET_REPORT feature id1, 63 bytes
    memset(kp_buf, 0, sizeof(kp_buf));
    kp_req.bmRequestType_bit.recipient = TUSB_REQ_RCPT_INTERFACE;
    kp_req.bmRequestType_bit.type      = TUSB_REQ_TYPE_CLASS;
    kp_req.bmRequestType_bit.direction = TUSB_DIR_IN;
    kp_req.bRequest = HID_REQ_CONTROL_GET_REPORT;
    kp_req.wValue   = tu_htole16((uint16_t)((HID_REPORT_TYPE_FEATURE << 8) | 1u));
    kp_req.wIndex   = tu_htole16((uint16_t) hs_resolve_itf());
    kp_req.wLength  = tu_htole16(63u);
    xfer.buffer     = kp_buf;
  } else {                              // SET_REPORT variants: 1, 2, 5, 6
    memset(kp_buf, 0, sizeof(kp_buf));
    kp_buf[0] = 0x87; kp_buf[1] = 0x06;
    kp_buf[2] = 0x09; kp_buf[4] = 0x30; kp_buf[5] = 0x18;
    uint8_t const rcpt = (kp_i == 6u) ? TUSB_REQ_RCPT_DEVICE
                                      : TUSB_REQ_RCPT_INTERFACE;
    uint8_t const type = (kp_i == 5u) ? HID_REPORT_TYPE_OUTPUT
                                      : HID_REPORT_TYPE_FEATURE;
    uint8_t const id   = (kp_i == 2u) ? 2u : 1u;
    kp_req.bmRequestType_bit.recipient = rcpt;
    kp_req.bmRequestType_bit.type      = TUSB_REQ_TYPE_CLASS;
    kp_req.bmRequestType_bit.direction = TUSB_DIR_OUT;
    kp_req.bRequest = HID_REQ_CONTROL_SET_REPORT;
    kp_req.wValue   = tu_htole16((uint16_t)((type << 8) | id));
    kp_req.wIndex   = tu_htole16((uint16_t) hs_resolve_itf());
    kp_req.wLength  = tu_htole16(63u);
    xfer.buffer     = kp_buf;
  }

  memcpy(kp_setup, &kp_req, 8);   // what we actually hand the host stack
  if (tuh_control_xfer(&xfer)) kp_busy = true;
  kp_i++;
}

// Sweep completion: remember the first interface that accepts, and say so.
static void hs_sweep_cb(tuh_xfer_t *xfer) {
  hs_busy = false;
  char b[112];
  int n;
  if (xfer->result == XFER_RESULT_SUCCESS) {
    if (hs_itf == 0xFFu) hs_itf = hs_sweep_itf;
    n = snprintf(b, sizeof(b), "-- handshake ACCEPTED on itf %u\r\n",
                 (unsigned)hs_sweep_itf);
  } else {
    n = snprintf(b, sizeof(b), "-- handshake rejected on itf %u rc=%u\r\n",
                 (unsigned)hs_sweep_itf, (unsigned)xfer->result);
  }
  if (n > 0) tud_cdc_write(b, (uint32_t)n);
}

// 'x': dump the whole HID report descriptor, 32 bytes per row, so the
// collections (and which one the feature reports belong to) can be decoded.
static void dd_dump_full(void) {
  if (dd_hid_len == 0u) {
    tud_cdc_write_str("-- no report descriptor held; press 'd' first\r\n");
    return;
  }
  char b[128];
  for (uint16_t off = 0; off < dd_hid_len; off = (uint16_t)(off + 32u)) {
    int n = snprintf(b, sizeof(b), "  %04x:", (unsigned)off);
    uint16_t const end = (uint16_t)((off + 32u < dd_hid_len) ? off + 32u : dd_hid_len);
    for (uint16_t k = off; k < end && n < (int)sizeof(b) - 4; k++) {
      n += snprintf(b + n, sizeof(b) - (size_t)n, " %02x", dd_hid[k]);
    }
    n += snprintf(b + n, sizeof(b) - (size_t)n, "\r\n");
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
}

// Touch-down trace: the first 10 reports after every pad contact, showing raw
// pad position, the gyro contribution, and the final stick. Three columns make
// the cause obvious at a glance: if raw jumps the pad is at fault, if only
// gyro moves the nudge is being measured as rotation, if both are calm and the
// stick still jumps then it is downstream.
// Left-stick anomaly dump. The left stick is a passthrough of two 16-bit fields
// in the state report, so if it moves while nobody is touching it, the REPORT is
// changing - not the mapping. That is why this watches the raw field and dumps
// the frame instead of the output.
//
//   still     consecutive reports with a tiny left-stick delta
//   jump      a step bigger than LS_JUMP_THRESH after LS_STILL_N still reports
//
// The dump includes the whole first 32 bytes, so the sticks (10..17) and the
// pads (24..29) can be compared in the same frame.
#define LS_STILL_N      60       // ~240 ms of stillness
#define LS_JUMP_THRESH  8000     // counts in one report

static int16_t  ls_prev_x, ls_prev_y;
static uint16_t ls_still_n;
static int16_t  ls_jump_dx, ls_jump_dy;
static uint32_t ls_last_log_ms;
static bool     ls_prev_valid;

static void diag_ls_jump(int16_t lsx, int16_t lsy, uint16_t len,
                         const uint8_t *report) {
  if (!ls_prev_valid) {
    ls_prev_x = lsx; ls_prev_y = lsy; ls_prev_valid = true;
    return;
  }
  int32_t dx = (int32_t)lsx - ls_prev_x;
  int32_t dy = (int32_t)lsy - ls_prev_y;
  int32_t const adx = (dx < 0) ? -dx : dx;
  int32_t const ady = (dy < 0) ? -dy : dy;

  if (adx <= 1500 && ady <= 1500) {
    if (ls_still_n < 0xFFFFu) ls_still_n++;
  } else {
    ls_still_n = 0;
  }

  uint32_t const now_ms = to_ms_since_boot(get_absolute_time());
  if (ls_still_n >= LS_STILL_N && (adx > LS_JUMP_THRESH || ady > LS_JUMP_THRESH) &&
      (uint32_t)(now_ms - ls_last_log_ms) > 300u && tud_cdc_connected()) {
    ls_last_log_ms = now_ms;
    ls_jump_dx = (int16_t)dx;
    ls_jump_dy = (int16_t)dy;
    ls_still_n = 0;

    char b[224];
    int n = snprintf(b, sizeof(b),
                     "\r!! LS jump dx=%d dy=%d from %d,%d to %d,%d (still %ums)\n",
                     (int)dx, (int)dy, (int)ls_prev_x, (int)ls_prev_y,
                     (int)lsx, (int)lsy, (unsigned)(LS_STILL_N * 4u));
    if (n > 0) tud_cdc_write(b, (uint32_t)n);

    uint16_t const cn = (uint16_t)((len < 32u) ? len : 32u);
    n = snprintf(b, sizeof(b), "   frame:");
    for (uint16_t k = 0; k < cn && n < (int)sizeof(b) - 4; k++) {
      n += snprintf(b + n, sizeof(b) - (size_t)n, " %02x", report[k]);
    }
    n += snprintf(b + n, sizeof(b) - (size_t)n, "\n");
    if (n > 0) tud_cdc_write(b, (uint32_t)n);

    // Same fields decoded, so the pads and the other stick can be checked
    // without counting hex bytes.
    n = snprintf(b, sizeof(b),
                 "   L=%d,%d R=%d,%d padL=%d,%d padR=%d,%d LT=%d RT=%d\n",
                 (int)lsx, (int)lsy,
                 (int)rd_s16(report, 14), (int)rd_s16(report, 16),
                 (int)rd_s16(report, 18), (int)rd_s16(report, 20),
                 (int)rd_s16(report, 24), (int)rd_s16(report, 26),
                 (int)rd_s16(report, 6), (int)rd_s16(report, 8));
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }

  ls_prev_x = lsx;
  ls_prev_y = lsy;
}

#define PO_N 10
static int16_t po_raw[PO_N][2], po_pad[PO_N][2], po_gyro[PO_N][2], po_out[PO_N][2];
static uint8_t po_i;                 // 1..PO_N collecting, 0 idle
static bool    po_prev_touch;

static void diag_pad_onset(int16_t rx, int16_t ry, int16_t gx, int16_t gy) {
  if (!tud_cdc_connected()) return;
  if (pad_r.last_touched && !po_prev_touch) po_i = 1;
  po_prev_touch = pad_r.last_touched;
  if (po_i < 1u || po_i > PO_N) return;

  uint8_t const k = (uint8_t)(po_i - 1u);
  po_raw[k][0]  = pad_r.last_rawx; po_raw[k][1]  = pad_r.last_rawy;
  po_pad[k][0]  = pad_r.last_x;    po_pad[k][1]  = pad_r.last_y;
  po_gyro[k][0] = gx;            po_gyro[k][1] = gy;
  po_out[k][0]  = rx;            po_out[k][1]  = ry;
  po_i++;
  if (po_i <= PO_N) return;

  char b[240];
  static const char *labels[4] = { "rawpad ", "padout ", "gyro   ", "stick  " };
  for (uint8_t row = 0; row < 4u; row++) {
    int n = snprintf(b, sizeof(b), "\r!! PAD onset %s:", labels[row]);
    for (uint8_t j = 0; j < PO_N && n < (int)sizeof(b) - 14; j++) {
      int16_t a, c;
      if (row == 0u)      { a = po_raw[j][0];  c = po_raw[j][1]; }
      else if (row == 1u) { a = po_pad[j][0];  c = po_pad[j][1]; }
      else if (row == 2u) { a = po_gyro[j][0]; c = po_gyro[j][1]; }
      else                { a = po_out[j][0];  c = po_out[j][1]; }
      n += snprintf(b + n, sizeof(b) - (size_t)n, " %d,%d", a, c);
    }
    n += snprintf(b + n, sizeof(b) - (size_t)n, "\n");
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
  po_i = 0;
}

static void diag_loop(void) {
  if (!tud_cdc_connected()) return;

  // Deferred descriptor report: the mount callback runs before the console may
  // be connected, so the scanned feature reports are printed here, once.
  if (desc_pending) {
    desc_pending = false;
    char db[128];
    int dn = snprintf(db, sizeof(db),
                      "\r-- SC iface #%u class=%02x sub=%02x proto=%02x\r\n",
                      (unsigned)desc_itf_num, (unsigned)desc_class,
                      (unsigned)desc_sub, (unsigned)desc_proto);
    if (dn > 0) tud_cdc_write(db, (uint32_t)dn);
    dn = snprintf(db, sizeof(db), "-- report descriptor: %u bytes\r\n",
                  (unsigned)desc_len_seen);
    if (dn > 0) tud_cdc_write(db, (uint32_t)dn);
    for (uint8_t k = 0; k < feat_n; k++) {
      dn = snprintf(db, sizeof(db), "-- feature report id=%02x bits=%u (%u B)\r\n",
                    (unsigned)feat_id[k], (unsigned)feat_bits[k],
                    (unsigned)((feat_bits[k] + 7u) / 8u));
      if (dn > 0) tud_cdc_write(db, (uint32_t)dn);
    }
    if (desc_len_seen == 0u) {
      tud_cdc_write_str("-- feature reports: unknown (no descriptor from TinyUSB)\r\n");
    } else if (feat_n == 0u) {
      tud_cdc_write_str("-- feature reports: none declared\r\n");
    }
  }

  // Descriptor pull waits for a console: its output is the whole point.
  if (dd_pending) {
    dd_pending = false;
    dd_state = 1;
  }

  // Console input: 'c' (re)zeroes the gyro; '1'/'2'/'0' pick the right-pad
  // mapping mode and '3'/'4'/'5' the left-pad mode. Handy after the controller
  // has been moved around, and the only reliable way to calibrate when the
  // board was plugged in while the controller was still in motion.
  while (tud_cdc_available()) {
    uint8_t ch;
    if (tud_cdc_read(&ch, 1) != 1) break;
    if (ch == 'c' || ch == 'C') {
      gyro_recal_req = true;
      tud_cdc_write_str("-- re-zeroing, hold still...\r\n");
    } else if (ch == '1') {
      pad_cfg_r.mode = PAD_MODE_ABS;
      tud_cdc_write_str("-- right pad: ABS mode (position -> stick, springs back on lift)\r\n");
    } else if (ch == '2') {
      pad_cfg_r.mode = PAD_MODE_MOUSE;
      tud_cdc_write_str("-- right pad: MOUSE mode (thumb velocity -> stick)\r\n");
    } else if (ch == '0') {
      pad_cfg_r.mode = PAD_MODE_OFF;
      tud_cdc_write_str("-- right pad: off\r\n");
    } else if (ch == '3') {
      pad_cfg_l.mode = PAD_MODE_ABS;
      tud_cdc_write_str("-- left pad: ABS mode (position -> stick, springs back on lift)\r\n");
    } else if (ch == '4') {
      pad_cfg_l.mode = PAD_MODE_MOUSE;
      tud_cdc_write_str("-- left pad: MOUSE mode (thumb velocity -> stick)\r\n");
    } else if (ch == '5') {
      pad_cfg_l.mode = PAD_MODE_OFF;
      tud_cdc_write_str("-- left pad: off\r\n");
    } else if (ch == 'S') {
      // Raw levels on the PIO-USB data pins. A full-speed device at idle holds
      // D+ high and D- low. Anything else means the line is being loaded or the
      // device is not driving it - which is what the R13 note is about.
      int const dp = gpio_get(PIO_USB_DP_PIN_DEFAULT) ? 1 : 0;
      int const dm = gpio_get(PIO_USB_DP_PIN_DEFAULT + 1) ? 1 : 0;
      char sb[176];
      int sn = snprintf(sb, sizeof(sb),
                        "\r-- usb lines: D+ = %s, D- = %s  attach=%lu detach=%lu  (idle full-speed = D+ high, D- low)\r\n",
                        dp ? "high" : "low", dm ? "high" : "low",
                        (unsigned long)hcd_pio_attach_n,
                        (unsigned long)hcd_pio_detach_n);
      if (sn > 0) tud_cdc_write(sb, (uint32_t)sn);
    } else if (ch == 'Y') {
      // 2015 capture: full 64-byte dump alongside the decoded line.
      diag2015_hex = !diag2015_hex;
      tud_cdc_write_str(diag2015_hex
          ? "-- 2015 hex dump ON (every 8th report)\r\n"
          : "-- 2015 hex dump off\r\n");
    } else if (ch == 'z' || ch == 'Z') {
      tpk_l = tpk_r = 0;
      ppk_x = ppk_y = 0;
      lpk_x = lpk_y = 0;
      opk_x = opk_y = 0;
      rt_dip_n = 0;
      tud_cdc_write_str("\r\n-- peaks reset\r\n");
    } else if (ch == 'p' || ch == 'P') {
      char pb[288];
      int pn = snprintf(pb, sizeof(pb),
                        "\r\n-- peaks: trgpk=(%d,%d) padpk=(%u,%u) lpadpk=(%u,%u) "
                        "outpk=(%u,%u) "
                        "rtdrop=(%u,%u,%u,%u) ltdrop=%u rtbounce=%u rtdip=%u "
                        "rtmax=%ums "
                        "gap=%ums o=%u/%u/%02x itf=%u/%u len=%u-%u guard=%u "
                        "rumble=ok%u/fail%u/rx%u last=%u/%u sc=%u/%u\r\n",
                        (int)(int16_t)tpk_l, (int)(int16_t)tpk_r,
                        (unsigned)ppk_x, (unsigned)ppk_y,
                        (unsigned)lpk_x, (unsigned)lpk_y,
                        (unsigned)opk_x, (unsigned)opk_y,
                        (unsigned)rt_drop_n, (unsigned)rt_drop_lt_n,
                        (unsigned)rt_drop_hs, (unsigned)rt_drop_rumble_n,
                        (unsigned)lt_drop_n,
                        (unsigned)rt_bounce_n, (unsigned)rt_dip_n,
                        (unsigned)rt_drop_max_ms,
                        (unsigned)(rt_gap_max_us / 1000u),
                        (unsigned)other_n, (unsigned)other_len,
                        (unsigned)other_id,
                        (unsigned)state_itf, (unsigned)sc_itf,
                        (unsigned)state_len_min, (unsigned)state_len_max,
                        (unsigned)trig_guard,
                        (unsigned)rumble_ok_n, (unsigned)rumble_fail_n,
                        (unsigned)rumble_rx_n,
                        (unsigned)rumble_last_big,
                        (unsigned)rumble_last_small,
                        (unsigned)sc_mount_n, (unsigned)sc_umount_n);
      if (pn > 0) tud_cdc_write(pb, (uint32_t)pn);
    } else if (ch == 'R') {
      // Rumble self-test. The whole path is X360 OUT -> shared state ->
      // 0x80 output report on the SC's interrupt OUT EP, so a pulse here
      // exercises everything a game would except the game itself. The
      // counters tell "sent" (ok) from "the controller refused it" (fail);
      // the biggest silent failure mode is an SC interface with no OUT EP,
      // which tuh_hid_send_report() reports as a plain false.
      rumble_selftest_start();
    } else if (ch == 'M') {
      rumble_stress = !rumble_stress;
      if (!rumble_stress) {
        sc_rumble_big   = 0;
        sc_rumble_small = 0;
        rumble_changed  = true;
      }
      tud_cdc_write_str(rumble_stress
          ? "-- rumble STRESS on: one OUT report every 4 ms (game-rate). "
            "Hold RT and watch d= / b=.\r\n"
          : "-- rumble stress off\r\n");
    } else if (ch == 't' || ch == 'T') {
      trig_guard = !trig_guard;
      tud_cdc_write_str(trig_guard
          ? "-- trigger guard ON (impossible falls are held)\r\n"
          : "-- trigger guard OFF (raw value straight through)\r\n");
    } else if (ch == 'h') {
      send_handshake_to_sc();
      char hb[96];
      int hn = snprintf(hb, sizeof(hb), "-- handshake sent (aggressive=%u len=%u)\r\n",
                        (unsigned)hs_aggressive, (unsigned)hs_len);
      if (hn > 0) tud_cdc_write(hb, (uint32_t)hn);
    } else if (ch == 'l') {
      hs_len = (uint16_t)((hs_len == 63u) ? 64u : (hs_len == 64u) ? 65u : 63u);
      send_handshake_to_sc();
      char lb[96];
      int ln = snprintf(lb, sizeof(lb),
                        "-- handshake payload = %u bytes, ID %s\r\n",
                        (unsigned)hs_len,
                        hs_incl_id ? "included" : "in wValue");
      if (ln > 0) tud_cdc_write(lb, (uint32_t)ln);
    } else if (ch == 'r') {
      probe_start();
      tud_cdc_write_str("\r-- probing feature report IDs 00..1f (GET_REPORT)\r\n");
    } else if (ch == 'd') {
      dd_start();
      tud_cdc_write_str("\r-- reading configuration + report descriptors\r\n");
    } else if (ch == 'x') {
      dd_dump_full();
    } else if (ch == 'k') {
      kp_want = true;
      kp_i = 0;
      kp_busy = false;
      kp_last_ms = 0;
      tud_cdc_write_str("\r-- control probe: SET_IDLE, SET_REPORT, GET_REPORT, baseline\r\n");
    } else if (ch == 'i') {
      hs_incl_id = !hs_incl_id;
      send_handshake_to_sc();
      char ib[96];
      int in = snprintf(ib, sizeof(ib),
                        "-- handshake ID %s the payload\r\n",
                        hs_incl_id ? "included in" : "outside");
      if (in > 0) tud_cdc_write(ib, (uint32_t)in);
    } else if (ch == 'H') {
      hs_aggressive = !hs_aggressive;
      send_handshake_to_sc();
      tud_cdc_write_str(hs_aggressive
          ? "-- handshake: + mouse sens 0, pad modes 0\r\n"
          : "-- handshake: lizard off + IMU raw only\r\n");
    } else if (ch == 'v' || ch == 'V') {
      diag_live = !diag_live;
      tud_cdc_write_str(diag_live ? "\r\n-- live single-line view\r\n"
                                  : "\r\n-- scrolling log view\r\n");
    } else if (ch == 'b' || ch == 'B') {
      // Reboot to the ROM USB bootloader so the UF2 can be dragged on without
      // reaching for BOOT/RESET. Requires the controller to re-handshake after
      // the next power-up, which it does automatically.
      boot_requested = true;
    }
  }
}

#endif  // CFG_TUD_CDC

//--------------------------------------------------------------------
// Shared state (cross-core)
//--------------------------------------------------------------------
// core1 (host) publishes the X360 state, then sets x360_dirty (data-then-flag).
// core0 (device) copies it into cur_state when dirty, and always serves
// cur_state on IN polls (a real X360 answers every IN poll with current state).
static volatile uint8_t x360_state[X360_IN_LEN];
static volatile bool    x360_dirty;
static uint8_t          cur_state[X360_IN_LEN];   // core0-only

#if CFG_TUD_VENDOR
// Gate that keeps one report per IN transfer. TinyUSB calls the tx callback
// when the host has collected a transfer; until then, queueing another report
// would let one transfer span several 32-byte packets and mix report bytes.
static volatile bool x360_tx_idle = true;

void tud_vendor_tx_cb(uint8_t itf, uint32_t sent_bytes) {
  (void) itf;
  (void) sent_bytes;
  x360_tx_idle = true;
}

#if RUMBLE_TICK_PROBE
// One-off diagnostic tick (see RUMBLE_TICK_PROBE). Fires at most once every 2 s
// so a steady stream of host packets is a slow tick, not a buzz.
static void rumble_probe_tick(void) {
  static uint32_t last_ms;
  uint32_t const ms = to_ms_since_boot(get_absolute_time());
  if ((uint32_t)(ms - last_ms) >= 2000u) {
    last_ms = ms;
    sc_rumble_big        = 200;
    sc_rumble_small      = 200;
    rumble_changed       = true;
    rumble_test_until_ms = ms + 150u;
  }
}
#endif

// Control-transfer rumble.
//
// Real 360 pads receive feedback on the interrupt OUT endpoint, and that is what
// the code above handles. But a host is free to use SET_REPORT on the vendor
// interface instead, and this TinyUSB revision routes interface control requests
// to this callback (the vendor class driver's control_xfer_cb IS this function).
//
// Accept OUT requests that carry data and treat the payload as a rumble packet:
// the 8-byte 360 layout (motors at [3]/[4]), or a short 1/2-byte form some
// stacks use. Anything else still STALLs, which is exactly the previous
// behaviour, so this cannot regress enumeration.
static uint8_t rumble_ctl_buf[64];

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                tusb_control_request_t const *req) {
  if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD ||
      req->bmRequestType_bit.direction != TUSB_DIR_OUT ||
      req->wLength == 0u || req->wLength > sizeof(rumble_ctl_buf)) {
    return false;
  }

  if (stage == CONTROL_STAGE_SETUP) {
    return tud_control_xfer(rhport, req, rumble_ctl_buf, req->wLength);
  }
  if (stage != CONTROL_STAGE_ACK) {
    return true;
  }

  uint16_t const n = req->wLength;
  uint8_t big = 0u, small = 0u;
  if (n >= 8u)      { big = rumble_ctl_buf[3]; small = rumble_ctl_buf[4]; }
  else if (n == 2u) { big = rumble_ctl_buf[0]; small = rumble_ctl_buf[1]; }
  else if (n == 1u) { big = small = rumble_ctl_buf[0]; }

  if (big != 0u || small != 0u) {
    sc_rumble_big   = big;
    sc_rumble_small = small;
    rumble_changed  = true;     // data-then-flag
  }
#if RUMBLE_TICK_PROBE
  rumble_probe_tick();
#endif
  return true;
}
#endif

// core0 (device) publishes the host's X360 OUT rumble; core1 (host) forwards it
// to the SC and re-sends while active. The variables themselves live up with the
// console state, because the console keys publish rumble too.

//--------------------------------------------------------------------
// core1-local (Steam Controller tracking + SC-side sends)
//--------------------------------------------------------------------
static uint32_t last_rumble_send_us;
static uint32_t last_handshake_us;

// Called from the core0 console. It only publishes the request; core1 owns the
// actual sends, so this is the same path a game's rumble takes.
#if CFG_TUD_CDC
static void rumble_selftest_start(void) {
  rumble_test_until_ms = to_ms_since_boot(get_absolute_time()) + 600u;
  sc_rumble_big   = 180;
  sc_rumble_small = 180;
  rumble_changed  = true;                 // data-then-flag
  char rb[176];
  int rn = snprintf(rb, sizeof(rb),
                    "\r\n-- rumble pulse 600 ms at %u/%u "
                    "(ok=%u fail=%u hostOut=%u last=%u/%u)\r\n",
                    (unsigned)sc_rumble_big, (unsigned)sc_rumble_small,
                    (unsigned)rumble_ok_n, (unsigned)rumble_fail_n,
                    (unsigned)rumble_rx_n,
                    (unsigned)rumble_last_big, (unsigned)rumble_last_small);
  if (rn > 0) tud_cdc_write(rb, (uint32_t)rn);
}
#endif

static inline uint32_t now_us(void) {
  return (uint32_t) (uint64_t) get_absolute_time();
}

// publish a 20-byte X360 state to the shared buffer (core1 context)
static void publish_state(uint8_t const *st) {
  for (int i = 0; i < X360_IN_LEN; i++) x360_state[i] = st[i];
  x360_dirty = true;                    // data-then-flag
}

// pick up the latest published state into cur_state (core0 context)
#if CFG_TUD_VENDOR
static void consume_state(void) {
  if (!x360_dirty) return;
  for (int i = 0; i < X360_IN_LEN; i++) cur_state[i] = x360_state[i];
  x360_dirty = false;
}
#endif

//--------------------------------------------------------------------
// Steam Controller (Triton) -> SC-side sends (core1 context)
//--------------------------------------------------------------------
// 64-byte handshake feature report (report ID 0x01), per SDL MaintainTritonState:
//   lizard mode OFF (setting 9 = 0) + IMU raw (setting 48 = 0x18 = raw accel|gyro)
//
// The controller was measured still emitting lizard-mode MOUSE reports
// (id 0x40: buttons + dx/dy) while the pad was touched, and in that mode the
// two trigger fields of the state report are corrupted - which is the actual
// RT/LT dropout. So the handshake is now sent far more often (250 ms, not 3 s)
// and its completion result is tracked, because a silent SET_REPORT failure and
// a watchdog that re-enables lizard mode look identical from the outside.
static void hs_complete(tuh_xfer_t *xfer) {
  hs_busy = false;
  hs_last_rc = (uint8_t) xfer->result;
  if (xfer->result == XFER_RESULT_SUCCESS) hs_ok_n++; else hs_fail_n++;
}

// Which interface the handshake goes to. The config-descriptor sweep below
// fills this in with the one that actually accepts it, so a multi-interface
// device configures itself instead of us assuming interface 0.
static uint8_t hs_resolve_itf(void) {
  if (hs_itf != 0xFFu) return hs_itf;
  tuh_itf_info_t info;
  if (tuh_hid_itf_get_info(sc_dev, sc_itf, &info)) return info.desc.bInterfaceNumber;
  return sc_itf;
}

static void hs_send(uint8_t itf_num, tuh_xfer_cb_t cb) {
  static uint8_t buf[72];
  static tusb_control_request_t req;
  memset(buf, 0, sizeof(buf));
  // Payload layout (SDL steam/controller_structs.h, #pragma pack(1)):
  //   [0] report ID = 0x01, and it IS part of the data stage: the controller
  //       accepts 64 bytes (ID first) and rejects the same payload without the
  //       ID. Verified from Windows with hidapi.
  //   [1] type   = ID_SET_SETTINGS_VALUES (0x87)
  //   [2] length = size of the settings that follow, IN BYTES. ControllerSetting
  //                is {u8 num; u16 value} packed = 3 bytes, so one setting is 3,
  //                two settings are 6. Writing the COUNT here (which is what we
  //                did for months) makes the length smaller than a single
  //                setting and the controller STALLs the request.
  //   [3..]      settings, 3 bytes each: num, value u16 LE
  buf[0] = 0x01;                // report ID, also sent in the data stage
  buf[1] = 0x87;                // type = SET_SETTINGS_VALUES
  uint8_t n = 0, o = 3;
  buf[o++] = 9;  buf[o++] = 0x00; buf[o++] = 0x00; n++;  // lizard mode OFF
  buf[o++] = 48; buf[o++] = 0x18; buf[o++] = 0x00; n++;  // IMU raw accel|gyro
  if (hs_aggressive) {
    buf[o++] = 0;  buf[o++] = 0x00; buf[o++] = 0x00; n++;  // mouse sensitivity 0
    buf[o++] = 7;  buf[o++] = 0x00; buf[o++] = 0x00; n++;  // left pad mode off
    buf[o++] = 8;  buf[o++] = 0x00; buf[o++] = 0x00; n++;  // right pad mode off
  }
  buf[2] = (uint8_t)(n * 3u);   // BYTES, not the number of settings

  // bmRequestType from the BITFIELD, never by OR-ing the enum values: in
  // TinyUSB TUSB_REQ_TYPE_CLASS and TUSB_REQ_RCPT_INTERFACE are field VALUES
  // (1 and 1), not masks, so `OUT|CLASS|INTERFACE` is 0|1|1 = 0x01 - a
  // standard request that the device correctly STALLs. That single mistake is
  // what made every handshake attempt fail, including the ones that already had
  // the payload length right.
  req.bmRequestType_bit.recipient = TUSB_REQ_RCPT_INTERFACE;
  req.bmRequestType_bit.type      = TUSB_REQ_TYPE_CLASS;
  req.bmRequestType_bit.direction = TUSB_DIR_OUT;
  req.bRequest = HID_REQ_CONTROL_SET_REPORT;
  req.wValue   = tu_htole16((uint16_t)((HID_REPORT_TYPE_FEATURE << 8) | hs_id));
  req.wIndex   = tu_htole16((uint16_t) itf_num);
  req.wLength  = tu_htole16(hs_incl_id ? (uint16_t)(hs_len + 1u) : hs_len);

  tuh_xfer_t xfer;
  memset(&xfer, 0, sizeof(xfer));
  xfer.daddr       = sc_dev;
  xfer.setup       = &req;
  xfer.buffer      = hs_incl_id ? &buf[0] : &buf[1];
  xfer.complete_cb = cb;
#if CFG_TUD_CDC
  // One-shot proof that the setup packet is now a real class request:
  // expect 21 09 01 03 00 00 3f 00 (0x21 = class|interface|OUT).
  static bool hs_shown;
  if (!hs_shown && tud_cdc_connected()) {
    hs_shown = true;
    char b[80];
    uint8_t const *s = (uint8_t const *) &req;
    int n = snprintf(b, sizeof(b), "\r-- handshake setup:");
    for (uint8_t k = 0; k < 8u; k++) {
      n += snprintf(b + n, sizeof(b) - (size_t)n, " %02x", s[k]);
    }
    n += snprintf(b + n, sizeof(b) - (size_t)n, "\r\n");
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
#endif
  if (tuh_control_xfer(&xfer)) hs_busy = true;
}

static void send_handshake_to_sc(void) {
  if (!sc_mounted || hs_busy) return;
  hs_send(hs_resolve_itf(), hs_complete);
}

// Feature-report probe: GET_REPORT every ID 0x00..0x1F, read-only.
//
// The handshake has been STALLed by this controller on every attempt, which
// means "feature report 0x01 of that length does not exist". A GET_REPORT for
// an ID that DOES exist returns its current contents instead of stalling, so
// probing finds the real ID and length without writing anything - and the bytes
// that come back show whether the ID is part of the payload (payload starting
// with 0x01) or separate (payload starting with the 0x87 type byte).
//--------------------------------------------------------------------
static volatile bool probe_want;      // 'r' requested a sweep
#if CFG_TUD_CDC
static uint8_t  probe_buf[64];
static volatile bool probe_busy;
static uint8_t  probe_id;             // next ID to try (0x20 = done)
static uint8_t  probe_ok_mask[4];     // which IDs answered
static uint16_t probe_first_len;      // payload length of the first success
static uint32_t probe_last_ms;
static tusb_control_request_t probe_req;

static void probe_complete(tuh_xfer_t *xfer) {
  probe_busy = false;
  if (xfer->result == XFER_RESULT_SUCCESS) {
    probe_ok_mask[probe_id >> 3] |= (uint8_t)(1u << (probe_id & 7u));
    if (probe_first_len == 0u && xfer->actual_len > 0u) {
      probe_first_len = (uint16_t) xfer->actual_len;
    }
    char b[160];
    int o = snprintf(b, sizeof(b), "\r-- GET_REPORT id=%02x ok len=%u bytes:",
                     (unsigned)probe_id, (unsigned)xfer->actual_len);
    for (uint8_t k = 0; k < 12u && o < (int)sizeof(b) - 4; k++) {
      o += snprintf(b + o, sizeof(b) - (size_t)o, " %02x", probe_buf[k]);
    }
    o += snprintf(b + o, sizeof(b) - (size_t)o, "\n");
    if (o > 0) tud_cdc_write(b, (uint32_t)o);
  }
  probe_id++;                   // done with this ID, move to the next
}

static void probe_start(void) {
  probe_want  = true;
  probe_id    = 0;
  probe_first_len = 0;
  probe_ok_mask[0] = probe_ok_mask[1] = probe_ok_mask[2] = probe_ok_mask[3] = 0;
  probe_last_ms = 0;
}

// Called from the core1 loop; sends one probe at a time, 20 ms apart.
static void probe_poll(uint32_t now_ms) {
  if (!probe_want || probe_busy) return;
  if (probe_id >= 0x20u) {
    probe_want = false;
    // Adopt the first ID that answered, if any.
    for (uint8_t id = 0; id < 0x20u; id++) {
      if (probe_ok_mask[id >> 3] & (uint8_t)(1u << (id & 7u))) {
        hs_id = id;
        break;
      }
    }
    if (probe_first_len >= 8u && probe_first_len <= 64u) {
      hs_len = probe_first_len;   // the device just told us the real size
    }
    char b[112];
    int o = snprintf(b, sizeof(b),
                     "-- probe done, accepted feature IDs:");
    for (uint8_t id = 0; id < 0x20u; id++) {
      if (probe_ok_mask[id >> 3] & (uint8_t)(1u << (id & 7u)))
        o += snprintf(b + o, sizeof(b) - (size_t)o, " %02x", (unsigned)id);
    }
    o += snprintf(b + o, sizeof(b) - (size_t)o, " (hs_id=%02x)\r\n",
                  (unsigned)hs_id);
    if (o > 0) tud_cdc_write(b, (uint32_t)o);
    return;
  }
  if ((uint32_t)(now_ms - probe_last_ms) < 20u) return;
  probe_last_ms = now_ms;

  uint8_t itf_num = sc_itf;
  tuh_itf_info_t info;
  if (tuh_hid_itf_get_info(sc_dev, sc_itf, &info)) itf_num = info.desc.bInterfaceNumber;
  memset(probe_buf, 0, sizeof(probe_buf));
  probe_req.bmRequestType_bit.recipient = TUSB_REQ_RCPT_INTERFACE;
  probe_req.bmRequestType_bit.type      = TUSB_REQ_TYPE_CLASS;
  probe_req.bmRequestType_bit.direction = TUSB_DIR_IN;
  probe_req.bRequest = HID_REQ_CONTROL_GET_REPORT;
  probe_req.wValue   = tu_htole16((uint16_t)((HID_REPORT_TYPE_FEATURE << 8) | probe_id));
  probe_req.wIndex   = tu_htole16((uint16_t) itf_num);
  probe_req.wLength  = tu_htole16(64);

  tuh_xfer_t xfer;
  memset(&xfer, 0, sizeof(xfer));
  xfer.daddr       = sc_dev;
  xfer.setup       = &probe_req;
  xfer.buffer      = probe_buf;
  xfer.complete_cb = probe_complete;
  if (tuh_control_xfer(&xfer)) {
    probe_busy = true;
  } else {
    probe_id++;                 // could not even submit: skip this ID
  }
}
#endif


static bool send_rumble_to_sc(uint8_t big, uint8_t small) {
  // 2015 haptics use feature reports, not this output report; do not pretend.
  if (!sc_mounted || sc_model != SC_MODEL_TRITON) return false;
  // A 40 ms re-send can land while the previous transfer is still on the wire.
  // That is not an error, so skip quietly instead of piling up failed sends.
  if (!tuh_hid_send_ready(sc_dev, sc_itf)) return false;
  // 10-byte output report (tuh_hid_send_report prepends report ID 0x80):
  //   [1]=type [2..3]=intensity [4..5]=left(u16) [6]=left gain
  //   [7..8]=right(u16) [9]=right gain
  //   left motor = X360 low-freq (big), right motor = X360 high-freq (small)
  uint8_t r[9];
  uint16_t const left  = (uint16_t) big   * 257u;  // 0..255 -> 0..65535
  uint16_t const right = (uint16_t) small * 257u;
  r[0] = 0;                       // type
  r[1] = 0; r[2] = 0;             // intensity
  r[3] = (uint8_t)(left  & 0xff);
  r[4] = (uint8_t)(left  >> 8);
  r[5] = 0;                       // left gain
  r[6] = (uint8_t)(right & 0xff);
  r[7] = (uint8_t)(right >> 8);
  r[8] = 0;                       // right gain
  // Returns false if the interface has no interrupt OUT endpoint, which is the
  // one thing that would make rumble silently impossible. Count it so the
  // console can tell "sent" from "the controller refused it".
  bool const ok = tuh_hid_send_report(sc_dev, sc_itf, 0x80, r, 9);
  if (ok) {
    rumble_ok_n++;
    rumble_last_big   = big;
    rumble_last_small = small;
  } else {
    rumble_fail_n++;
  }
  return ok;
}

//--------------------------------------------------------------------
// core1: PIO-USB host
//--------------------------------------------------------------------
void core1_main(void) {
  sleep_ms(10);

  // Pass PIO configuration to the host stack; must be before tuh_init()
  pio_usb_configuration_t pio_cfg = PIO_USB_DEFAULT_CONFIG;
  tuh_configure(1, TUH_CFGID_RPI_PIO_USB_CONFIGURATION, &pio_cfg);

  tuh_init(1);

  while (true) {
    tuh_task();

    uint32_t const now = now_us();

#if CFG_TUD_CDC
    // Feature-report probe ('r'), descriptor pull ('d'), control probe ('k').
    probe_poll(to_ms_since_boot(get_absolute_time()));
    dd_poll(to_ms_since_boot(get_absolute_time()));
    kp_poll(to_ms_since_boot(get_absolute_time()));
#endif
    // SC handshake: at mount + every HANDSHAKE_INTERVAL_US. Paused while a
    // probe or descriptor pull is running so they cannot fight over the
    // control endpoint.
    if (sc_mounted && sc_model == SC_MODEL_TRITON && !probe_want && !kp_want &&
        (dd_state == 0u || dd_state >= 4u) &&
        !hs_busy && (now - last_handshake_us) >= HANDSHAKE_INTERVAL_US) {
      send_handshake_to_sc();
      last_handshake_us = now;
    }

    // 2015 bring-up. Waits for the first state report (the controller discards
    // settings written before it starts streaming), clears the emulated
    // keyboard/mouse mappings once, then sends the CONFIGURE packet and repeats
    // it with different IMU-mode values until accel/gyro actually appear.
    if (sc_model == SC_MODEL_2015 && sc_mounted && !sc2015_init_busy) {
      uint32_t const ms = to_ms_since_boot(get_absolute_time());
      if ((int32_t)(ms - sc2015_next_ms) >= 0) {
        if (sc2015_phase == 1u) {
          if (sc2015_seen_state) {
            static const uint8_t c[] = { 0x81 };
            sc2015_send(c, (uint8_t)sizeof(c));
            sc2015_phase   = 2u;
            sc2015_next_ms = ms + 150u;
          }
        } else if (sc2015_phase == 2u) {
          // Always send at least one packet (it also carries the pad modes);
          // after that, stop as soon as the IMU is confirmed streaming.
          if (sc2015_try >= SC2015_CFG_TRIES ||
              (sc2015_try > 0u && sc2015_imu_ok)) {
            sc2015_phase = sc2015_haptics_done ? 0u : 4u;
            sc2015_next_ms = ms;
          } else {
            // Byte-for-byte the CONFIGURE packet sc-controller sends to a wired
            // 2015: one 64-byte SET_REPORT carrying a 0x87 settings block of
            // seven (register, u16 LE) triples. Single-register writes like
            // "0x87 03 30 18 00" are ACKed but never applied by this firmware.
            static const uint8_t base[] = {
              0x87, 0x15,              // SET_SETTINGS, 21 payload bytes
              0x29, 0x00, 0x00,        //  41 haptic intensity, mouse mode = 0
              0x46, 0x00, 0x00,        //  70 haptics enabled = 0
              0x31, 0x02, 0x00,        //  49 wireless packet version = 2
              0x08, 0x00, 0x00,        //   8 right trackpad mode = absolute mouse
              0x07, 0x00, 0x00,        //   7 left trackpad mode  = absolute mouse
              0x30, 0x14, 0x00,        //  48 IMU mode (patched below)
              0x2e, 0x00, 0x00,        //  46 raw joystick off
            };
            uint8_t pkt[sizeof(base)];
            memcpy(pkt, base, sizeof(pkt));
            sc2015_mode = sc2015_imu_modes[sc2015_try % 3u];
            pkt[18] = sc2015_mode;
            sc2015_send(pkt, (uint8_t)sizeof(pkt));
            sc2015_try++;
            sc2015_phase   = 3u;
            sc2015_next_ms = ms + 600u;
          }
        } else if (sc2015_phase == 3u) {
          // Observation window over: retry with the next IMU mode if the sensor
          // is still silent.
          sc2015_phase   = sc2015_imu_ok
                           ? (sc2015_haptics_done ? 0u : 4u)
                           : 2u;
          sc2015_next_ms = ms;
        } else if (sc2015_phase == 4u) {
          // Safety net for the autonomous haptics: the main block already sets
          // HAPTICS_ENABLED and the mouse-mode intensity, but this firmware may
          // only honour the exact 21-byte shape, so also try the global
          // intensity and a hard negative master gain in case those are the
          // ones this unit uses. Inaudible either way.
          static const uint8_t c[] = {
            0x87, 0x09,             // SET_SETTINGS, 9 payload bytes
            0x4f, 0x00, 0x00,       //  79 haptic intensity = 0
            0x4c, 0xd8, 0xff,       //  76 master gain = -40 dB
            0x18, 0x00, 0x00,       //  24 smooth absolute mouse = 0
          };
          sc2015_send(c, (uint8_t)sizeof(c));
          sc2015_haptics_done = true;
          sc2015_phase = 0u;
        }
      }
    }

    // Rumble: send on change, re-send every 40 ms while active (SC HW watchdog).
    // Rapid host changes are coalesced to one report per 10 ms: a game can
    // change an effect every frame, and forwarding every change triples the OUT
    // traffic for no perceptible benefit. A stop always goes out immediately so
    // rumble never lingers.
    {
      uint32_t const since_last = now - last_rumble_send_us;
      if (rumble_changed) {
        uint8_t const big   = sc_rumble_big;
        uint8_t const small = sc_rumble_small;
        bool const stopping = (big == 0u && small == 0u);
        if (stopping || !rumble_active || since_last >= RUMBLE_MIN_INTERVAL_US) {
          rumble_changed = false;
          rumble_active  = !stopping;
          send_rumble_to_sc(big, small);
          last_rumble_send_us = now;
        }
      } else if (rumble_active && since_last >= RUMBLE_RESEND_US) {
        send_rumble_to_sc(sc_rumble_big, sc_rumble_small);
        last_rumble_send_us = now;
      }
    }

    // 'M' rumble stress. A game that updates its effect every frame makes the
    // host send OUT packets at up to ~250 Hz; this drives the same rate at the
    // SC without needing a gamepad host, so the "does an OUT flood disturb the
    // trigger fields?" question can be answered in the console build.
    if (rumble_stress && sc_mounted) {
      static uint32_t last_stress_us;
      static uint8_t  phase;
      if ((uint32_t)(now - last_stress_us) >= 4000u) {
        last_stress_us = now;
        phase = (uint8_t)(phase + 23u);
        uint8_t const v = (uint8_t)(120u + (phase & 0x7Fu));   // 120..247
        send_rumble_to_sc(v, (uint8_t)(255u - v));
      }
    }

    // Manual rumble test ('r' on the CDC console). Runs on core1 because this
    // is where the SC output reports are sent; the console only sets a
    // deadline. Ending the pulse is a normal change, so the stop packet goes
    // out through the same path.
    if (rumble_test_until_ms != 0u) {
      uint32_t const now_ms = to_ms_since_boot(get_absolute_time());
      if ((int32_t)(now_ms - rumble_test_until_ms) >= 0) {
        rumble_test_until_ms = 0u;
        sc_rumble_big   = 0;
        sc_rumble_small = 0;
        rumble_changed  = true;
#if CFG_TUD_CDC
        char rb[128];
        int rn = snprintf(rb, sizeof(rb),
                          "\r\n-- rumble test done: ok=%u fail=%u hostOut=%u "
                          "last=%u/%u\r\n",
                          (unsigned)rumble_ok_n, (unsigned)rumble_fail_n,
                          (unsigned)rumble_rx_n,
                          (unsigned)rumble_last_big,
                          (unsigned)rumble_last_small);
        if (rn > 0) tud_cdc_write(rb, (uint32_t)rn);
#endif
      }
    }
  }
}

//--------------------------------------------------------------------
// Live trim: a two-button chord plus the D-pad.
//   small centre + LB + D-pad up / down     gyro output rate   (faster / slower)
//   small centre + RB + D-pad right / left  touchpad rate      (faster / slower)
//
// Deliberately awkward to trigger: the chord must be held for TRIM_HOLD_US
// before anything changes, and the D-pad is only swallowed once the chord has
// actually engaged. A momentary hit during play does nothing.
//
// Values are RAM-only; whatever you land on becomes a profile (see fw_config.h).
//--------------------------------------------------------------------

#define SC_DPAD_UP    (1u << 13)
#define SC_DPAD_DOWN  (1u << 10)
#define SC_DPAD_RIGHT (1u << 11)
#define SC_DPAD_LEFT  (1u << 12)
#define SC_DPAD_ALL   (SC_DPAD_UP | SC_DPAD_DOWN | SC_DPAD_RIGHT | SC_DPAD_LEFT)

static uint32_t trim_start_us;   // when the chord was first seen (0 = not held)
static uint32_t trim_last_us;    // last adjustment step

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// Returns true once the chord has been held long enough to be "engaged", which
// is also the signal to swallow the D-pad.
static bool trim_update(bool gyro_mod, bool pad_mod, uint32_t sc_btn) {
  uint32_t const now = now_us();

  if (!gyro_mod && !pad_mod) {
    trim_start_us = 0u;
    trim_last_us  = 0u;
    return false;
  }
  if (trim_start_us == 0u) trim_start_us = now;
  if ((uint32_t)(now - trim_start_us) < TRIM_HOLD_US) return false;

  uint32_t const dir = sc_btn & SC_DPAD_ALL;
  if (dir != 0u &&
      (trim_last_us == 0u || (uint32_t)(now - trim_last_us) >= TRIM_REPEAT_US)) {
    trim_last_us = now;

    if (gyro_mod) {
      if (dir & SC_DPAD_UP) {
        gyro_yaw_gain   *= TRIM_STEP_GYRO;
        gyro_pitch_gain *= TRIM_STEP_GYRO;
      }
      if (dir & SC_DPAD_DOWN) {
        gyro_yaw_gain   /= TRIM_STEP_GYRO;
        gyro_pitch_gain /= TRIM_STEP_GYRO;
      }
    }
    if (pad_mod) {
      if (dir & SC_DPAD_RIGHT) pad_cfg_r.gain *= TRIM_STEP_PAD;
      if (dir & SC_DPAD_LEFT)  pad_cfg_r.gain /= TRIM_STEP_PAD;
    }

    gyro_yaw_gain   = clampf(gyro_yaw_gain,   GYRO_GAIN_MIN, GYRO_GAIN_MAX);
    gyro_pitch_gain = clampf(gyro_pitch_gain, GYRO_GAIN_MIN, GYRO_GAIN_MAX);
    pad_cfg_r.gain  = clampf(pad_cfg_r.gain,  PAD_GAIN_MIN,  PAD_GAIN_MAX);
  }
  return true;
}

//--------------------------------------------------------------------
// Reboot into the ROM USB bootloader ("RPI-RP2" drive) without touching the
// board: hold LB + RB + the "..." (Steam) button for boot_combo_us. None of the
// three takes part in a trim chord, and no game holds all three together for
// three seconds, so this cannot fire during normal play.
//
// The 2015 uses a shorter hold: its own Steam long-press powers the controller
// off at roughly the 3 s mark, which would kill the chord halfway.
//--------------------------------------------------------------------
#define BOOT_COMBO_US  (3000u * 1000u)
#define BOOT_COMBO_2015_US (1200u * 1000u)

static bool     boot_combo_active;
static uint32_t boot_combo_start_us;
static uint32_t boot_combo_us = BOOT_COMBO_US;

static void boot_combo_update(bool held) {
  if (!held) {
    boot_combo_active   = false;
    boot_combo_start_us = 0u;
    return;
  }
  uint32_t const now = now_us();
  if (!boot_combo_active) {
    boot_combo_active   = true;
    boot_combo_start_us = now;
    return;
  }
  if (!boot_requested && (uint32_t)(now - boot_combo_start_us) >= boot_combo_us) {
    boot_requested = true;
  }
}

//--------------------------------------------------------------------
// Mapping tables now live in fw_config->btn_map (see fw_config.h), so a
// profile can remap any Steam Controller bit onto any X360 button, including
// the four back grips.
//--------------------------------------------------------------------

// Analogue trigger -> X360 byte 0..255, normalised to its own usable span, with
// the top of the travel latched so the reported value cannot flicker between
// 255 and 254 while another button is being pressed. use_latch comes from the
// profile (FW_FLAG_TRIG_LATCH); off means a straight analog reading, keeping the
// full resolution at the top of the stroke for games that want it.
static uint8_t trig_to_u8(int32_t raw, int32_t rest, uint8_t max_pct,
                         uint8_t *latched, uint8_t *low_n, bool use_latch) {
  int32_t const span = 32767 - rest;
  int32_t v = raw - rest;
  if (v < 0) v = 0;
  else if (v > span) v = span;
  // max_pct of the travel counts as full scale, so a shorter pull reads 100%.
  // 100 leaves the stock behaviour; 50 is a hair trigger.
  int32_t const full = (span * (int32_t)max_pct) / 100;
  int32_t n32 = (v * 255 + full / 2) / full;
  if (n32 > 255) n32 = 255;
  uint8_t const n = (uint8_t)n32;
  if (!use_latch) {
    *latched = 0u;
    *low_n   = 0u;
    return n;
  }
  if (n >= TRIG_FULL_ON) {
    *latched = 1u;
    *low_n = 0u;
  } else if (*latched) {
    // Release only after the value has stayed below the band for a few
    // reports, so a momentary dip cannot report "not pressed".
    if (n < TRIG_FULL_OFF) {
      if (++*low_n >= TRIG_LATCH_HOLD) { *latched = 0u; *low_n = 0u; }
    } else {
      *low_n = 0u;
    }
  }
  return *latched ? 255u : n;
}

static uint8_t trig_latched_l, trig_latched_r;
static uint8_t trig_low_l, trig_low_r;

// Radial gate on one physical stick, in percent of the half-range. 0 passes
// everything through, 100 ignores the stick entirely. A gate, not a rescale, so
// a small dead zone does not change the feel anywhere outside it.
static void stick_gate(int16_t *x, int16_t *y, uint8_t dz_pct) {
  if (dz_pct == 0u) return;
  if (dz_pct >= 100u) { *x = 0; *y = 0; return; }
  int32_t const lim = (int32_t)dz_pct * 32767 / 100;
  int64_t const m2  = (int64_t)*x * *x + (int64_t)*y * *y;
  if (m2 <= (int64_t)lim * lim) { *x = 0; *y = 0; }
}

// Median-of-3 history for the trigger inputs, so a single bad sample cannot
// reach the report. Costs one report (~4 ms) of latency.
static int16_t trig_med_l[3], trig_med_r[3];
static uint8_t trig_med_i;

static int16_t median3(int16_t const *v) {
  int16_t a = v[0], b = v[1], c = v[2], t;
  if (a > b) { t = a; a = b; b = t; }
  if (b > c) { t = b; b = c; c = t; }
  if (a > b) { t = a; a = b; b = t; }
  return b;
}

// Falling-edge guard on each trigger.
//
// This is the WORKING mitigation, not just a band-aid: the controller spends
// its time in lizard mode, where the pad and both triggers are mouse input
// (report 0x40) and the two trigger fields of the state report arrive zeroed
// or as nonsense (negative counts) for as long as that lasts.
//
// But lizard mode is also a gift: report 0x40 carries the triggers as mouse
// BUTTON bits, and those never glitch. So the guard holds a fall that is
// physically impossible and, crucially, keeps holding while the mouse bit says
// the trigger is still down. The 300 ms timeout only applies when the bit says
// released, which means a corrupt window of any length can no longer look like
// a release - and a real release still ramps through untouched.
//
// There is a second authority that works with lizard mode OFF: the controller's
// digital "fully pressed" bit (button bits 23/27). It only sets at the end of
// the stroke, but a full pull is exactly when a corrupted analog field would
// fake a release, so either bit is enough to keep holding.
//
// Rising edges are followed immediately (a press must never be late).
#define TRIG_GUARD_PCT      45       // a fall beyond this fraction is not real
#define TRIG_GUARD_MIN      12000    // below this the guard stays out of the way
#define TRIG_GUARD_HOLD_MS  600      // flat drop, bridging rare in-game dropouts
#define TRIG_GUARD_MOVE     1200     // "the low value is alive" threshold

typedef struct {
  int16_t  held;      // value the guard is reporting
  int16_t  low;       // value the suspicious fall landed on
  int16_t  move;      // largest deviation from `low` seen since
  bool     active;
  uint32_t t0;        // start of the suspicious fall
} trig_guard_t;

static trig_guard_t g_guard_l, g_guard_r;

static int16_t trig_guard_apply(int16_t v, trig_guard_t *g, uint32_t now_ms,
                                bool digi_down) {
  if (!trig_guard) { g->held = v; g->active = false; return v; }
  int32_t const was = g->held;
  if (v >= g->held) {            // rising or equal: always take it
    g->held = v;
    g->active = false;
    return v;
  }
  if (was <= TRIG_GUARD_MIN) {   // near/below the press point: leave it alone
    g->held = v;
    g->active = false;
    return v;
  }
  if ((int32_t)v * 100 >= was * TRIG_GUARD_PCT) {   // plausible ramp down
    g->held = v;
    g->active = false;
    return v;
  }
  if (!g->active) {
    g->active = true;
    g->t0     = now_ms;
    g->low    = v;
    g->move   = 0;
  } else {
    int32_t const d  = (int32_t)v - g->low;
    int32_t const ad = (d < 0) ? -d : d;
    if (ad > g->move) g->move = (int16_t)ad;
    if (g->move > TRIG_GUARD_MOVE) {
      // The low value is moving: that is a finger, follow it.
      g->held = v;
      g->active = false;
      return v;
    }
    // A negative trigger is not a physical reading - no finger position can
    // produce one - so it is never accepted, whatever the timer says.
    if (v < 0) return g->held;
    // The mouse bit from report 0x40 is the authority on "still pressed". While
    // it is set, hold for as long as the corrupt window lasts; only fall back to
    // the timeout when it says the trigger is up.
    if ((uint32_t)(now_ms - g->t0) > TRIG_GUARD_HOLD_MS && !digi_down) {
      g->held = v;
      g->active = false;
      return v;
    }
  }
  return g->held;              // hold, and let the next sample decide
}

// Trigger -> button latches (hysteresis) and the width of that hysteresis.
#define TRIG_BTN_HYST       600   // ~1.8% of travel
static bool trig_btn_l_held, trig_btn_r_held;

//--------------------------------------------------------------------
// Host HID callbacks (core1 context)
//--------------------------------------------------------------------
void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t instance,
                      uint8_t const *desc_report, uint16_t desc_len) {
  (void) desc_report;
  (void) desc_len;

  uint16_t vid = 0, pid = 0;
  tuh_vid_pid_get(dev_addr, &vid, &pid);

#if CFG_TUD_CDC
  // Log EVERY mount, whatever the PID: if the 2015 does not show up at all we
  // need to know that, and if it shows up with an unexpected PID we need to see
  // it. One line per interface is fine.
  {
    uint8_t cls = 0, sub = 0, pro = 0;
    tuh_itf_info_t info;
    if (tuh_hid_itf_get_info(dev_addr, instance, &info)) {
      cls = info.desc.bInterfaceClass;
      sub = info.desc.bInterfaceSubClass;
      pro = info.desc.bInterfaceProtocol;
    }
    char b[112];
    int n = snprintf(b, sizeof(b),
                     "\r-- hid mount dev=%u itf=%u id=%04x:%04x class=%02x/%02x/%02x len=%u\r\n",
                     (unsigned)dev_addr, (unsigned)instance, (unsigned)vid,
                     (unsigned)pid, (unsigned)cls, (unsigned)sub, (unsigned)pro,
                     (unsigned)desc_len);
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
#endif

#if CFG_TUD_CDC
  // The diagnostic build accepts both controllers so the 2015 layout can be
  // captured. Production stays Triton-only until the 2015 parser exists.
  bool const is_triton = (vid == SC_VID && pid == SC_PID_TRITON);
  bool const is_2015   = (vid == SC_VID && (pid == SC_PID_2015 ||
                                            pid == SC_PID_2015_WIRELESS));
#else
  bool const is_triton = (vid == SC_VID && pid == SC_PID_TRITON);
  bool const is_2015   = (vid == SC_VID && (pid == SC_PID_2015 ||
                                            pid == SC_PID_2015_WIRELESS));
#endif

  if (is_triton || is_2015) {
    // The 2015 exposes three interfaces: 0 = emulated keyboard, 1 = emulated
    // mouse, 2 = the real gamepad. Only the last one streams the 0x01 state
    // report, so the other two must not become sc_itf. (The wireless receiver
    // instead has 1-4 controller slots; there the feature-report test is the
    // only reliable one.)
    if (is_2015) {
      uint8_t itfno = 0xFFu;
      tuh_itf_info_t info;
      if (tuh_hid_itf_get_info(dev_addr, instance, &info)) {
        itfno = info.desc.bInterfaceNumber;
      }
      // The wired unit's gamepad is always interface 2. The wireless receiver
      // instead has 1-4 controller slots and only the occupied slot has a
      // feature report, so there the descriptor is the only reliable test.
      bool accept = (pid == SC_PID_2015 && itfno == 2u);
#if CFG_TUD_CDC
      if (desc_report != NULL && desc_len > 0u) {
        scan_report_desc(desc_report, desc_len);
        if (feat_n > 0u) accept = true;
      }
#endif
      if (!accept) {
        (void) tuh_hid_receive_report(dev_addr, instance);
        return;
      }
    }
    sc_dev = dev_addr;
    sc_itf = instance;
    sc_mounted = true;
    sc_model = is_triton ? SC_MODEL_TRITON : SC_MODEL_2015;
    // 2015: yaw straight from gyro Z; 2026: gravity-projected (see gyro_to_stick).
    gyro_yaw_project = is_triton;
    if (is_triton) {
      gyro_cal_delta   = GYRO_CAL_DELTA_LSB;
      gyro_cal_samples = GYRO_CAL_SAMPLES;
      pad_is_2015      = false;
      boot_combo_us    = BOOT_COMBO_US;
    } else {
      gyro_cal_delta   = 100.0f;   // this IMU jumps 40+ LSB at rest
      gyro_cal_samples = 48u;
      pad_is_2015      = true;
      boot_combo_us    = BOOT_COMBO_2015_US;
    }
    sc_mount_n++;
    if (is_2015) sc2015_arm();
#if CFG_TUD_CDC
    {
      char mb[112];
      int mn = snprintf(mb, sizeof(mb),
                        "\r-- SC mounted: %s (pid %04x) itf %u feat=%u\r\n",
                        is_triton ? "2026 Triton" : "2015", (unsigned)pid,
                        (unsigned)instance, (unsigned)feat_n);
      if (mn > 0) tud_cdc_write(mb, (uint32_t)mn);
    }
#endif
#if CFG_TUD_CDC
    // Record what this interface actually is, and what feature reports the
    // device declares, so the handshake can be built from the descriptor
    // rather than guessed. Printed from diag_loop once the console is up.
    {
      tuh_itf_info_t info;
      if (tuh_hid_itf_get_info(dev_addr, instance, &info)) {
        desc_itf_num = info.desc.bInterfaceNumber;
        desc_class   = info.desc.bInterfaceClass;
        desc_sub     = info.desc.bInterfaceSubClass;
        desc_proto   = info.desc.bInterfaceProtocol;
      }
      if (desc_report != NULL && desc_len > 0u) {
        desc_len_seen = desc_len;
        scan_report_desc(desc_report, desc_len);
        // Adopt the declared size of feature report 0x01, if there is one: the
        // device's own descriptor is the authority, not our guess.
        for (uint8_t k = 0; k < feat_n; k++) {
          if (feat_id[k] == 0x01u && feat_bits[k] > 0u) {
            uint16_t const bytes = (uint16_t)((feat_bits[k] + 7u) / 8u);
            hs_len = (bytes > 64u) ? 64u : bytes;
          }
        }
      }
      // Print the interface/descriptor summary even when TinyUSB handed us no
      // report descriptor (desc_len_seen = 0): that fact is itself the finding.
      desc_pending = true;
      // The pull writes to the console, so it must wait until one is attached;
      // running it at mount just poured the output into a disconnected CDC.
      dd_pending = true;
    }
#endif
    // Force an immediate handshake, then every HANDSHAKE_INTERVAL_US. The 2015
    // uses a different, one-shot setup (sc2015_arm / the CONFIGURE packet), so
    // the Triton's periodic setting-9 handshake must never go to it.
    if (sc_model == SC_MODEL_TRITON) {
      last_handshake_us = now_us() - HANDSHAKE_INTERVAL_US;
      send_handshake_to_sc();
    }
  }

  // Arm reception on this interface (accept every HID interface, incl. vendor)
  (void) tuh_hid_receive_report(dev_addr, instance);
}

void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t instance) {
#if CFG_TUD_CDC
  {
    char b[80];
    int n = snprintf(b, sizeof(b), "\r-- hid umount dev=%u itf=%u\r\n",
                     (unsigned)dev_addr, (unsigned)instance);
    if (n > 0) tud_cdc_write(b, (uint32_t)n);
  }
#endif
  if (dev_addr == sc_dev && instance == sc_itf) {
    sc_mounted = false;
    sc_umount_n++;
    rumble_active = false;
  }
}

// ------------------------------------------------------------------
// 2015 state report -> X360
//
// Layout in docs/SC2015-PROTOCOL.md. There is no right stick and the triggers
// are clean, so this is much shorter than the 2026 path: translate the buttons
// into the 2026 bit positions and reuse the whole downstream pipeline (profile
// button map, gyro gate, trim chord, boot chord, pad modes).
// ------------------------------------------------------------------
static int16_t sc2015_pad_prev[2];
static int16_t sc2015_stk_prev[2];
static volatile uint32_t sc2015_other_n;   // reports on the emulated keyboard/mouse

// The 2015's pads are mounted rotated, so their axes are skewed from the way a
// thumb naturally moves. Steam and SDL counter-rotate by 15 degrees (left one
// way, right the other); cos/sin are precomputed for report rate.
static void pad_rotate15(int16_t *x, int16_t *y, bool right) {
  float const c = 0.9659258f;
  float const s = right ? 0.2588190f : -0.2588190f;
  float const fx = (float)*x, fy = (float)*y;
  float rx = c * fx - s * fy;
  float ry = s * fx + c * fy;
  if (rx >  32767.0f) rx =  32767.0f;
  if (rx < -32768.0f) rx = -32768.0f;
  if (ry >  32767.0f) ry =  32767.0f;
  if (ry < -32768.0f) ry = -32768.0f;
  *x = (int16_t)rx;
  *y = (int16_t)ry;
}

static uint32_t sc2015_buttons(uint8_t b8, uint8_t b9, uint8_t b10) {
  uint32_t b = 0;
  if (b8 & 0x01u) b |= SC_BTN_RT_FULL;
  if (b8 & 0x02u) b |= SC_BTN_LT_FULL;
  if (b8 & 0x04u) b |= SC_BTN_RB;
  if (b8 & 0x08u) b |= SC_BTN_LB;
  if (b8 & 0x10u) b |= SC_BTN_Y;
  if (b8 & 0x20u) b |= SC_BTN_B;
  if (b8 & 0x40u) b |= SC_BTN_X;
  if (b8 & 0x80u) b |= SC_BTN_A;
  if (b9 & 0x01u) b |= SC_BTN_DPAD_UP;
  if (b9 & 0x02u) b |= SC_BTN_DPAD_RIGHT;
  if (b9 & 0x04u) b |= SC_BTN_DPAD_LEFT;
  if (b9 & 0x08u) b |= SC_BTN_DPAD_DOWN;
  if (b9 & 0x10u) b |= SC_BTN_VIEW;
  if (b9 & 0x20u) b |= SC_BTN_STEAM;
  if (b9 & 0x40u) b |= SC_BTN_MENU;
  if (b9 & 0x80u) b |= SC_BTN_L4;         // left grip
  if (b10 & 0x01u) b |= SC_BTN_R4;        // right grip
  if (b10 & 0x02u) b |= SC_BTN_L3;        // left pad click
  if (b10 & 0x04u) b |= SC_BTN_R3;        // right pad click
  if (b10 & 0x08u) b |= PAD_TOUCH_LEFT;
  if (b10 & 0x10u) b |= PAD_TOUCH_RIGHT;
  if (b10 & 0x40u) b |= SC_BTN_L3;        // left stick click
  return b;
}

static void handle_2015_state(const uint8_t *r, uint16_t len) {
  if (len < 48u || r[2] != 0x01u) return;
  sc2015_seen_state = true;

  uint8_t const b8 = r[8], b9 = r[9], b10 = r[10];
  uint32_t const sc_btn = sc2015_buttons(b8, b9, b10);

  // Does the IMU actually stream? The bring-up state machine watches this to
  // decide whether the CONFIGURE packet it sent took effect, because this
  // firmware ACKs every settings write whether or not it applies it.
  if ((r[28] | r[29] | r[30] | r[31] | r[32] | r[33] |
       r[34] | r[35] | r[36] | r[37] | r[38] | r[39]) != 0u) {
    if (!sc2015_imu_ok) {
#if CFG_TUD_CDC
      if (tud_cdc_connected()) {
        char b[64];
        int n = snprintf(b, sizeof(b), "\r-- 2015 IMU streaming (mode %02x)\r\n",
                         (unsigned)sc2015_mode);
        if (n > 0) tud_cdc_write(b, (uint32_t)n);
      }
#endif
    }
    sc2015_imu_ok = true;
  }

  int16_t const trigL = (int16_t)(uint16_t)(r[24] | (r[25] << 8));
  int16_t const trigR = (int16_t)(uint16_t)(r[26] | (r[27] << 8));
  trig_last_l = trigL;
  trig_last_r = trigR;

  // Bytes 16/18 are the left pad or the left stick, per bit 3 of byte 10
  // (pad) and bit 7 (both interleaved). Mirror SDL's rule so the two never
  // fight over the same motion.
  bool const pad_down = (b10 & 0x08u) != 0u;
  bool const both     = (b10 & 0x80u) != 0u;
  int16_t const x16 = rd_s16(r, 16);
  int16_t const y16 = rd_s16(r, 18);
  int16_t pad_lx, pad_ly, stk_x = 0, stk_y = 0;
  if (pad_down) {
    pad_lx = x16; pad_ly = y16;
    sc2015_pad_prev[0] = pad_lx;
    sc2015_pad_prev[1] = pad_ly;
    stk_x = both ? sc2015_stk_prev[0] : 0;
    stk_y = both ? sc2015_stk_prev[1] : 0;
  } else {
    stk_x = x16; stk_y = y16;
    sc2015_stk_prev[0] = stk_x;
    sc2015_stk_prev[1] = stk_y;
    pad_lx = both ? sc2015_pad_prev[0] : 0;
    pad_ly = both ? sc2015_pad_prev[1] : 0;
  }

  // Synthetic buffer in the 2026 layout so pad_to_stick/gyro_to_stick work
  // unchanged: left pad 18/20, right pad 24/26, accel 34/36/38, gyro 40/42/44.
  // Bytes 30..33 stay zero (no IMU timestamp, so no clone detection).
  // The pad coordinates are counter-rotated so the axes line up with the thumb.
  pad_rotate15(&pad_lx, &pad_ly, false);
  int16_t pad_rx = rd_s16(r, 20);
  int16_t pad_ry = rd_s16(r, 22);
  pad_rotate15(&pad_rx, &pad_ry, true);

  uint8_t rb[64];
  memset(rb, 0, sizeof(rb));
  wr_s16(rb, 18, pad_lx); wr_s16(rb, 20, pad_ly);
  wr_s16(rb, 24, pad_rx); wr_s16(rb, 26, pad_ry);
  wr_s16(rb, 34, rd_s16(r, 28)); wr_s16(rb, 36, rd_s16(r, 30));
  wr_s16(rb, 38, rd_s16(r, 32));
  wr_s16(rb, 40, rd_s16(r, 34)); wr_s16(rb, 42, rd_s16(r, 36));
  wr_s16(rb, 44, rd_s16(r, 38));

  uint8_t st[X360_IN_LEN];
  memset(st, 0, sizeof(st));
  st[0] = 0x00;
  st[1] = 0x14;

  uint16_t xb = 0;
  for (int b = 0; b < 32; b++) {
    if (sc_btn & (1u << b)) xb |= fw_config->btn_map[b];
  }

  // Same fixed chords as the 2026 path, on the translated bits.
  bool const small_mod = (sc_btn & (SC_BTN_VIEW | SC_BTN_MENU)) != 0u;
  bool const trim_gyro = small_mod && (sc_btn & SC_BTN_LB) != 0u;
  bool const trim_pad  = small_mod && (sc_btn & SC_BTN_RB) != 0u;
  btn_last   = sc_btn;
  trim_state = (uint8_t)((trim_gyro ? 1u : 0u) | (trim_pad ? 2u : 0u));
  if (trim_update(trim_gyro, trim_pad, sc_btn)) xb = (uint16_t)(xb & ~0x0Fu);
  boot_combo_update((sc_btn & SC_BTN_LB) != 0u &&
                    (sc_btn & SC_BTN_RB) != 0u &&
                    (sc_btn & SC_BTN_STEAM) != 0u);

  bool const trig_latch = (fw_config->flags & FW_FLAG_TRIG_LATCH) != 0u;
  bool const trig_clamp = (fw_config->flags & FW_FLAG_TRIG_FULLCLAMP) != 0u;
  uint8_t tl = trig_to_u8(trigL, 0, fw_config->trig_l_max,
                          &trig_latched_l, &trig_low_l, trig_latch);
  uint8_t tr = trig_to_u8(trigR, 0, fw_config->trig_r_max,
                          &trig_latched_r, &trig_low_r, trig_latch);
  bool const lt_full = (sc_btn & SC_BTN_LT_FULL) != 0u;
  bool const rt_full = (sc_btn & SC_BTN_RT_FULL) != 0u;
  if (trig_clamp) {
    if (lt_full && tl < 250u) tl = 250u;
    if (rt_full && tr < 250u) tr = 250u;
  }
  {
    int16_t const t = (int16_t)fw_config->trig_btn_thresh;
    if (trigL > t) trig_btn_l_held = true;
    else if (!lt_full && trigL < (int16_t)(t - TRIG_BTN_HYST)) trig_btn_l_held = false;
    if (trigR > t) trig_btn_r_held = true;
    else if (!rt_full && trigR < (int16_t)(t - TRIG_BTN_HYST)) trig_btn_r_held = false;
    if (trig_btn_l_held && fw_config->trig_l_btn < 16u)
      xb |= (uint16_t)(1u << fw_config->trig_l_btn);
    if (trig_btn_r_held && fw_config->trig_r_btn < 16u)
      xb |= (uint16_t)(1u << fw_config->trig_r_btn);
  }
  st[2] = (uint8_t)(xb & 0xff);
  st[3] = (uint8_t)(xb >> 8);
  st[4] = tl;
  st[5] = tr;
  trig_out_l = tl;
  trig_out_r = tr;

  int16_t LX = stk_x;
  int32_t ly32 = stk_y;
  if (fw_config->flags & FW_FLAG_STICK_Y_INV) ly32 = -ly32;
  if (ly32 >  32767) ly32 =  32767;
  if (ly32 < -32768) ly32 = -32768;
  int16_t LY = (int16_t)ly32;
  stick_gate(&LX, &LY, fw_config->stick_dz_l);

  int16_t gsx = 0, gsy = 0;
  gyro_to_stick(rb, &gsx, &gsy);

  int16_t const gate_thresh = (int16_t)fw_config->gyro_trig_thresh;
  bool gyro_live;
  if (fw_config->gyro_mode == FW_GYRO_MODE_OFF) {
    gyro_live = false;
  } else if (fw_config->gyro_mode == FW_GYRO_MODE_ALWAYS) {
    gyro_live = true;
  } else {
    gyro_live = ((fw_config->gate_trig & FW_GATE_TRIG_L) && trigL > gate_thresh) ||
                ((fw_config->gate_trig & FW_GATE_TRIG_R) && trigR > gate_thresh) ||
                ((fw_config->gate_btn_mask & sc_btn) != 0u);
  }
  gyro_last_live = gyro_live;

  pad_to_stick(&pad_cfg_r, &pad_r, rb, sc_btn, &pad_r.last_x, &pad_r.last_y);
  pad_to_stick(&pad_cfg_l, &pad_l, rb, sc_btn, &pad_l.last_x, &pad_l.last_y);

  // No right stick on this controller: the right pad and the gyro are its
  // only right-stick sources.
  int16_t RX = 0, RY = 0;
#if GYRO_TO_STICK
  if (gyro_live) { RX = gsx; RY = gsy; }
#endif
#if PAD_TO_STICK
  {
    int32_t lx = (int32_t)LX + pad_l.last_x;
    int32_t ly = (int32_t)LY + pad_l.last_y;
    if (lx >  32767) lx =  32767;
    if (lx < -32768) lx = -32768;
    if (ly >  32767) ly =  32767;
    if (ly < -32768) ly = -32768;
    LX = (int16_t)lx;
    LY = (int16_t)ly;

    int32_t rx = (int32_t)RX + pad_r.last_x;
    int32_t ry = (int32_t)RY + pad_r.last_y;
    if (rx >  32767) rx =  32767;
    if (rx < -32768) rx = -32768;
    if (ry >  32767) ry =  32767;
    if (ry < -32768) ry = -32768;
    RX = (int16_t)rx;
    RY = (int16_t)ry;
  }
#endif

  st[6]  = (uint8_t)(LX & 0xff); st[7]  = (uint8_t)(LX >> 8);
  st[8]  = (uint8_t)(LY & 0xff); st[9]  = (uint8_t)(LY >> 8);
  st[10] = (uint8_t)(RX & 0xff); st[11] = (uint8_t)(RX >> 8);
  st[12] = (uint8_t)(RY & 0xff); st[13] = (uint8_t)(RY >> 8);

#if CFG_TUD_CDC
  // One line every 500 ms: slow enough to read and copy while holding a pose,
  // and it carries the raw state and the result side by side.
  {
    static uint32_t last_ms;
    uint32_t const ms = to_ms_since_boot(get_absolute_time());
    if (tud_cdc_connected() && (uint32_t)(ms - last_ms) >= 500u) {
      last_ms = ms;
      char b[288];
      int n = snprintf(b, sizeof(b),
                       "\r-- 2015 b=%02x%02x%02x pd=%u pL=(%d,%d) pR=(%d,%d) "
                       "t=(%u,%u) a=(%d,%d,%d) g=(%d,%d,%d) | L=(%d,%d) "
                       "R=(%d,%d) lpad=(%d,%d) yaw=%d pitch=%d other=%lu\r\n",
                       b8, b9, b10,
                       (unsigned)pad_down, pad_lx, pad_ly, pad_rx, pad_ry,
                       (unsigned)trigL, (unsigned)trigR,
                       rd_s16(r, 28), rd_s16(r, 30), rd_s16(r, 32),
                       rd_s16(r, 34), rd_s16(r, 36), rd_s16(r, 38),
                       LX, LY, RX, RY, pad_l.last_x, pad_l.last_y,
                       (int)gyro_last_yaw_dps, (int)gyro_last_pitch_dps,
                       (unsigned long)sc2015_other_n);
      if (n > 0) tud_cdc_write(b, (uint32_t)n);
    }
  }
#endif

  publish_state(st);
}

void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t instance,
                                uint8_t const *report, uint16_t len) {
  // 2015: count reports arriving on interfaces other than the gamepad. Those are
  // the emulated keyboard/mouse, i.e. lizard-mode output. It never reaches the
  // host (they are behind the dongle) but the count shows whether it is active.
  if (sc_mounted && dev_addr == sc_dev && sc_model == SC_MODEL_2015 &&
      instance != sc_itf && report != NULL) {
    sc2015_other_n++;
  }
#if CFG_TUD_CDC
  // 2015 capture path. Its state report is ID 0x01; the Triton parser below
  // never sees it.
  if (sc_mounted && dev_addr == sc_dev && report != NULL && len >= 2u &&
      instance == sc_itf && report[0] == 0x01u && sc_model == SC_MODEL_2015) {
    diag_2015(report, len);
  }
#endif
  // 2015 -> X360, in every build.
  if (sc_mounted && dev_addr == sc_dev && report != NULL && len >= 2u &&
      instance == sc_itf && report[0] == 0x01u && sc_model == SC_MODEL_2015) {
    handle_2015_state(report, len);
  }
  if (sc_mounted && dev_addr == sc_dev && report != NULL &&
      len >= 18 && report[0] == 0x42) {
    // --- parse the 0x42 (TritonMTUFull_t) state report ---
    uint32_t const sc_btn = (uint32_t)report[2] | ((uint32_t)report[3] << 8) |
                            ((uint32_t)report[4] << 16) | ((uint32_t)report[5] << 24);
    int16_t const trigL = (int16_t)(report[6]  | (report[7]  << 8));
    int16_t const trigR = (int16_t)(report[8]  | (report[9]  << 8));
    int16_t const lsx   = (int16_t)(report[10] | (report[11] << 8));
    int16_t const lsy   = (int16_t)(report[12] | (report[13] << 8));
    int16_t const rsx   = (int16_t)(report[14] | (report[15] << 8));
    int16_t const rsy   = (int16_t)(report[16] | (report[17] << 8));

    trig_last_l = trigL;
    trig_last_r = trigR;
#if CFG_TUD_CDC
    diag_ls_jump(lsx, lsy, len, report);
    {
      uint32_t const now = now_us();
      bool const pad_touch = (sc_btn & PAD_TOUCH_RIGHT) != 0u;
      uint8_t const grips = (uint8_t)(((sc_btn & SC_BTN_R4) ? 1u : 0u) |
                                      ((sc_btn & SC_BTN_R5) ? 2u : 0u) |
                                      ((sc_btn & SC_BTN_L4) ? 4u : 0u) |
                                      ((sc_btn & SC_BTN_L5) ? 8u : 0u));

      // Gap since the previous state report. A stall here is a USB or parser
      // problem; a steady 4 ms means the stream is healthy and the dropout is
      // in the data itself.
      if (rt_last_us != 0u) {
        uint32_t const gap = now - rt_last_us;
        if (gap > rt_gap_max_us) rt_gap_max_us = gap;
      }
      rt_last_us = now;

      // Keep the last 32 raw samples for the collapse trace.
      rt_hist[rt_hist_i] = trigR;
      rt_hist_i = (uint8_t)((rt_hist_i + 1u) & 31u);

      // Left trigger: count only, same "sudden collapse from high" test. The
      // threshold is deliberately far above a human release: with lizard mode
      // fixed, a fast release drops ~2000-4000 counts per report and was being
      // logged as a "dropout". Corruption went to 0 or negative, so only a
      // 9000-count step is interesting now.
      if (lt_prev_raw > 25000 && trigL < lt_prev_raw - 9000) lt_drop_n++;
      lt_prev_raw = trigL;

      // Sharp dip from a high hold: 5000 counts in one report while the trigger
      // was near the top. A finger release ramps (well under that) and the
      // framing bug produced whole-report zeros, so this is the signature of
      // something physically moving the trigger - haptics, or a finger at
      // partial travel. Counted, not acted on.
      if (rt_dip_prev >= 30000 && trigR < rt_dip_prev - 5000) rt_dip_n++;
      rt_dip_prev = trigR;

      if (!rt_drop_open) {
        if (rt_hold_raw > 25000 && trigR < rt_hold_raw - 9000) {
          rt_drop_open    = true;
          rt_drop_t0_us   = now;
          rt_drop_min     = trigR;
          rt_stuck_logged = false;
          rt_drop_n++;
          if (trigL > 1500) rt_drop_lt_n++;
          if ((uint32_t)(now - last_handshake_us) < 200000u) rt_drop_hs++;
          // Rumble is the newest suspect: the SC's haptics live in the same
          // firmware that produces this report, so a collapse that only ever
          // happens while we are driving them would show up here.
          if (rumble_active || rumble_stress) rt_drop_rumble_n++;
          // Log every collapse as it starts, however long it lasts: the long
          // ones never printed a recovery line and they are the ones that hurt.
          diag_rt_event("drop", 0u, trigR, trigL, pad_touch, grips,
                        sc_btn, len, report[1]);
          diag_rt_bytes(report, len);
        } else {
          rt_hold_raw = trigR;
        }
      } else {
        if (trigR < rt_drop_min) rt_drop_min = trigR;
        if (trigR > (int16_t)(rt_hold_raw - 1500)) {
          // Back to where it was: a glitch, not a release. Only log the fast
          // ones, because a rapid release-and-press also "recovers" and would
          // otherwise flood the console during semi-auto fire.
          uint32_t const ms = (now - rt_drop_t0_us) / 1000u;
          if (ms > rt_drop_max_ms) rt_drop_max_ms = ms;
          if (ms <= 100u) {
            diag_rt_event("recovered", ms, trigR, trigL, pad_touch, grips,
                          sc_btn, len, report[1]);
          }
          rt_drop_open = false;
          rt_hold_raw  = trigR;
        } else if ((uint32_t)(now - rt_drop_t0_us) > 1000000u) {
          // A full second low is a real release. Stop tracking it so the next
          // press is measured from the new rest value.
          rt_drop_open = false;
          rt_hold_raw  = trigR;
        } else if (!rt_stuck_logged && rt_drop_min > 5000 &&
                   (uint32_t)(now - rt_drop_t0_us) > 300000u) {
          // Still low after 300 ms but nowhere near zero: the finger is still
          // holding it down, so this is the "fully pressed but not
          // recognised" case rather than a release.
          rt_stuck_logged = true;
          diag_rt_event("stuck", (uint32_t)(now - rt_drop_t0_us) / 1000u,
                        trigR, trigL, pad_touch, grips,
                        sc_btn, len, report[1]);
        }
      }

      // Bounce: high three reports ago, dipped hard, and back up now.
      {
        int16_t const old = rt_ring[(rt_ring_i + 3u) & 3u];        int16_t const m1  = rt_ring[(rt_ring_i + 2u) & 3u];
        int16_t const m2  = rt_ring[(rt_ring_i + 1u) & 3u];
        int16_t const dip = (m1 < m2) ? m1 : m2;
        if (old > 25000 && dip < (int16_t)(old - 9000) &&
            trigR > (int16_t)(old - 1500)) {
          rt_bounce_n++;
        }
        rt_ring[rt_ring_i] = trigR;
        rt_ring_i = (uint8_t)((rt_ring_i + 1u) & 3u);
      }

      // Remember this report for the next collapse's comparison.
      {
        uint8_t const cn = (uint8_t)((len < 32u) ? len : 32u);
        memcpy(prev_rep, report, cn);
        prev_rep_len = cn;
      }
    }
#endif

    // Publish the four back-grip bits for the diagnostic log.
    grip_last = (uint8_t)(((sc_btn & SC_BTN_R4) ? 1u : 0u) |
                          ((sc_btn & SC_BTN_R5) ? 2u : 0u) |
                          ((sc_btn & SC_BTN_L4) ? 4u : 0u) |
                          ((sc_btn & SC_BTN_L5) ? 8u : 0u));

    // --- map to the X360 20-byte input report ---
    uint8_t st[X360_IN_LEN];
    memset(st, 0, sizeof(st));
    st[0] = 0x00;                 // report type
    st[1] = 0x14;                 // length = 20

    // Buttons: one table lookup per SC bit, so a profile can remap anything
    // (including the four back grips) onto any X360 button. 0 = unmapped.
    uint16_t xb = 0;
    for (int b = 0; b < 32; b++) {
      if (sc_btn & (1u << b)) xb |= fw_config->btn_map[b];
    }

    // LIVE TRIM, on FIXED physical bits rather than the mapped ones, so a
    // profile can never take the trim chord away by remapping Back/Start/LB/RB.
    // Either small centre button is the modifier (SDL's VIEW/MENU naming is
    // ambiguous), and the bumper picks which rate you are adjusting.
    bool const small_mod = (sc_btn & (SC_BTN_VIEW | SC_BTN_MENU)) != 0u;
    bool const trim_gyro = small_mod && (sc_btn & SC_BTN_LB) != 0u;
    bool const trim_pad  = small_mod && (sc_btn & SC_BTN_RB) != 0u;
    btn_last   = sc_btn;
    trim_state = (uint8_t)((trim_gyro ? 1u : 0u) | (trim_pad ? 2u : 0u));
    if (trim_update(trim_gyro, trim_pad, sc_btn)) {
      xb = (uint16_t)(xb & ~(0x0Fu));   // swallow the D-pad (X360 bits 0..3)
    }

    // LB + RB + Steam for 3 s = reboot to the ROM bootloader (no buttons on the
    // board needed). Also on fixed physical bits, so a remap cannot lock the
    // user out of reflashing.
    boot_combo_update((sc_btn & SC_BTN_LB) != 0u &&
                      (sc_btn & SC_BTN_RB) != 0u &&
                      (sc_btn & SC_BTN_STEAM) != 0u);
    // Filter the triggers before anything consumes them. This controller's
    // right trigger collapses for a sample or two while the left trigger is
    // held; a median of three throws those out without adding real lag.
    trig_med_l[trig_med_i] = trigL;
    trig_med_r[trig_med_i] = trigR;
    trig_med_i = (uint8_t)((trig_med_i + 1u) % 3u);
    int16_t const trigLf = median3(trig_med_l);
    int16_t const trigRf = median3(trig_med_r);
    // Then refuse impossible falling edges (see trig_guard_apply). Everything
    // downstream - trigger buttons, gate, the emitted 0..255 - uses these.
    //
    // The mouse-button bits from report 0x40 are the ground truth for "still
    // pressed" while lizard mode has the analog fields corrupt. Learn which bit
    // is which by correlating with a healthy analog reading, then use it.
    {
      uint8_t const mb = o40_btn;
      if (mb != 0u && (mb & (uint8_t)(mb - 1u)) == 0u) {   // exactly one button
        if (!mb_rt_known && trigR > 24000 && trigL < 2000) {
          mb_rt_bit = mb; mb_rt_known = true;
        } else if (!mb_lt_known && trigL > 24000 && trigR < 2000) {
          mb_lt_bit = mb; mb_lt_known = true;
        }
      }
      mb_rt_down = mb_rt_known && (mb & mb_rt_bit) != 0u;
      mb_lt_down = mb_lt_known && (mb & mb_lt_bit) != 0u;
    }
    // Digital "fully pressed" bits: end-of-stroke proof, independent of lizard
    // mode. Used by the guard and by the output clamp below.
    bool const rt_full = (sc_btn & SC_BTN_RT_FULL) != 0u;
    bool const lt_full = (sc_btn & SC_BTN_LT_FULL) != 0u;
    int16_t trigLu, trigRu;
    {
      uint32_t const now_ms = to_ms_since_boot(get_absolute_time());
      // Two independent "the finger is still on it" authorities:
      //   - the 0x40 mouse bits, which only exist while lizard mode has the
      //     analog triggers corrupted, and
      //   - the controller's own fully-pressed bits, which exist all the time
      //     but only set at the end of the stroke.
      // Either one is enough for the guard to keep holding instead of falling
      // back to its 600 ms timer, and a genuine release still passes because it
      // ramps (and clears the bit) rather than jumping flat.
      trigLu = trig_guard_apply(trigLf, &g_guard_l, now_ms,
                                mb_lt_down || lt_full);
      trigRu = trig_guard_apply(trigRf, &g_guard_r, now_ms,
                                mb_rt_down || rt_full);
    }

    // Optional trigger -> button aliases. The button fires as soon as the
    // analogue value crosses the press point, not at full pull, and a little
    // hysteresis stops it chattering on the boundary. The analogue trigger is
    // still reported normally.
    {
      int16_t const t = (int16_t)fw_config->trig_btn_thresh;
      // While the fully-pressed bit is set the trigger is at the end of its
      // stroke, so a collapsed analog value must not release the alias.
      // `!full` only blocks a release; it can never invent a press.
      if (trigLu > t) trig_btn_l_held = true;
      else if (!lt_full && trigLu < (int16_t)(t - TRIG_BTN_HYST))
        trig_btn_l_held = false;
      if (trigRu > t) trig_btn_r_held = true;
      else if (!rt_full && trigRu < (int16_t)(t - TRIG_BTN_HYST))
        trig_btn_r_held = false;
      if (trig_btn_l_held && fw_config->trig_l_btn < 16u)
        xb |= (uint16_t)(1u << fw_config->trig_l_btn);
      if (trig_btn_r_held && fw_config->trig_r_btn < 16u)
        xb |= (uint16_t)(1u << fw_config->trig_r_btn);
    }
    st[2] = (uint8_t)(xb & 0xff);
    st[3] = (uint8_t)(xb >> 8);

    // Triggers: SC i16 -> X360 u8 0..255, normalised to each trigger's own
    // usable span (rest offsets are per-unit, from the profile). The latch and
    // the full-press clamp are profile toggles: with both off this is a straight
    // analog reading, which is what a racing game wants; with them on the top of
    // the stroke is pinned to 100% for hosts that test for an exact 255.
    bool const trig_latch = (fw_config->flags & FW_FLAG_TRIG_LATCH) != 0u;
    bool const trig_clamp = (fw_config->flags & FW_FLAG_TRIG_FULLCLAMP) != 0u;
    st[4] = trig_to_u8(trigLu, fw_config->trig_l_rest, fw_config->trig_l_max,
                        &trig_latched_l, &trig_low_l, trig_latch);
    st[5] = trig_to_u8(trigRu, fw_config->trig_r_rest, fw_config->trig_r_max,
                        &trig_latched_r, &trig_low_r, trig_latch);
    // A set fully-pressed bit is digital proof that the trigger sits at the end
    // of its stroke. If the analog field collapses at that moment, that is
    // sensor noise and must never cancel a shot, so clamp to full scale here as
    // well as letting the guard hold it: two independent defences.
    // Profile toggle: with FW_FLAG_TRIG_FULLCLAMP off, the analog value is
    // reported untouched (true analog), which is what a racing profile wants.
    if (trig_clamp) {
      if (lt_full && st[4] < 250u) st[4] = 250u;
      if (rt_full && st[5] < 250u) st[5] = 250u;
    }
    trig_out_l = st[4];
    trig_out_r = st[5];

    // Sticks: pass through. The SC report is up-positive and the gyro
    // contribution below uses the same convention, so both agree. The profile
    // can negate Y for hosts/games that expect the opposite.
    int16_t LX = lsx;
    int16_t RX = rsx;
    int32_t ly32 = lsy;
    int32_t ry32 = rsy;
    if (fw_config->flags & FW_FLAG_STICK_Y_INV) {
      ly32 = -ly32;
      ry32 = -ry32;
    }
    if (ly32 >  32767) ly32 =  32767;
    if (ly32 < -32768) ly32 = -32768;
    if (ry32 >  32767) ry32 =  32767;
    if (ry32 < -32768) ry32 = -32768;
    int16_t LY = (int16_t)ly32;
    int16_t RY = (int16_t)ry32;
    // Physical stick dead zones. Applied here, before the gyro and pads add, so
    // a trackpad can drive a stick whose physical stick is ignored. At 100% the
    // stick is off, which makes R3/L3 clean to click while a pad does the aim.
    stick_gate(&LX, &LY, fw_config->stick_dz_l);
    stick_gate(&RX, &RY, fw_config->stick_dz_r);

    // M1 step 2: rate-based gyro deflection. The filters run on every new IMU
    // sample so the bias and smoothing stay current even while the gyro is
    // gated off; only the *application* is gated. Clone samples are skipped
    // inside gyro_to_stick.
    int16_t gsx = 0, gsy = 0;
    if (len >= 54) gyro_to_stick(report, &gsx, &gsy);

    // Three modes: off, always on, or gated by any combination of inputs
    // (either trigger, any Steam Controller button, or all at once). In press
    // mode it is live while ANY selected source is active.
    int16_t const gate_thresh = (int16_t)fw_config->gyro_trig_thresh;
    bool gyro_live;
    if (fw_config->gyro_mode == FW_GYRO_MODE_OFF) {
      gyro_live = false;
    } else if (fw_config->gyro_mode == FW_GYRO_MODE_ALWAYS) {
      gyro_live = true;
    } else {
      gyro_live = ((fw_config->gate_trig & FW_GATE_TRIG_L) && trigLu > gate_thresh) ||
                  ((fw_config->gate_trig & FW_GATE_TRIG_R) && trigRu > gate_thresh) ||
                  ((fw_config->gate_btn_mask & sc_btn) != 0u);
    }
    gyro_last_live = gyro_live;

    // Both trackpads, mapped independently of the gyro gate. The left pad block
    // is at [18..21] and the right pad at [24..29], so the report must be long
    // enough for the latter.
    if (len >= 30) {
      pad_to_stick(&pad_cfg_r, &pad_r, report, sc_btn,
                   &pad_r.last_x, &pad_r.last_y);
      pad_to_stick(&pad_cfg_l, &pad_l, report, sc_btn,
                   &pad_l.last_x, &pad_l.last_y);
    } else {
      pad_r.last_x = pad_r.last_y = 0;
      pad_l.last_x = pad_l.last_y = 0;
    }

#if GYRO_TO_STICK
    if (gyro_live) {
      // Add the gyro deflection on top of the physical right stick. Because it
      // follows angular velocity, it returns to centre ("springs back") as soon
      // as the controller stops rotating.
      int32_t rx = (int32_t)RX + gsx;
      int32_t ry = (int32_t)RY + gsy;
      if (rx >  32767) rx =  32767;
      if (rx < -32768) rx = -32768;
      if (ry >  32767) ry =  32767;
      if (ry < -32768) ry = -32768;
      RX = (int16_t)rx;
      RY = (int16_t)ry;
    }
#endif
#if PAD_TO_STICK
    {
      int32_t lx = (int32_t)LX + pad_l.last_x;
      int32_t ly = (int32_t)LY + pad_l.last_y;
      if (lx >  32767) lx =  32767;
      if (lx < -32768) lx = -32768;
      if (ly >  32767) ly =  32767;
      if (ly < -32768) ly = -32768;
      LX = (int16_t)lx;
      LY = (int16_t)ly;

      int32_t rx = (int32_t)RX + pad_r.last_x;
      int32_t ry = (int32_t)RY + pad_r.last_y;
      if (rx >  32767) rx =  32767;
      if (rx < -32768) rx = -32768;
      if (ry >  32767) ry =  32767;
      if (ry < -32768) ry = -32768;
      RX = (int16_t)rx;
      RY = (int16_t)ry;
    }
#endif

    st[6]  = (uint8_t)(LX & 0xff); st[7]  = (uint8_t)(LX >> 8);
    st[8]  = (uint8_t)(LY & 0xff); st[9]  = (uint8_t)(LY >> 8);
    st[10] = (uint8_t)(RX & 0xff); st[11] = (uint8_t)(RX >> 8);
    st[12] = (uint8_t)(RY & 0xff); st[13] = (uint8_t)(RY >> 8);
    // st[14..19] stay 0

    publish_state(st);
#if CFG_TUD_CDC
    // Track peaks for the once-per-second summary line.
    if (trigL > (int16_t)tpk_l) tpk_l = (uint16_t)trigL;
    if (trigR > (int16_t)tpk_r) tpk_r = (uint16_t)trigR;
    {
      int32_t ax = pad_r.last_rawx; if (ax < 0) ax = -ax;
      int32_t ay = pad_r.last_rawy; if (ay < 0) ay = -ay;
      if ((uint32_t)ax > ppk_x) ppk_x = (uint16_t)ax;
      if ((uint32_t)ay > ppk_y) ppk_y = (uint16_t)ay;
      int32_t axl = pad_l.last_rawx; if (axl < 0) axl = -axl;
      int32_t ayl = pad_l.last_rawy; if (ayl < 0) ayl = -ayl;
      if ((uint32_t)axl > lpk_x) lpk_x = (uint16_t)axl;
      if ((uint32_t)ayl > lpk_y) lpk_y = (uint16_t)ayl;
      int32_t ox = pad_r.last_x; if (ox < 0) ox = -ox;
      int32_t oy = pad_r.last_y; if (oy < 0) oy = -oy;
      if ((uint32_t)ox > opk_x) opk_x = (uint16_t)ox;
      if ((uint32_t)oy > opk_y) opk_y = (uint16_t)oy;
    }
    diag_pad_onset(RX, RY, gyro_live ? gsx : 0, gyro_live ? gsy : 0);
    diag_log(report, len, RX, RY, LX, LY);
#endif
  }

  // Report 0x40 = lizard-mode mouse: byte 1 is the button byte, and while
  // lizard mode owns them the two triggers appear there. Captured in every
  // build because the trigger guard treats it as the authority on "pressed".
  if (sc_mounted && dev_addr == sc_dev && report != NULL && len >= 2u &&
      report[0] == 0x40u) {
    o40_btn = report[1];
  }

#if CFG_TUD_CDC
  // Which interface actually carries the 0x42 state report, and whether it
  // ever sends anything else. state_itf != sc_itf would mean the handshake is
  // aimed at the wrong interface; a burst of another report ID would explain a
  // stall in the state stream.
  if (dev_addr == sc_dev && report != NULL && len >= 1) {
    if (report[0] == 0x40u) o40_n++;
    if (report[0] == 0x42) {
      state_itf = instance;
      if ((uint8_t)len < state_len_min) state_len_min = (uint8_t)len;
      if ((uint8_t)len > state_len_max) state_len_max = (uint8_t)len;
    } else if (instance == state_itf) {
      other_n++;
      other_id  = report[0];
      other_len = (uint8_t)len;
      uint8_t const cn = (uint8_t)((len < sizeof(other_last)) ? len
                                                              : sizeof(other_last));
      memcpy(other_last, report, cn);
      other_last_n = cn;
      diag_other_report(report[0], len, report);
    }
  }
#endif

  // Keep requesting the next report (for every interface)
  (void) tuh_hid_receive_report(dev_addr, instance);
}

//--------------------------------------------------------------------
// core0: device stack (X360 on Type-C)
//--------------------------------------------------------------------
int main(void) {
  // 125 MHz default is not appropriate; sysclock must be a multiple of 12 MHz
  set_sys_clock_khz(120000, true);

  // Neutral X360 state (no input): type 0x00, length 0x14, rest zero.
  cur_state[0] = 0x00;
  cur_state[1] = 0x14;
  for (int i = 0; i < X360_IN_LEN; i++) x360_state[i] = cur_state[i];

  // Read the profile carried in the image and push it into the runtime knobs.
  // Must happen before core1 starts consuming them.
  fw_config_init();
  config_apply();

  multicore_reset_core1();
  multicore_launch_core1(core1_main);

#if CFG_TUD_CDC
static bool cdc_banner_sent;
#endif

  // init device stack on native USB (roothub port 0)
  tud_init(0);

  while (true) {
    // Firmware-initiated reboot to the ROM USB bootloader, raised either by the
    // LB+RB+Steam chord on the controller or by 'B' on this console.
    if (boot_requested) {
#if CFG_TUD_CDC
      tud_cdc_write_str("\r\n-- rebooting to USB bootloader\r\n");
      tud_cdc_write_flush();
#endif
      reset_usb_boot(0, 0);   // does not return
    }

    tud_task();

#if CFG_TUD_CDC
    if (!cdc_banner_sent && tud_cdc_connected()) {
      diag_banner();
      cdc_banner_sent = true;
      // A controller that mounted before this console was open had its 2015
      // handshake sent silently. Re-run it now so the result is visible, and so
      // a failed attempt can be retried just by reopening the port.
      if (sc_model == SC_MODEL_2015 && sc_mounted) sc2015_arm();
    }
#endif

#if CFG_TUD_VENDOR
    if (tud_vendor_mounted()) {
      // Serve the latest SC state, but only ONE report per IN transfer.
      //
      // Writing on every loop iteration stuffs the 64-byte vendor TX FIFO with
      // several copies of the report, so a single transfer spans more than one
      // 32-byte USB packet. The host reads 20-byte reports, so the tail of one
      // report gets mixed with the head of the next, and with the state
      // changing that lands garbage in the trigger/button bytes - a fully
      // neutral report at random is exactly what that produces. While the
      // controller is still, every queued copy is identical, which is why the
      // fault only shows up when something moves.
      //
      // A real 360 pad answers each IN poll with exactly one report, so wait
      // for the previous transfer to complete. tud_vendor_tx_cb() below raises
      // the flag; TinyUSB calls it for every completed IN transfer.
      consume_state();
      if (x360_tx_idle &&
          tud_vendor_write_available() >= CFG_TUD_VENDOR_TX_BUFSIZE) {
        x360_tx_idle = false;
        tud_vendor_write(cur_state, X360_IN_LEN);
        tud_vendor_write_flush();
      }

      // Read host -> device OUT (X360 8-byte rumble packet).
      if (tud_vendor_available() >= X360_OUT_LEN) {
        uint8_t out[X360_OUT_LEN];
        tud_vendor_read(out, X360_OUT_LEN);
        rumble_rx_n++;            // proof that the host really uses the OUT EP
        // X360 OUT: [3]=BIG (low-freq), [4]=SMALL (high-freq). Only flag a
        // change when the value really moved: XInput drivers re-send the same
        // packet, and treating that as a change would defeat the 40 ms resend
        // throttle (and spam the SC's OUT endpoint).
        if (out[3] != sc_rumble_big || out[4] != sc_rumble_small) {
          sc_rumble_big   = out[3];
          sc_rumble_small = out[4];
          rumble_changed  = true;   // data-then-flag
        }
#if RUMBLE_TICK_PROBE
        rumble_probe_tick();
#endif
      }
    } else {
      // Not mounted (or re-enumerating): the next mount starts a fresh transfer.
      x360_tx_idle = true;
    }
#endif

#if CFG_TUD_CDC
    diag_loop();
#endif
  }

  return 0;
}
