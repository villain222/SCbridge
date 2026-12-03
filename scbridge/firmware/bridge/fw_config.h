/*
 * fw_config.h â€” the profile blob carried inside the firmware image.
 *
 * The dongle has no settings storage on purpose: a "profile" IS a firmware
 * image. `tools/scprofile.py` finds this blob by its magic, overwrites the
 * payload, fixes the CRC, and writes a new .uf2. That means an end user needs
 * no toolchain, no SDK and no config mode â€” they generate an image and copy it
 * to the RPI-RM2 drive, exactly like any other firmware update.
 *
 * Rules for changing this file:
 *   - The tool matches on MAGIC and version, and refuses to patch anything else,
 *     so an old tool can never silently write the wrong layout.
 *   - Fields must stay 2-byte aligned and the struct must stay `packed`, so the
 *     Python side can use one fixed struct format. Add new fields at the end and
 *     bump FW_CONFIG_VERSION.
 *   - crc32 == 0 means "as built, trust it". The unpatched image therefore runs
 *     its compiled defaults without needing a post-build CRC pass. Any patched
 *     image carries a real CRC which the firmware verifies at boot.
 */
#ifndef FW_CONFIG_H
#define FW_CONFIG_H

#include <stdint.h>
#include <stddef.h>

#define FW_CONFIG_MAGIC      "SCBRIDG1"   // 8 bytes, NOT NUL-terminated in flash
#define FW_CONFIG_VERSION    9u

// X360 button bits (the only meaningful values for btn_map[]).
#define XB_DPAD_UP      (uint16_t)(1u << 0)
#define XB_DPAD_DOWN    (uint16_t)(1u << 1)
#define XB_DPAD_LEFT    (uint16_t)(1u << 2)
#define XB_DPAD_RIGHT   (uint16_t)(1u << 3)
#define XB_START_BIT    (uint16_t)(1u << 4)
#define XB_BACK_BIT     (uint16_t)(1u << 5)
#define XB_LS_BIT       (uint16_t)(1u << 6)
#define XB_RS_BIT       (uint16_t)(1u << 7)
#define XB_LB_BIT       (uint16_t)(1u << 8)
#define XB_RB_BIT       (uint16_t)(1u << 9)
#define XB_GUIDE_BIT    (uint16_t)(1u << 10)
#define XB_A_BIT        (uint16_t)(1u << 12)
#define XB_B_BIT        (uint16_t)(1u << 13)
#define XB_X_BIT        (uint16_t)(1u << 14)
#define XB_Y_BIT        (uint16_t)(1u << 15)
#define XB_NONE_BIT     (uint16_t)0

// Trackpad mapping modes (both pads use these).
#define FW_PAD_MODE_OFF     0u
#define FW_PAD_MODE_ABS     1u
#define FW_PAD_MODE_MOUSE   2u

// flags bits.
#define FW_FLAG_YAW_INVERT   0x01u   // flip gyro yaw direction
#define FW_FLAG_PITCH_INVERT 0x02u   // flip gyro pitch direction
#define FW_FLAG_STICK_Y_INV  0x04u   // negate both physical stick Y axes
// Trigger shaping. Both are on by default because hosts that test for an exact
// 100% need them; turning them off gives a straight analog reading, which is
// what a racing game wants. See trig_to_u8 / the click clamp in bridge.c.
#define FW_FLAG_TRIG_LATCH   0x08u   // hold 100% once the trigger is fully pulled
// The controller sets a digital "trigger is fully pressed" bit at the end of the
// stroke. (SDL calls it a click; the 2026 controller has no physical click, the
// firmware derives it from the analog position.) While that bit is set the axis
// is reported as at least 250/255, so a sensor wobble at full pull cannot cancel
// a shot. Off = straight analog value.
#define FW_FLAG_TRIG_FULLCLAMP 0x10u

// gyro_mode values.
#define FW_GYRO_MODE_OFF     0u   // gyro never moves the stick
#define FW_GYRO_MODE_ALWAYS  1u   // gyro always drives the stick
#define FW_GYRO_MODE_PRESS   2u   // gyro only while a gate source is active

// trig_*_btn values.
#define FW_TRIG_BTN_NONE     0xFFu

// gate_trig bits: which triggers can open the gyro gate.
#define FW_GATE_TRIG_L       0x01u
#define FW_GATE_TRIG_R       0x02u

typedef struct __attribute__((packed)) {
  // ---- header (checked by the firmware, patched by the tool) ----
  char     magic[8];            // FW_CONFIG_MAGIC
  uint16_t version;             // FW_CONFIG_VERSION
  uint16_t length;              // sizeof(fw_config_t)
  uint32_t crc32;               // CRC-32/IEEE of the payload, 0 = as built

  // ---- payload ----
  // btn_map[i] is the X360 button emitted while Steam Controller bit i is set,
  // 0 = emit nothing. This covers face buttons, D-pad, bumpers, sticks, the
  // centre buttons and the four back grips (bits 7, 8, 17, 18).
  uint16_t btn_map[32];

  uint16_t gyro_yaw_gain;       // right-stick counts per deg/s   (yaw)
  uint16_t gyro_pitch_gain;     // right-stick counts per deg/s   (pitch)
  uint16_t pad_gain_x100;       // stick fraction per pad width/s, x100
  uint16_t gyro_deadzone_x10;   // deg/s x10
  uint16_t pad_max_step_x1000;  // max normalised pad movement per sample, x1000
  uint16_t gyro_trig_thresh;    // raw trigger counts that open the gyro gate
  int16_t  trig_l_rest;         // raw left  trigger value at rest
  int16_t  trig_r_rest;         // raw right trigger value at rest
  uint8_t  pad_mode;            // FW_PAD_MODE_*
  uint8_t  gyro_mode;           // FW_GYRO_MODE_*
  uint8_t  flags;               // FW_FLAG_*
  uint8_t  gate_trig;           // FW_GATE_TRIG_* : which triggers open the gate
  // Which Steam Controller buttons open the gate (bit i = report button bit i).
  // The gyro is live while ANY selected source is active, so a profile can use
  // the triggers, a grip, the right pad click, or several at once.
  uint32_t gate_btn_mask;
  // Optional: make an analogue trigger also press a button. The value is an
  // X360 button BIT INDEX (0..15) or FW_TRIG_BTN_NONE. The button fires while
  // the trigger is above trig_btn_thresh, with hysteresis; the analogue axis
  // is unaffected.
  uint8_t  trig_l_btn;
  uint8_t  trig_r_btn;
  uint16_t trig_btn_thresh;     // raw trigger counts, ~30% = 9830
  // Percentage of the physical travel at which the analogue axis reports 100%.
  // 100 = stock; 50 makes it a hair trigger that saturates halfway down.
  uint8_t  trig_l_max;
  uint8_t  trig_r_max;
  // Low-pass strength: 1 = raw / no smoothing, higher = smoother but laggier.
  uint8_t  gyro_smooth;         // one-pole divisor on the gyro (default 4)
  uint8_t  pad_smooth;          // one-pole divisor on the pad position (default 1)
  // Speed gate for the right pad in MOUSE mode, in hundredths of a pad-width per
  // second. The pad's reported centroid creeps (~1.1 pad-widths/s) even with a
  // still thumb, so below `lo` the output is exactly zero; above `hi` it is the
  // full pad_gain; in between the state is held (hysteresis) so it cannot
  // chatter. Set lo = hi = 0 to disable the gate entirely.
  uint16_t pad_vel_gate_lo_x100;   // default 60  = 0.60 pad-widths/s
  uint16_t pad_vel_gate_hi_x100;   // default 100 = 1.00 pad-widths/s
  // ---- left pad: drives the LEFT stick, independent of the right pad ----
  // Same tunables as the right pad. The default mode is ABSOLUTE, because
  // MOUSE mode springs the stick back the moment the thumb stops moving,
  // which cannot hold a walk/strafe direction.
  uint16_t pad_l_gain_x100;        // stick fraction per pad width/s, x100
  uint16_t pad_l_max_step_x1000;   // max normalised pad movement per sample, x1000
  uint16_t pad_l_vel_gate_lo_x100; // MOUSE mode only (default 60)
  uint16_t pad_l_vel_gate_hi_x100; // MOUSE mode only (default 100)
  uint8_t  pad_l_mode;             // FW_PAD_MODE_* (default ABS)
  uint8_t  pad_l_smooth;           // one-pole divisor on the pad position (default 1)
  // Radial dead zone on each PHYSICAL stick, in percent (0 = off, 100 = stick
  // off entirely). Applied to the controller's own stick before the pads and
  // gyro add, so a trackpad can drive a stick that the physical stick no longer
  // touches - which also makes R3/L3 clean to click without nudging it.
  uint8_t  stick_dz_l;
  uint8_t  stick_dz_r;
} fw_config_t;

_Static_assert(sizeof(fw_config_t) == 128u,
               "tools/scprofile.py expects a 128-byte blob; update it with the version");

// The blob as built. `used` keeps it even if nothing references it, and the
// private section name makes it easy to find in the map file.
extern const fw_config_t fw_config_default;

// Validates the blob (or accepts it as-is when crc32 == 0), clamps every field
// to a sane range, and points the live configuration at it. Call once at boot.
void fw_config_init(void);

// Same, but for a caller-supplied blob. Exposed so a host-side test can feed in
// a patched image and check that the firmware would accept it.
void fw_config_load_from(const fw_config_t *src);

// The configuration in force. Never NULL after fw_config_init().
extern const fw_config_t *fw_config;

#endif // FW_CONFIG_H
