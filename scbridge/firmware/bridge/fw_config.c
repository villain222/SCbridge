/*
 * fw_config.c â€” the built-in profile and the boot-time validation of it.
 *
 * Everything a profile can change lives here. bridge.c only ever reads
 * fw_config->..., so there is exactly one place to look when adding a setting.
 */
#include "fw_config.h"

#include <stdbool.h>
#include <string.h>

//--------------------------------------------------------------------
// Defaults (these are also the values the patcher starts from)
//--------------------------------------------------------------------
// btn_map covers every Steam Controller bit we know about. Bits 4, 20..31 are
// unmapped; 7/8/17/18 are the four back grips (R4, R5, L4, L5).
#define FW_DEFAULT_BTN_MAP                                                 \
  {                                                                        \
    [0]  = XB_A_BIT,        /* A               */                          \
    [1]  = XB_B_BIT,        /* B               */                          \
    [2]  = XB_X_BIT,        /* X               */                          \
    [3]  = XB_Y_BIT,        /* Y               */                          \
    [5]  = XB_RS_BIT,       /* right stick click           */              \
    [6]  = XB_START_BIT,    /* right small centre button    */             \
    [7]  = XB_B_BIT,        /* back grip R4 (right upper)   */             \
    [8]  = XB_B_BIT,        /* back grip R5 (right lower)   */             \
    [9]  = XB_RB_BIT,       /* right bumper                */               \
    [10] = XB_DPAD_DOWN,    /* D-pad down                  */               \
    [11] = XB_DPAD_RIGHT,   /* D-pad right                 */               \
    [12] = XB_DPAD_LEFT,    /* D-pad left                  */               \
    [13] = XB_DPAD_UP,      /* D-pad up                    */               \
    [14] = XB_BACK_BIT,     /* left small centre button     */             \
    [15] = XB_LS_BIT,       /* left stick click            */               \
    [16] = XB_GUIDE_BIT,    /* "..." (Steam)               */               \
    [17] = XB_A_BIT,        /* back grip L4 (left upper)    */             \
    [18] = XB_A_BIT,        /* back grip L5 (left lower)    */             \
    [19] = XB_LB_BIT,       /* left bumper                 */               \
  }

#define FW_DEFAULT_FIELDS                                                  \
  .btn_map            = FW_DEFAULT_BTN_MAP,                                \
  .gyro_yaw_gain      = 160,      /* stick counts per deg/s            */   \
  .gyro_pitch_gain    = 140,                                               \
  .pad_gain_x100      = 25,       /* 0.25 stick per pad width/s       */   \
  .gyro_deadzone_x10  = 25,       /* 2.5 deg/s                        */   \
  .pad_max_step_x1000 = 80,       /* 0.080 normalised pad step        */   \
  .gyro_trig_thresh   = 1500,     /* ~4.6% of trigger travel          */   \
  .trig_l_rest        = 0,                                                 \
  .trig_r_rest        = 86,                                                \
  .pad_mode           = FW_PAD_MODE_MOUSE,                                 \
  .gyro_mode          = FW_GYRO_MODE_PRESS,                               \
  .gate_trig          = FW_GATE_TRIG_L | FW_GATE_TRIG_R,                   \
  .gate_btn_mask      = 0,                                                 \
  .trig_l_btn         = FW_TRIG_BTN_NONE,                                  \
  .trig_r_btn         = FW_TRIG_BTN_NONE,                                  \
  .trig_btn_thresh    = 9830,     /* ~30% of full travel              */   \
  .trig_l_max         = 100,      /* full scale at 100% of travel     */   \
  .trig_r_max         = 100,                                               \
  .gyro_smooth        = 4,        /* stock one-pole divisor            */   \
  .pad_smooth         = 1,        /* 1 = raw pad position              */   \
  .pad_vel_gate_lo_x100 = 60,     /* 0.60 pad-widths/s                  */  \
  .pad_vel_gate_hi_x100 = 100,    /* 1.00 pad-widths/s                  */  \
  .pad_l_gain_x100        = 25,   /* 0.25 stick per pad width/s         */  \
  .pad_l_max_step_x1000   = 80,   /* 0.080 normalised pad step          */  \
  .pad_l_vel_gate_lo_x100 = 60,   /* MOUSE mode only                    */  \
  .pad_l_vel_gate_hi_x100 = 100,                                            \
  .pad_l_mode             = FW_PAD_MODE_ABS,                                \
  .pad_l_smooth           = 1,    /* 1 = raw pad position               */  \
  .stick_dz_l             = 0,    /* physical stick off at 100          */  \
  .stick_dz_r             = 0,                                              \
  .flags              = FW_FLAG_TRIG_LATCH | FW_FLAG_TRIG_FULLCLAMP

#define FW_HEADER                                                          \
  .version = FW_CONFIG_VERSION,                                            \
  .length  = (uint16_t)sizeof(fw_config_t),                                \
  .crc32   = 0

// The blob the patcher rewrites. Kept in its own subsection so it is easy to
// spot in the map file, and 8-byte aligned so the tool can patch whole words.
__attribute__((used, aligned(8), section(".rodata.fwcfg")))
const fw_config_t fw_config_default = {
  .magic = { 'S', 'C', 'B', 'R', 'I', 'D', 'G', '1' },
  FW_HEADER,
  FW_DEFAULT_FIELDS,
};

// Used only if the blob fails validation (corrupt flash, bad patch). A
// deliberately different magic keeps "SCBRIDG1" unique in the image, which is
// what lets the patcher find the live blob without guessing.
static const fw_config_t fw_config_fallback = {
  .magic = { 'S', 'C', 'B', 'R', 'I', 'D', 'G', 'F' },
  FW_HEADER,
  FW_DEFAULT_FIELDS,
};

static fw_config_t cfg_ram;
const fw_config_t *fw_config = &fw_config_fallback;

//--------------------------------------------------------------------
// Helpers
//--------------------------------------------------------------------
// CRC-32/IEEE (the same polynomial and bit order as Python's zlib.crc32).
static uint32_t crc32_ieee(const uint8_t *p, size_t n) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) {
    crc ^= p[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
    }
  }
  return ~crc;
}

static uint16_t clamp_u16(uint32_t v, uint32_t lo, uint32_t hi) {
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  return (uint16_t)v;
}

static int16_t clamp_s16(int32_t v, int32_t lo, int32_t hi) {
  if (v < lo) v = lo;
  if (v > hi) v = hi;
  return (int16_t)v;
}

//--------------------------------------------------------------------
// Boot-time validation
//--------------------------------------------------------------------
void fw_config_init(void) {
  fw_config_load_from(&fw_config_default);
}

void fw_config_load_from(const fw_config_t *src) {
  const bool header_ok =
      memcmp(src->magic, FW_CONFIG_MAGIC, sizeof(src->magic)) == 0 &&
      src->version == FW_CONFIG_VERSION &&
      src->length  == (uint16_t)sizeof(fw_config_t);

  size_t const payload_off = offsetof(fw_config_t, btn_map);
  bool body_ok = false;
  if (header_ok) {
    uint32_t const want = src->crc32;
    if (want == 0u) {
      body_ok = true;   // as-built image: intentionally has no CRC
    } else {
      body_ok = want == crc32_ieee((const uint8_t *)src + payload_off,
                                   sizeof(fw_config_t) - payload_off);
    }
  }

  memcpy(&cfg_ram, body_ok ? src : &fw_config_fallback, sizeof(cfg_ram));

  // Clamp everything, so a plausible-but-wrong profile can never drive the
  // report code into a division by zero, a negative span, or a stuck axis.
  cfg_ram.gyro_yaw_gain      = clamp_u16(cfg_ram.gyro_yaw_gain,      20, 640);
  cfg_ram.gyro_pitch_gain    = clamp_u16(cfg_ram.gyro_pitch_gain,    20, 640);
  cfg_ram.pad_gain_x100      = clamp_u16(cfg_ram.pad_gain_x100,       2, 200);
  cfg_ram.gyro_deadzone_x10  = clamp_u16(cfg_ram.gyro_deadzone_x10,   0, 500);
  cfg_ram.pad_max_step_x1000 = clamp_u16(cfg_ram.pad_max_step_x1000,  5, 1000);
  cfg_ram.gyro_trig_thresh   = clamp_u16(cfg_ram.gyro_trig_thresh,    0, 32000);
  cfg_ram.trig_l_rest        = clamp_s16(cfg_ram.trig_l_rest,     -4096, 8192);
  cfg_ram.trig_r_rest        = clamp_s16(cfg_ram.trig_r_rest,     -4096, 8192);
  if (cfg_ram.pad_mode > FW_PAD_MODE_MOUSE) cfg_ram.pad_mode = FW_PAD_MODE_MOUSE;
  if (cfg_ram.pad_l_mode > FW_PAD_MODE_MOUSE) cfg_ram.pad_l_mode = FW_PAD_MODE_MOUSE;
  if (cfg_ram.gyro_mode > FW_GYRO_MODE_PRESS) cfg_ram.gyro_mode = FW_GYRO_MODE_PRESS;
  cfg_ram.gate_trig &= (FW_GATE_TRIG_L | FW_GATE_TRIG_R);
  cfg_ram.flags &= (FW_FLAG_YAW_INVERT | FW_FLAG_PITCH_INVERT |
                    FW_FLAG_STICK_Y_INV | FW_FLAG_TRIG_LATCH |
                    FW_FLAG_TRIG_FULLCLAMP);
  if (cfg_ram.trig_l_btn > 15u) cfg_ram.trig_l_btn = FW_TRIG_BTN_NONE;
  if (cfg_ram.trig_r_btn > 15u) cfg_ram.trig_r_btn = FW_TRIG_BTN_NONE;
  // Keep the press point above any plausible trigger rest value, otherwise the
  // button would be held permanently with the trigger untouched.
  cfg_ram.trig_btn_thresh = clamp_u16(cfg_ram.trig_btn_thresh, 500, 32000);
  // 20% is the shortest sensible full-scale point; below that the trigger is
  // effectively a button with no resolution.
  cfg_ram.trig_l_max = (uint8_t)clamp_u16(cfg_ram.trig_l_max, 20, 100);
  cfg_ram.trig_r_max = (uint8_t)clamp_u16(cfg_ram.trig_r_max, 20, 100);
  cfg_ram.gyro_smooth = (uint8_t)clamp_u16(cfg_ram.gyro_smooth, 1, 16);
  cfg_ram.pad_smooth  = (uint8_t)clamp_u16(cfg_ram.pad_smooth, 1, 12);
  cfg_ram.pad_l_gain_x100      = clamp_u16(cfg_ram.pad_l_gain_x100,       2, 200);
  cfg_ram.pad_l_max_step_x1000 = clamp_u16(cfg_ram.pad_l_max_step_x1000,  5, 1000);
  cfg_ram.pad_l_smooth         = (uint8_t)clamp_u16(cfg_ram.pad_l_smooth, 1, 12);
  // Physical stick dead zones: percent of the half-range. 0 = off, 100 = the
  // stick is ignored completely.
  if (cfg_ram.stick_dz_l > 100u) cfg_ram.stick_dz_l = 100u;
  if (cfg_ram.stick_dz_r > 100u) cfg_ram.stick_dz_r = 100u;
  // Pad speed gate: both ends are hundredths of a pad-width per second. Keep
  // `hi` at or above `lo`; 0/0 disables the gate (previous behaviour).
  cfg_ram.pad_vel_gate_lo_x100 = clamp_u16(cfg_ram.pad_vel_gate_lo_x100, 0, 1000);
  cfg_ram.pad_vel_gate_hi_x100 = clamp_u16(cfg_ram.pad_vel_gate_hi_x100, 0, 1000);
  if (cfg_ram.pad_vel_gate_hi_x100 < cfg_ram.pad_vel_gate_lo_x100) {
    cfg_ram.pad_vel_gate_hi_x100 = cfg_ram.pad_vel_gate_lo_x100;
  }
  cfg_ram.pad_l_vel_gate_lo_x100 = clamp_u16(cfg_ram.pad_l_vel_gate_lo_x100, 0, 1000);
  cfg_ram.pad_l_vel_gate_hi_x100 = clamp_u16(cfg_ram.pad_l_vel_gate_hi_x100, 0, 1000);
  if (cfg_ram.pad_l_vel_gate_hi_x100 < cfg_ram.pad_l_vel_gate_lo_x100) {
    cfg_ram.pad_l_vel_gate_hi_x100 = cfg_ram.pad_l_vel_gate_lo_x100;
  }
  for (int i = 0; i < 32; i++) {
    cfg_ram.btn_map[i] &= 0xF7FFu;   // bit 11 is not an X360 button
  }

  fw_config = &cfg_ram;
}
