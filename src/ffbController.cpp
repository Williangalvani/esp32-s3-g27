#include "ffbController.h"
#include "esp_log.h"
#include <algorithm>
#include <cmath>
#include <cstring>

static const char *TAG = "ffb";

namespace {

// Force levels are 0..255 with no force at 127/128 (Table 22).
constexpr float kLevelZero = 127.5f;
constexpr float kLevelScale = 127.5f;

// Axis position is handled in 8 bit units (0 = left, 255 = right), as the
// protocol defines it (section 2.3.1). The auto-centering springs and the
// default spring use a dead band of +-1 count around the axis centre
// (section 3.2.4). The axis travel is known from homing, so the centre is
// fixed at 127.5 instead of being learnt from Min/Max.
constexpr float kAxisCenter = 127.5f;
constexpr float kAutoCenterDeadBand = 1.0f;

// Damper / friction velocity is measured in 8 bit axis units per main loop.
// Real wheels measure position with much more resolution than 8 bits, so the
// raw velocity is scaled up before applying the damper coefficient. With a
// 900 degree range, 500 deg/s is ~0.28 units/loop -> 18 "level units" before
// the K coefficient. Tunable.
constexpr float kDamperVelocityScale = 64.0f;
// Low pass filter on the velocity estimate (0..1, 1 = no filtering).
constexpr float kVelocityFilterAlpha = 0.25f;
// Friction: force builds up over kFrictionStaticVelocity (avoids chatter at
// standstill) and decays slowly with speed (section 3.2.15: "the force effect
// decreases as the velocity increases").
constexpr float kFrictionStaticVelocity = 0.01f;
constexpr float kFrictionDecayVelocity = 1.0f;

// Soft end stop when the wheel goes past the range set with EXT_CMD 0x81 /
// 0x02 / 0x03: force grows linearly with the overshoot (in normalized raw
// position) and saturates at full force. 40 -> full force ~11 deg past the
// end stop.
constexpr float kEndStopGain = 40.0f;

// Global torque limit applied to the summed force.
constexpr float kMaxTotalForce = 1.0f;

float clampf(float v, float lo, float hi) { return std::min(std::max(v, lo), hi); }

float level_to_force(float level) {
  return clampf((level - kLevelZero) / kLevelScale, -1.0f, 1.0f);
}

float clip_to_force(uint8_t clip) { return clip / 255.0f; }

// Table 27 (the G27 is not one of the devices using the swapped Table 28).
float classic_coefficient(uint8_t k) {
  static const float table[8] = {0.25f, 0.5f, 0.75f, 1.0f, 1.5f, 2.0f, 3.0f, 4.0f};
  return table[k & 0x07];
}

// High resolution K (0..15) is "a linear slope with 0 the weakest and 15 the
// strongest, device dependent" (Table 47). Map it linearly onto the range of
// the classic table: 0 -> 0, 15 -> 4x offset.
float hires_coefficient(uint8_t k) { return (k & 0x0F) * (4.0f / 15.0f); }

// Spring around [d1, d2] (Tables 25-27). Offset is in 8 bit axis units; a
// coefficient of 1 gives "force = offset" in level units. Positive result
// pushes towards the 0 end, so a non-inverted spring is restoring.
float spring_force(float position, float d1, float d2, float k1, float k2,
                   bool s1, bool s2, float clip) {
  float f = 0.0f;
  if (position > d2) {
    f = k2 * (position - d2);
    if (s2) f = -f;
  } else if (position < d1) {
    f = k1 * (position - d1);
    if (s1) f = -f;
  }
  return clampf(f / kLevelScale, -clip, clip);
}

// Damper (Tables 29/30): K1/S1 apply when moving left, K2/S2 when moving
// right. S = 0 opposes the movement.
float damper_force(float velocity, float k1, float k2, bool s1, bool s2, float clip) {
  float v = velocity * kDamperVelocityScale;
  float f;
  if (v < 0.0f) {
    f = k1 * v;
    if (s1) f = -f;
  } else {
    f = k2 * v;
    if (s2) f = -f;
  }
  return clampf(f / kLevelScale, -clip, clip);
}

// Friction (Table 51): K1/K2 are 0..255 force magnitudes, CLIP the max force.
float friction_force(float velocity, uint8_t k1, uint8_t k2, bool s1, bool s2, float clip) {
  float speed = std::fabs(velocity);
  float build_up = std::min(1.0f, speed / kFrictionStaticVelocity);
  float decay = 1.0f / (1.0f + speed / kFrictionDecayVelocity);
  float f;
  if (velocity < 0.0f) {
    f = -(k1 / 255.0f) * build_up * decay;
    if (s1) f = -f;
  } else {
    f = (k2 / 255.0f) * build_up * decay;
    if (s2) f = -f;
  }
  return clampf(f, -clip, clip);
}

uint8_t step_interval(uint8_t t) { return t ? t : 1; }

} // namespace

FfbController::FfbController()
  : lock(portMUX_INITIALIZER_UNLOCKED),
    forces_enabled(0),
    default_spring{false, 0, 0, 0},
    wheel_range_normalized(1.0f),
    watchdog_loops(0),
    loops_since_report(0),
    force_current(0.0f),
    last_position(kAxisCenter),
    velocity_filtered(0.0f),
    have_last_position(false) {
  memset(slots, 0, sizeof(slots));
  memset(slot_states, 0, sizeof(slot_states));
  memset(slot_generation, 0, sizeof(slot_generation));
}

void FfbController::store_slot(FfbSlot &slot, uint8_t force_type, const uint8_t *params) {
  slot.type = force_type;
  memcpy(slot.p, params, FFB_SLOT_PARAM_COUNT);
}

void FfbController::download_force(uint8_t force_mask, uint8_t force_type, const uint8_t *params) {
  portENTER_CRITICAL(&lock);
  for (int i = 0; i < FFB_NUM_SLOTS; i++) {
    if (force_mask & (1 << i)) {
      store_slot(slots[i], force_type, params);
      slot_states[i] = FfbSlotState{};
      slot_generation[i]++;
    }
  }
  portEXIT_CRITICAL(&lock);
}

void FfbController::download_and_play_force(uint8_t force_mask, uint8_t force_type, const uint8_t *params) {
  portENTER_CRITICAL(&lock);
  for (int i = 0; i < FFB_NUM_SLOTS; i++) {
    if (force_mask & (1 << i)) {
      store_slot(slots[i], force_type, params);
      slot_states[i] = FfbSlotState{};
      slot_generation[i]++;
    }
  }
  forces_enabled |= force_mask & 0x0F;
  portEXIT_CRITICAL(&lock);
}

void FfbController::refresh_force(uint8_t force_mask, uint8_t force_type, const uint8_t *params) {
  portENTER_CRITICAL(&lock);
  for (int i = 0; i < FFB_NUM_SLOTS; i++) {
    if (force_mask & (1 << i)) {
      if (slots[i].type != force_type) {
        // Undefined per spec (section 3.1.11); restart the effect cleanly.
        slot_states[i] = FfbSlotState{};
        slot_generation[i]++;
      }
      store_slot(slots[i], force_type, params);
    }
  }
  portEXIT_CRITICAL(&lock);
}

void FfbController::play_force(uint8_t force_mask) {
  portENTER_CRITICAL(&lock);
  for (int i = 0; i < FFB_NUM_SLOTS; i++) {
    uint8_t bit = 1 << i;
    if ((force_mask & bit) && !(forces_enabled & bit)) {
      // (Re)start time based effects from their initial level.
      slot_states[i] = FfbSlotState{};
      slot_generation[i]++;
    }
  }
  forces_enabled |= force_mask & 0x0F;
  portEXIT_CRITICAL(&lock);
}

void FfbController::stop_force(uint8_t force_mask) {
  portENTER_CRITICAL(&lock);
  forces_enabled &= ~force_mask;
  portEXIT_CRITICAL(&lock);
}

void FfbController::set_default_spring(uint8_t k1, uint8_t k2, uint8_t clip) {
  portENTER_CRITICAL(&lock);
  default_spring.k1 = k1 & 0x07;
  default_spring.k2 = k2 & 0x07;
  default_spring.clip = clip;
  portEXIT_CRITICAL(&lock);
}

void FfbController::set_default_spring_enabled(bool on) {
  portENTER_CRITICAL(&lock);
  default_spring.on = on;
  portEXIT_CRITICAL(&lock);
}

void FfbController::set_watchdog(uint8_t loops) {
  portENTER_CRITICAL(&lock);
  watchdog_loops = loops;
  loops_since_report = 0;
  portEXIT_CRITICAL(&lock);
}

void FfbController::notify_output_report() {
  portENTER_CRITICAL(&lock);
  loops_since_report = 0;
  portEXIT_CRITICAL(&lock);
}

void FfbController::reset() {
  portENTER_CRITICAL(&lock);
  forces_enabled = 0;
  memset(slots, 0, sizeof(slots));
  memset(slot_states, 0, sizeof(slot_states));
  for (int i = 0; i < FFB_NUM_SLOTS; i++) {
    slot_generation[i]++;
  }
  default_spring = DefaultSpring{false, 0, 0, 0};
  watchdog_loops = 0;
  loops_since_report = 0;
  portEXIT_CRITICAL(&lock);
}

void FfbController::set_wheel_range_normalized(float range_normalized) {
  portENTER_CRITICAL(&lock);
  wheel_range_normalized = range_normalized;
  portEXIT_CRITICAL(&lock);
}

void FfbController::print_forces() {
  ESP_LOGI(TAG, "total force: %f", (double)force_current);
}

float FfbController::evaluate_slot(int index, const FfbSlot &slot, FfbSlotState &st,
                                   float position, float velocity, bool &finished) {
  const uint8_t *p = slot.p;
  finished = false;

  switch ((EnumForceType)slot.type) {
    case EnumForceType::CONSTANT:
      // Table 24: byte 2 + i is the level of slot Fi.
      return level_to_force(p[index]);

    case EnumForceType::SPRING:
      // Table 25: D1, D2, K2<<4 | K1, S2<<4 | S1, CLIP
      return spring_force(position, p[0], p[1],
                          classic_coefficient(p[2] & 0x07), classic_coefficient((p[2] >> 4) & 0x07),
                          p[3] & 0x01, (p[3] >> 4) & 0x01, clip_to_force(p[4]));

    case EnumForceType::DAMPER:
      // Table 29: K1, S1, K2, S2 (no clip)
      return damper_force(velocity, classic_coefficient(p[0] & 0x07), classic_coefficient(p[2] & 0x07),
                          p[1] & 0x01, p[3] & 0x01, 1.0f);

    case EnumForceType::AUTO_CNT_SPRING:
      // Table 31: K1, K2, CLIP
      return spring_force(position, kAxisCenter - kAutoCenterDeadBand, kAxisCenter + kAutoCenterDeadBand,
                          classic_coefficient(p[0] & 0x07), classic_coefficient(p[1] & 0x07),
                          false, false, clip_to_force(p[2]));

    case EnumForceType::SAWTOOTH_UP:
    case EnumForceType::SAWTOOTH_DN: {
      // Tables 32-35: L1 (max), L2 (min), L0 (initial), 0, T3<<4 | INC
      const float l1 = p[0], l2 = p[1];
      const uint8_t t3 = step_interval(p[4] >> 4), inc = p[4] & 0x0F;
      if (!st.started) {
        st.started = true;
        st.level = p[2];
        st.loops = 0;
      }
      const float out = st.level;
      if (++st.loops >= t3) {
        st.loops = 0;
        if ((EnumForceType)slot.type == EnumForceType::SAWTOOTH_UP) {
          st.level += inc;
          if (st.level > l1) st.level = l2;
        } else {
          st.level -= inc;
          if (st.level < l2) st.level = l1;
        }
      }
      return level_to_force(out);
    }

    case EnumForceType::TRAPEZOID: {
      // Tables 36/37: L1 (max), L2 (min), T1 (hold L1), T2 (hold L2), T3<<4 | S
      const float l1 = p[0], l2 = p[1];
      const uint8_t t1 = p[2], t2 = p[3], t3 = step_interval(p[4] >> 4);
      const float s = (p[4] & 0x0F) ? (p[4] & 0x0F) : 255.0f;
      if (!st.started) {
        st.started = true;
        st.level = l1;
        st.phase = 0;
        st.loops = 0;
      }
      const float out = st.level;
      st.loops++;
      switch (st.phase) {
        case 0: // hold L1
          if (st.loops >= t1) { st.phase = 1; st.loops = 0; }
          break;
        case 1: // falling
          if (st.loops >= t3) {
            st.loops = 0;
            st.level -= s;
            if (st.level <= l2) { st.level = l2; st.phase = 2; }
          }
          break;
        case 2: // hold L2
          if (st.loops >= t2) { st.phase = 3; st.loops = 0; }
          break;
        default: // rising
          if (st.loops >= t3) {
            st.loops = 0;
            st.level += s;
            if (st.level >= l1) { st.level = l1; st.phase = 0; }
          }
          break;
      }
      return level_to_force(out);
    }

    case EnumForceType::RECTANGLE: {
      // Tables 38/39: L1, L2, T1 (duration L1), T2 (duration L2), P (phase)
      const uint8_t t1 = step_interval(p[2]), t2 = step_interval(p[3]);
      const uint16_t phase = p[4];
      if (!st.started) {
        st.started = true;
        st.loops = 0;
        // "If P*2 < T1 the force starts at L1, otherwise at L2. If
        // P > T1 + T2 the phase is 0."
        st.phase = (phase > (uint16_t)(p[2] + p[3]) || phase * 2 < p[2]) ? 0 : 1;
      }
      const float out = st.phase == 0 ? p[0] : p[1];
      if (++st.loops >= (st.phase == 0 ? t1 : t2)) {
        st.loops = 0;
        st.phase ^= 1;
      }
      return level_to_force(out);
    }

    case EnumForceType::VARIABLE: {
      // Tables 40/41: only F0 and F2. L1, L2, T1<<4|S1, T2<<4|S2, D2<<4|D1.
      // D = 0 increasing, D = 1 decreasing; the level is clipped at 0/255.
      if (index != 0 && index != 2) {
        return 0.0f;
      }
      const bool f0 = index == 0;
      const uint8_t initial = f0 ? p[0] : p[1];
      const uint8_t ts = f0 ? p[2] : p[3];
      const uint8_t t = step_interval(ts >> 4);
      const uint8_t s = ts & 0x0F;
      const bool decreasing = f0 ? (p[4] & 0x01) : ((p[4] >> 4) & 0x01);
      if (!st.started) {
        st.started = true;
        st.level = initial;
        st.loops = 0;
      }
      const float out = st.level;
      if (++st.loops >= t) {
        st.loops = 0;
        st.level = clampf(st.level + (decreasing ? -(float)s : (float)s), 0.0f, 255.0f);
      }
      return level_to_force(out);
    }

    case EnumForceType::RAMP: {
      // Tables 42/43: L1 (max), L2 (min), D, T<<4 | S. D = 0 ramps up from L2
      // to L1, D = 1 the reverse. Stops playing once the target is reached.
      const float l1 = p[0], l2 = p[1];
      const bool reverse = p[2] & 0x01;
      const uint8_t t = step_interval(p[3] >> 4);
      const float s = p[3] & 0x0F;
      const float start = reverse ? l1 : l2;
      const float target = reverse ? l2 : l1;
      if (!st.started) {
        st.started = true;
        st.level = start;
        st.loops = 0;
      }
      const float out = st.level;
      if (st.level == target) {
        finished = true;
      } else if (++st.loops >= t) {
        st.loops = 0;
        if (target > st.level) {
          st.level = std::min(st.level + s, target);
        } else {
          st.level = std::max(st.level - s, target);
        }
      }
      return level_to_force(out);
    }

    case EnumForceType::SQUARE_WAVE: {
      // Tables 44/45: A, TLOW, THIGH (T = loops per state), N periods (0 = 256)
      const float amplitude = p[0] / 255.0f;
      uint16_t t = (uint16_t)(p[1] | (p[2] << 8));
      if (t == 0) t = 1;
      const uint32_t periods = p[3] ? p[3] : 256;
      if (!st.started) {
        st.started = true;
        st.phase = 0;
        st.loops = 0;
        st.count = 0;
      }
      if (st.count >= periods) {
        finished = true;
        return 0.0f;
      }
      const float out = st.phase == 0 ? amplitude : -amplitude;
      if (++st.loops >= t) {
        st.loops = 0;
        st.phase ^= 1;
        if (st.phase == 0) st.count++;
      }
      return out;
    }

    case EnumForceType::HI_RES_SPRING: {
      // Tables 46-48: D1, D2 (11 bit with the DFP low bits in byte 5),
      // K2<<4 | K1, D2[2:0]<<5 | S2<<4 | D1[2:0]<<1 | S1, CLIP
      const float d1 = ((p[0] << 3) | ((p[3] >> 1) & 0x07)) / 8.0f;
      const float d2 = ((p[1] << 3) | ((p[3] >> 5) & 0x07)) / 8.0f;
      return spring_force(position, d1, d2,
                          hires_coefficient(p[2] & 0x0F), hires_coefficient(p[2] >> 4),
                          p[3] & 0x01, (p[3] >> 4) & 0x01, clip_to_force(p[4]));
    }

    case EnumForceType::HI_RES_DAMPER: {
      // Table 49: K1, S1, K2, S2, CLIP (CLIP only defined for the DFP; 0
      // means "not used" -> no clipping).
      const float clip = p[4] ? clip_to_force(p[4]) : 1.0f;
      return damper_force(velocity, hires_coefficient(p[0]), hires_coefficient(p[2]),
                          p[1] & 0x01, p[3] & 0x01, clip);
    }

    case EnumForceType::HI_RES_AUTO_CNT_SPRING:
      // Table 50: K1, K2, CLIP
      return spring_force(position, kAxisCenter - kAutoCenterDeadBand, kAxisCenter + kAutoCenterDeadBand,
                          hires_coefficient(p[0]), hires_coefficient(p[1]),
                          false, false, clip_to_force(p[2]));

    case EnumForceType::FRICTION:
      // Table 51: K1, K2, CLIP, S2<<4 | S1
      return friction_force(velocity, p[0], p[1], p[3] & 0x01, (p[3] >> 4) & 0x01,
                            clip_to_force(p[2]));
  }
  return 0.0f;
}

float FfbController::update(float raw_position) {
  if (!std::isfinite(raw_position)) {
    force_current = 0.0f;
    return 0.0f;
  }

  // Snapshot the shared state.
  FfbSlot local_slots[FFB_NUM_SLOTS];
  FfbSlotState local_states[FFB_NUM_SLOTS];
  uint32_t local_generation[FFB_NUM_SLOTS];
  uint8_t enabled;
  DefaultSpring spring;
  float range_normalized;

  portENTER_CRITICAL(&lock);
  if (watchdog_loops != 0 && ++loops_since_report > watchdog_loops) {
    // Section 3.1.9: the device resets when the watchdog expires. Stop all
    // effects (the motor-safe part of a reset).
    forces_enabled = 0;
    default_spring.on = false;
    watchdog_loops = 0;
  }
  memcpy(local_slots, slots, sizeof(local_slots));
  memcpy(local_states, slot_states, sizeof(local_states));
  memcpy(local_generation, slot_generation, sizeof(local_generation));
  enabled = forces_enabled;
  spring = default_spring;
  range_normalized = wheel_range_normalized;
  portEXIT_CRITICAL(&lock);

  range_normalized = clampf(range_normalized, 40.0f / 900.0f, 1.0f);

  float force = 0.0f;

  // Soft end stop at the configured wheel range.
  float overshoot = std::fabs(raw_position) - range_normalized;
  if (overshoot > 0.0f) {
    float f = std::min(1.0f, overshoot * kEndStopGain);
    // Positive force pushes towards the left end.
    force += raw_position > 0.0f ? f : -f;
  }

  // Position of the reported axis in 8 bit units (0 = left, 255 = right).
  float scaled = clampf(raw_position / range_normalized, -1.0f, 1.0f);
  float position = (scaled + 1.0f) * 127.5f;

  // Velocity in axis units per main loop (positive = moving right).
  float velocity_raw = have_last_position ? position - last_position : 0.0f;
  last_position = position;
  have_last_position = true;
  velocity_filtered += kVelocityFilterAlpha * (velocity_raw - velocity_filtered);

  if (spring.on) {
    force += spring_force(position, kAxisCenter - kAutoCenterDeadBand, kAxisCenter + kAutoCenterDeadBand,
                          classic_coefficient(spring.k1), classic_coefficient(spring.k2),
                          false, false, clip_to_force(spring.clip));
  }

  uint8_t finished_mask = 0;
  for (int i = 0; i < FFB_NUM_SLOTS; i++) {
    if (enabled & (1 << i)) {
      bool finished = false;
      force += evaluate_slot(i, local_slots[i], local_states[i], position, velocity_filtered, finished);
      if (finished) {
        finished_mask |= (1 << i);
      }
    }
  }

  // Write back the run-time state of effects that were not replaced by the
  // host while we were computing.
  portENTER_CRITICAL(&lock);
  for (int i = 0; i < FFB_NUM_SLOTS; i++) {
    if (slot_generation[i] == local_generation[i]) {
      slot_states[i] = local_states[i];
      if (finished_mask & (1 << i)) {
        forces_enabled &= ~(1 << i);
      }
    }
  }
  portEXIT_CRITICAL(&lock);

  if (!std::isfinite(force)) {
    force = 0.0f;
  }
  force = clampf(force, -kMaxTotalForce, kMaxTotalForce);
  force_current = force;
  return force;
}
