#pragma once

#include "ffbTypes.h"
#include "freertos/FreeRTOS.h"

// Implements the Logitech "classic" force feedback model: four force slots
// plus a default spring, evaluated once per main loop.
//
// Force sign convention used throughout (and by WheelController's FFB loop):
// a positive normalized force corresponds to a force level above 127.5, i.e.
// a force "located towards the 255 end" which turns the wheel counter-clock-
// wise, towards the 0 (left) end of the axis (protocol.pdf Table 22).
// All forces are normalized to [-1.0, +1.0] (full motor torque = 1.0).
//
// Thread safety: the host command methods are called from the TinyUSB task,
// update() from the FFB loop task. All shared state is protected by a
// portMUX spinlock; update() works on a snapshot.
class FfbController {
public:
  FfbController();

  // --- host commands (TinyUSB task) ---
  // CMD 0x00: store parameters, play state unchanged.
  void download_force(uint8_t force_mask, uint8_t force_type, const uint8_t *params);
  // CMD 0x01: store parameters and start playing.
  void download_and_play_force(uint8_t force_mask, uint8_t force_type, const uint8_t *params);
  // CMD 0x0c: update parameters of a (playing) force; play state and the
  // current level of time based effects are kept.
  void refresh_force(uint8_t force_mask, uint8_t force_type, const uint8_t *params);
  void play_force(uint8_t force_mask);
  void stop_force(uint8_t force_mask);
  void set_default_spring(uint8_t k1, uint8_t k2, uint8_t clip);
  void set_default_spring_enabled(bool on);
  // CMD 0x0a: 0 = off, otherwise number of main loops without an output
  // report after which all forces are stopped.
  void set_watchdog(uint8_t loops);
  // Must be called for every output report received (feeds the watchdog).
  void notify_output_report();
  // Stop all forces and restore the power-up defaults of the effect engine.
  void reset();
  void set_wheel_range_normalized(float wheel_range_normalized);

  // --- FFB loop (called once per main loop, FFB_MAIN_LOOP_MS) ---
  // raw_position: wheel position over the full physical travel, -1.0 (left)
  // .. +1.0 (right). Returns the total force, clamped to [-1, 1].
  float update(float raw_position);
  float get_force() const { return force_current; }
  void print_forces();

private:
  struct DefaultSpring {
    bool on;
    uint8_t k1;
    uint8_t k2;
    uint8_t clip;
  };

  static void store_slot(FfbSlot &slot, uint8_t force_type, const uint8_t *params);
  float evaluate_slot(int index, const FfbSlot &slot, FfbSlotState &state,
                      float position, float velocity, bool &finished);

  mutable portMUX_TYPE lock;

  // shared state (protected by lock)
  FfbSlot slots[FFB_NUM_SLOTS];
  FfbSlotState slot_states[FFB_NUM_SLOTS];
  uint32_t slot_generation[FFB_NUM_SLOTS];
  uint8_t forces_enabled;
  DefaultSpring default_spring;
  float wheel_range_normalized;
  uint8_t watchdog_loops;
  uint32_t loops_since_report;

  // private to the FFB loop task
  volatile float force_current;
  float last_position;
  float velocity_filtered;
  bool have_last_position;
};
