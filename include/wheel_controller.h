#ifndef WHEEL_CONTROLLER_H
#define WHEEL_CONTROLLER_H

#include <atomic>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "driver/ledc.h"

// Forward declaration
class FfbController;

// Motor pins
#define MOT_A 11
#define MOT_B 12

// Encoder pins
#define ENC_A 13
#define ENC_B 14

// PWM configuration
#define PWM_FREQ        20000    // 20kHz PWM frequency
#define PWM_CHANNEL_A   LEDC_CHANNEL_1
#define PWM_CHANNEL_B   LEDC_CHANNEL_0
#define PWM_RESOLUTION  LEDC_TIMER_8_BIT  // 8-bit resolution (0-255)

// Constants for wheel position
#define WHEEL_CENTER_POS 0        // Center position
#define WHEEL_MIN_POS -32768      // Minimum encoder position
#define WHEEL_MAX_POS 32767       // Maximum encoder position
#define WHEEL_RANGE 900           // Full rotation range in degrees
#define WHEEL_RANGE_MIN 40        // EXT_CMD 0x81 limits (protocol.pdf 3.3.9)
#define WHEEL_RANGE_MAX 900

// FFB main loop period. The Logitech "fixed loop" mode updates forces every
// 2 ms (protocol.pdf Table 18); all "main loop" counts of the time based
// effects refer to this period. Needs CONFIG_FREERTOS_HZ >= 500 to be exact.
#define FFB_MAIN_LOOP_MS 2

class WheelController {
private:
    // Homing state (written by the homing task, read by everyone else)
    std::atomic<bool> homed;
    SemaphoreHandle_t homing_done;

    // Encoder related members
    pcnt_unit_handle_t pcnt_unit;
    int16_t current_position;
    int16_t target_position;

    // FFB Controller reference
    FfbController* ffb_controller;

    // Motor control related members
    bool motor_enabled;
    int8_t motor_power;       // -100 to 100 (percentage)

    // Homing related members
    int32_t left_most;        // Leftmost encoder position detected during homing
    int32_t right_most;       // Rightmost encoder position detected during homing
    int32_t center;           // Center position calculated during homing
    int32_t half_span;        // (right_most - left_most) / 2, signed (encoder polarity)
    // Task handles
    TaskHandle_t monitor_task_handle;
    TaskHandle_t homing_task_handle;

    // Wheel range (degrees), set by the host
    portMUX_TYPE range_lock;
    float wheel_range;
    float wheel_range_normalized; // 1.0 = 900 degrees

    // PID control parameters
    float p_gain;             // Proportional gain
    float i_gain;             // Integral gain
    float d_gain;             // Derivative gain
    int32_t integral_error;   // Accumulated error (for I term)
    int16_t previous_error;   // Previous error (for D term)
    int16_t deadzone;         // Error deadzone to reduce jitter
    int32_t max_integral;     // Maximum integral accumulation to prevent windup

    // Private methods
    void setup_encoder();
    void setup_motor();
    void set_motor_power(int8_t power);
    int8_t calculate_pid_force();
    void drive(float power);  // raw motor output, -1.0 (left) .. 1.0 (right)
    bool find_limit(bool to_left, int32_t &limit);

    // Static task function
    static void monitor_task_func(void* pvParameters);
    static void homing_task_func(void* pvParameters);

public:
    // Updated constructor with FfbController reference
    WheelController(FfbController* ffb = nullptr);
    ~WheelController();

    // Set the FFB controller reference
    void set_ffb_controller(FfbController* ffb) { ffb_controller = ffb; }

    // Initialize the hardware (encoder + motor PWM, motor off)
    void init();

    // Get/Set wheel position
    int32_t get_encoder_count();
    int16_t get_position();
    void set_target_position(int16_t position);

    // Position over the full physical travel, -1.0 (left) .. 1.0 (right).
    // Returns 0 (centre) until homing has completed.
    float get_position_zero_centered();
    float get_position_zero_centered_normalized();

    // Force feedback control
    void set_force(int8_t force); // -100 to 100 (percentage)
    void enable_motor(bool enable);
    bool is_motor_enabled() { return motor_enabled; }

    // Basic motor control
    void left();   // Turn motor to move wheel left (full power)
    void right();  // Turn motor to move wheel right (full power)
    void stop();   // Stop the motor
    void move(float force); // Proportional force (-1.0 left .. 1.0 right); ignored until homed

    // Homing functionality
    void home();               // Start the (asynchronous) homing procedure
    bool wait_for_homing(TickType_t timeout); // true once homing has finished (successfully or not)
    bool is_homed() const { return homed.load(); }
    bool move_to_center(uint32_t timeout_ms = 5000); // Proportional move to the centre
    void set_wheel_range(uint16_t new_range); // Set the wheel rotation range in degrees (clamped to 40..900)
    float get_wheel_range();

    // PID control parameters
    void set_pid_params(float p, float i, float d);

    // Position monitoring / FFB loop
    void start_monitoring();
    void stop_monitoring();
};

#endif // WHEEL_CONTROLLER_H
