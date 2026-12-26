#include "driver/gpio.h"
#include "wheel_controller.h"
#include "ffbController.h"
#include <cmath>
#include <algorithm>
#include "esp_log.h"

static const char *TAG = "wheel_ctrl";

// Constructor
WheelController::WheelController(FfbController* ffb)
    : homed(false),
    homing_done(nullptr),
    pcnt_unit(nullptr),
    current_position(WHEEL_CENTER_POS),
    target_position(WHEEL_CENTER_POS),
    ffb_controller(ffb),
    motor_enabled(false),
    motor_power(0),
    left_most(0),
    right_most(0),
    center(0),
    half_span(0),
    monitor_task_handle(nullptr),
    homing_task_handle(nullptr),
    range_lock(portMUX_INITIALIZER_UNLOCKED),
    wheel_range(WHEEL_RANGE),
    wheel_range_normalized(1.0f),
    p_gain(0.1f),
    i_gain(0.01f),
    d_gain(0.05f),
    integral_error(0),
    previous_error(0),
    deadzone(100),
    max_integral(1000)
{
}

// Destructor
WheelController::~WheelController() {
    // Make sure we clean up
    stop_monitoring();
    if (homing_task_handle != nullptr) {
        vTaskDelete(homing_task_handle);
        homing_task_handle = nullptr;
    }
    
    // Disable motor
    enable_motor(false);
    
    // Clean up PCNT unit if initialized
    if (pcnt_unit != nullptr) {
        pcnt_unit_stop(pcnt_unit);
        pcnt_unit_disable(pcnt_unit);
        pcnt_del_unit(pcnt_unit);
    }
}

// Initialize hardware
void WheelController::init() {
    ESP_LOGI(TAG, "Initializing wheel controller");
    if (homing_done == nullptr) {
        homing_done = xSemaphoreCreateBinary();
    }
    setup_encoder();
    setup_motor();
}

// Set up encoder using ESP32's PCNT (Pulse Counter)
void WheelController::setup_encoder() {
    ESP_LOGI(TAG, "Setting up quadrature encoder on pins %d and %d", ENC_A, ENC_B);
    
    // Configure PCNT unit
    pcnt_unit_config_t unit_config = {
        .low_limit = WHEEL_MIN_POS,
        .high_limit = WHEEL_MAX_POS,
    };
    
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_config, &pcnt_unit));
    
    // Configure PCNT channels
    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = ENC_A,
        .level_gpio_num = ENC_B,
    };
    pcnt_channel_handle_t pcnt_chan_a = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_a_config, &pcnt_chan_a));
    
    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = ENC_B,
        .level_gpio_num = ENC_A,
    };
    pcnt_channel_handle_t pcnt_chan_b = NULL;
    ESP_ERROR_CHECK(pcnt_new_channel(pcnt_unit, &chan_b_config, &pcnt_chan_b));
    
    // Set up the channel edges and levels for proper quadrature decoding
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pcnt_chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(pcnt_chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    
    // Enable internal 3.3 V pull-ups on encoder pins (needed for diode level-shifting)
    ESP_ERROR_CHECK(gpio_set_pull_mode(static_cast<gpio_num_t>(ENC_A), GPIO_PULLUP_ONLY));
    ESP_ERROR_CHECK(gpio_set_pull_mode(static_cast<gpio_num_t>(ENC_B), GPIO_PULLUP_ONLY));

    // Enable and start the PCNT unit
    ESP_ERROR_CHECK(pcnt_unit_enable(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(pcnt_unit));
}

// Set up motor control pins with PWM
void WheelController::setup_motor() {
    ESP_LOGI(TAG, "Setting up motor control on pins %d and %d", MOT_A, MOT_B);
    
    // Configure LEDC for PWM control
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,  // 8-bit resolution (0-255)
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));
    
    // Configure LEDC channel for MOT_A
    ledc_channel_config_t ledc_channel_a = {
        .gpio_num = MOT_A,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = PWM_CHANNEL_A,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
        .flags = {}
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel_a));
    
    // Configure LEDC channel for MOT_B
    ledc_channel_config_t ledc_channel_b = {
        .gpio_num = MOT_B,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = PWM_CHANNEL_B,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
        .flags = {}
    };
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel_b));
    
    // Ensure motor is stopped
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
}

// Get the current encoder count (raw position)
int32_t WheelController::get_encoder_count() {
    int value = 0;
    pcnt_unit_get_count(pcnt_unit, &value);
    return value;
}

// Read current position from encoder
int16_t WheelController::get_position() {
    int raw_count = 0;
    pcnt_unit_get_count(pcnt_unit, &raw_count);
    current_position = static_cast<int16_t>(raw_count);
    return current_position;
}

// Position over the full physical travel, -1.0 (left end) .. 1.0 (right end).
// The sign of half_span absorbs the encoder polarity: left() drives towards
// left_most, whichever direction the encoder counts.
float WheelController::get_position_zero_centered() {
    if (!homed.load() || half_span == 0) {
        return 0.0f; // Not homed yet: report the centre
    }
    float position = ((float)get_encoder_count() - (float)center) / (float)half_span;
    return std::clamp(position, -1.0f, 1.0f);
}

// Same as get_position_zero_centered (range scaling is done by the users)
float WheelController::get_position_zero_centered_normalized() {
    return get_position_zero_centered();
}

// Set target position for position-based force feedback
void WheelController::set_target_position(int16_t position) {
    target_position = position;

    // PID control will be done in the monitor task
}

// Move motor left at full speed
void WheelController::left() {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, 255);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
}

// Move motor right at full speed
void WheelController::right() {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, 255);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
}

// Stop the motor
void WheelController::stop() {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
}

// Raw proportional motor output, -1.0 (left) .. 1.0 (right).
// A fixed PWM offset compensates the static friction of the motor/gears; the
// rest of the PWM range is mapped linearly so that full force (1.0) is
// reached exactly at 1.0 instead of saturating early.
void WheelController::drive(float force) {
    static const int kFrictionOffset = 50;   // Minimum PWM to overcome static friction
    static const float kDeadBand = 0.01f;    // |force| below this stops the motor

    if (!std::isfinite(force)) {
        force = 0.0f;
    }
    force = std::clamp(force, -1.0f, 1.0f);

    float magnitude = std::fabs(force);
    if (magnitude < kDeadBand) {
        stop();
        return;
    }

    int pwm = kFrictionOffset + (int)lroundf(magnitude * (255 - kFrictionOffset));
    pwm = std::min(pwm, 255);

    if (force > 0.0f) {
        // Move right
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, pwm);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
    } else {
        // Move left
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, pwm);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
    }
}

// Move with proportional force (-1.0 left .. 1.0 right). Silently ignored
// until homing has completed (this is called from the FFB loop).
void WheelController::move(float force) {
    if (!homed.load()) {
        return;
    }
    drive(force);
}

// Proportional move to the centre position found by homing.
// Returns false on timeout (the motor is stopped in every case).
bool WheelController::move_to_center(uint32_t timeout_ms) {
    if (half_span == 0) {
        ESP_LOGW(TAG, "Cannot move to center: Home not calibrated");
        return false;
    }

    static const float kP = 3.5f;           // power per unit of normalized error
    static const float kMinPower = 0.25f;   // overcome gearbox stiction near centre
    static const float kMaxPower = 0.75f;   // faster centring speed
    static const int kSettleSamples = 10;   // consecutive samples within tolerance
    static const TickType_t kPeriod = std::max<TickType_t>(1, pdMS_TO_TICKS(5));

    // Tolerance: 10 counts (as before) or 0.5 % of the half travel
    const float tolerance = std::max(10.0f / std::abs((float)half_span), 0.005f);
    const TickType_t start = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(timeout_ms);
    int settled = 0;

    ESP_LOGI(TAG, "Moving to center position: %ld", (long)center);

    while (true) {
        float error = ((float)get_encoder_count() - (float)center) / (float)half_span; // + = right of centre
        if (std::fabs(error) <= tolerance) {
            stop();
            if (++settled >= kSettleSamples) {
                break;
            }
        } else {
            settled = 0;
            float cmd = std::clamp(-kP * error, -kMaxPower, kMaxPower);
            if (std::fabs(cmd) < kMinPower) {
                cmd = (cmd >= 0.0f) ? kMinPower : -kMinPower;
            }
            drive(cmd);
        }

        if ((xTaskGetTickCount() - start) > timeout) {
            stop();
            ESP_LOGW(TAG, "Centering timed out at position %ld (center %ld)",
                     (long)get_encoder_count(), (long)center);
            return false;
        }
        vTaskDelay(kPeriod);
    }
    stop();

    ESP_LOGI(TAG, "Reached center position: %ld", (long)get_encoder_count());
    return true;
}

// Set motor force directly (-100 to 100 percentage)
void WheelController::set_force(int8_t force) {
    if (!motor_enabled) {
        return;
    }
    
    motor_power = force;
    set_motor_power(motor_power);
}

// Enable or disable the motor
void WheelController::enable_motor(bool enable) {
    motor_enabled = enable;
    
    if (!enable) {
        // Stop the motor
        set_motor_power(0);
    }
    
    ESP_LOGI(TAG, "Motor %s", enable ? "enabled" : "disabled");
}

// Internal method to apply motor power using PWM
void WheelController::set_motor_power(int8_t power) {
    // Clamp power value
    if (power > 100) power = 100;
    if (power < -100) power = -100;
    
    // Convert -100 to 100 range to 0-255 PWM duty
    uint8_t duty = std::abs(power) * 255 / 100;
    
    if (power > 0) {
        // Forward: MOT_A PWM, MOT_B 0
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
        
        ESP_LOGD(TAG, "Motor forward: power %d, duty %d", power, duty);
    } else if (power < 0) {
        // Reverse: MOT_A 0, MOT_B PWM
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
        
        ESP_LOGD(TAG, "Motor reverse: power %d, duty %d", power, duty);
    } else {
        // Stop: both outputs 0
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_A);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, PWM_CHANNEL_B);
        
        ESP_LOGD(TAG, "Motor stop");
    }
}

// Calculate force using PID control
int8_t WheelController::calculate_pid_force() {
    int16_t current = get_position();
    int16_t error = target_position - current;
    
    // Apply deadzone to reduce jitter when wheel is near target position
    if (std::abs(error) < deadzone) {
        integral_error = 0;
        previous_error = 0;
        return 0;
    }
    
    // Calculate integral and derivative terms
    integral_error += error;
    
    // Limit integral to prevent windup
    if (integral_error > max_integral) integral_error = max_integral;
    if (integral_error < -max_integral) integral_error = -max_integral;
    
    // Calculate derivative term (change in error)
    int16_t derivative = error - previous_error;
    previous_error = error;
    
    // Calculate PID output
    float output = (p_gain * error) + (i_gain * integral_error) + (d_gain * derivative);
    
    // Clamp output to valid range
    if (output > 100.0f) output = 100.0f;
    if (output < -100.0f) output = -100.0f;
    
    return static_cast<int8_t>(output);
}

// Set PID parameters
void WheelController::set_pid_params(float p, float i, float d) {
    p_gain = p;
    i_gain = i;
    d_gain = d;
    
    // Reset error terms when parameters change
    integral_error = 0;
    previous_error = 0;
    
    ESP_LOGI(TAG, "PID parameters updated: P=%.2f, I=%.2f, D=%.2f", p, i, d);
}

// Set the wheel rotation range in degrees (EXT_CMD 0x81 / 0x02 / 0x03).
// The protocol clips the range to 40..900 (protocol.pdf 3.3.9).
void WheelController::set_wheel_range(uint16_t new_range) {
    uint16_t clipped = std::clamp<uint16_t>(new_range, WHEEL_RANGE_MIN, WHEEL_RANGE_MAX);
    float normalized = clipped / 900.0f;

    portENTER_CRITICAL(&range_lock);
    wheel_range = clipped;
    wheel_range_normalized = normalized;
    portEXIT_CRITICAL(&range_lock);

    if (ffb_controller != nullptr) {
        ffb_controller->set_wheel_range_normalized(normalized);
    }
    ESP_LOGD(TAG, "Wheel range set to %u degrees", (unsigned)clipped);
}

float WheelController::get_wheel_range() {
    portENTER_CRITICAL(&range_lock);
    float range = wheel_range;
    portEXIT_CRITICAL(&range_lock);
    return range;
}

// Start the (asynchronous) homing procedure. The FFB loop is started by the
// homing task once the travel has been calibrated; use wait_for_homing() to
// block until it has finished.
void WheelController::home() {
    if (homing_task_handle != nullptr) {
        ESP_LOGW(TAG, "Homing already running");
        return;
    }
    ESP_LOGI(TAG, "Starting homing procedure");

    // Start by disabling any existing monitoring
    stop_monitoring();
    homed.store(false);
    if (homing_done != nullptr) {
        xSemaphoreTake(homing_done, 0); // clear a stale completion
    }

    xTaskCreate(homing_task_func, "wheel_home", 4096, this, 5, &homing_task_handle);
}

bool WheelController::wait_for_homing(TickType_t timeout) {
    if (homing_done == nullptr) {
        return false;
    }
    if (xSemaphoreTake(homing_done, timeout) == pdTRUE) {
        xSemaphoreGive(homing_done); // keep it signalled for other waiters
        return true;
    }
    return false;
}

// Drive (at full power, as before) towards one end stop until the encoder
// stops changing. Gives up after kLimitTimeoutMs.
bool WheelController::find_limit(bool to_left, int32_t &limit) {
    static const uint32_t kLimitTimeoutMs = 15000;
    static const TickType_t kPoll = pdMS_TO_TICKS(100);

    if (to_left) {
        left();
    } else {
        right();
    }
    vTaskDelay(pdMS_TO_TICKS(1000)); // Give it initial time to start moving

    const TickType_t start = xTaskGetTickCount();
    int32_t last_count = get_encoder_count() + 1000;
    int unchanged_count = 0;

    // Keep checking position until it stops changing
    while (unchanged_count < 10) {
        int32_t current_count = get_encoder_count();
        if (std::abs(current_count - last_count) < 5) {
            unchanged_count++;
        } else {
            unchanged_count = 0;
        }
        last_count = current_count;

        if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(kLimitTimeoutMs)) {
            stop();
            ESP_LOGE(TAG, "Homing: %s limit not found within %lu ms",
                     to_left ? "left" : "right", (unsigned long)kLimitTimeoutMs);
            return false;
        }
        vTaskDelay(kPoll);
    }
    stop();
    limit = get_encoder_count();
    return true;
}

// Static task function for homing process
void WheelController::homing_task_func(void* pvParameters) {
    static const int32_t kMinTravelCounts = 200; // sanity check for a stalled motor / missing encoder
    WheelController* self = static_cast<WheelController*>(pvParameters);

    ESP_LOGI(TAG, "Homing task started");

    // Reset the limits
    self->left_most = 0;
    self->right_most = 0;
    self->center = 0;
    self->half_span = 0;

    bool ok = true;
    int32_t left_limit = 0, right_limit = 0;

    ESP_LOGI(TAG, "Moving to left limit");
    ok = self->find_limit(true, left_limit);
    if (ok) {
        ESP_LOGI(TAG, "Left limit found at position: %ld", (long)left_limit);
        ESP_LOGI(TAG, "Moving to right limit");
        ok = self->find_limit(false, right_limit);
    }
    self->stop();

    if (ok) {
        ESP_LOGI(TAG, "Right limit found at position: %ld", (long)right_limit);
        if (std::abs(right_limit - left_limit) < kMinTravelCounts) {
            ESP_LOGE(TAG, "Homing failed: travel too small (%ld counts)", (long)(right_limit - left_limit));
            ok = false;
        }
    }

    if (ok) {
        self->left_most = left_limit;
        self->right_most = right_limit;
        self->center = (left_limit + right_limit) / 2;
        self->half_span = (right_limit - left_limit) / 2;

        ESP_LOGI(TAG, "Homing complete: left=%ld, right=%ld, center=%ld, half span=%ld",
                 (long)self->left_most, (long)self->right_most, (long)self->center, (long)self->half_span);

        // Move to the center position (a timeout is not fatal, the
        // calibration is still valid)
        self->move_to_center();

        // Enable force feedback
        self->homed.store(true);
        self->start_monitoring();
    } else {
        ESP_LOGE(TAG, "Homing failed, force feedback stays disabled");
    }

    if (self->homing_done != nullptr) {
        xSemaphoreGive(self->homing_done);
    }
    self->homing_task_handle = nullptr;
    vTaskDelete(NULL);
}

// Start the position monitoring task
void WheelController::start_monitoring() {
    if (monitor_task_handle != nullptr) {
        ESP_LOGW(TAG, "Monitor task already running");
        return;
    }

    ESP_LOGI(TAG, "Starting position monitor task");
    xTaskCreate(monitor_task_func, "wheel_mon", 4096, this, 6, &monitor_task_handle);
}

// Stop the position monitoring task
void WheelController::stop_monitoring() {
    if (monitor_task_handle == nullptr) {
        return;
    }

    ESP_LOGI(TAG, "Stopping position monitor task");
    vTaskDelete(monitor_task_handle);
    monitor_task_handle = nullptr;
    stop();
}

// FFB loop: evaluate the effects and drive the motor every FFB_MAIN_LOOP_MS.
// No logging in here.
void WheelController::monitor_task_func(void* pvParameters) {
    WheelController* self = static_cast<WheelController*>(pvParameters);
    const TickType_t period = std::max<TickType_t>(1, pdMS_TO_TICKS(FFB_MAIN_LOOP_MS));
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "Position monitor task started");

    while (true) {
        float force = 0.0f;
        if (self->ffb_controller != nullptr && self->homed.load()) {
            // Position over the full travel, -1.0 (left) .. 1.0 (right)
            float wheel_pos = self->get_position_zero_centered_normalized();
            // Positive FFB force pushes towards the left (0) end of the axis
            force = self->ffb_controller->update(wheel_pos);
        }
        self->move(-force);

        vTaskDelayUntil(&last_wake, period);
    }
}
