// led.h

#ifndef LEDS_H
#define LEDS_H

#include <atomic>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "shared_pins.h" // Include shared pins header

// connector pinout:

// 1 - vcc
// 2- PL (74hc165)
// 3- Latch Clock (HC595AG)
// 4- Shift Clock (HC595AG) - SHARED with buttons
// 5- A (DATA) (74hc165)
// 6- Q7
// 7- GND

// Define pins as gpio_num_t to avoid type conversion errors
// Using shared shift clock (defined in shared_pins.h)
#define LED_LATCH_CLOCK_PIN ((gpio_num_t)18)
#define LED_DATA_PIN ((gpio_num_t)16)

// Number of LEDs in our system
#define NUM_LEDS 10

// Different LED pattern modes
typedef enum {
    LED_MODE_OFF = 0,            // All LEDs off
    LED_MODE_SINGLE_SCAN = 1,    // Single LED scanning back and forth
    LED_MODE_KNIGHT_RIDER = 2,   // Knight Rider effect (3 LEDs moving)
    LED_MODE_BINARY_COUNT = 3,   // Binary counting pattern
    LED_MODE_STATIC = 4,         // Static pattern (set by external code)
    LED_MODE_MAX = 5             // Number of modes available
} led_mode_t;

// We'll handle buttons later
// #define BUTTONS_PL_PIN ((gpio_num_t)8)
// #define BUTTONS_Q7_PIN ((gpio_num_t)15)
// #define BUTTON_PIN ((gpio_num_t)20)

// This class deals with input/output to talk with g27 leds
// THE HC5595 drives the leds
class LedController {
private:
    static const char* TAG;
    bool initialized;
    std::atomic<uint16_t> led_state; // Bit i = LED i (16 outputs on the 595 chain)
    uint16_t shown_state;            // Last pattern shifted out (LED task only)
    TaskHandle_t led_task_handle;
    uint16_t pattern_counter;
    bool blink_mode;
    std::atomic<led_mode_t> current_mode;   // Current LED display mode
    
    static void led_task_func(void* pvParameters);
    void init_gpio();
    
    // Pattern generation functions
    void update_single_scan_pattern();
    void update_knight_rider_pattern();
    void update_binary_count_pattern();

public:
    LedController();
    ~LedController();
    
    void init();
    void set_led(uint8_t led_num, bool state);
    void set_all_leds(uint16_t led_pattern);
    void clear_all_leds();
    void update_leds(); // Manual update function
    void start_led_task();
    void stop_led_task();
    void set_blink_mode(bool enable);
    
    // Mode control
    void set_mode(led_mode_t mode);
    led_mode_t get_mode() const;
    void next_mode();  // Cycle to next mode

    // RPM LEDs as set by the host (EXT_CMD 0x12, protocol.pdf 3.3.8): each of
    // the 5 bits lights a pair of LEDs, mirrored from both ends (bit 0 = the
    // outermost pair). Switches to LED_MODE_STATIC. Safe to call from any task.
    void set_rpm_pattern(uint8_t pattern);
};

#endif // LEDS_H

