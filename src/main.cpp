#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "tinyusb.h"
#include "class/hid/hid_device.h"
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <algorithm> // For std::min, std::max, std::clamp
#include <atomic>
#include "wheel_controller.h"  // Include the wheel controller header
#include "ffbTypes.h"
#include "ffbController.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "leds.h"  // Include our new LED controller header
#include "buttons.h" // Include our Button controller header
#include "shared_pins.h" // Include shared pins header
#include "esp_adc/adc_oneshot.h"

#ifndef CFG_TUSB_MCU
#error CFG_TUSB_MCU must be defined
#endif

#ifndef CFG_TUD_ENABLED
#error CFG_TUD_ENABLED must be defined
#endif

#if CONFIG_TINYUSB_HID_COUNT == 0
#error CONFIG_TINYUSB_HID_COUNT must be more than zero
#endif

static const char *TAG = "g27_wheel";

// Device constants
#define DEV_VID (0x046d)
#define DEV_PID_G27 (0xc29b)
// protocol.pdf Appendix A.1 / Table 94: a G27 is identified by
// (bcdDevice & 0xfff0) == 0x1230, also while in a compatibility mode.
#define DEV_BCD_DEVICE (0x1238)
#define DEV_PRODUCT_NAME "G27 Racing Wheel"
#define DEV_MANUFACTURER_NAME "Logitech, Inc."
#define DEV_REPORT_ID (0)

// Input report task period. The endpoints use bInterval = 2 (500 Hz).
#define REPORT_PERIOD_MS 2

// G27 Wheel report structure (native mode, 11 bytes)
typedef struct __attribute__((packed)) {
    uint8_t buttons_0;              // hat switch (4 bits) + 4 buttons
    uint8_t buttons_1;              // 8 buttons
    uint8_t buttons_2;              // 8 buttons
    uint8_t axis_wheel_lsb6_and_btns2; // bits 0-1: buttons 21-22, bits 2-7: wheel X[5:0]
    uint8_t axis_wheel_msb;         // wheel X[13:6]
    uint8_t axis_throttle;           // 8 bits (throttle)
    uint8_t axis_brake;              // 8 bits (brake)
    uint8_t axis_clutch;             // 8 bits (clutch)
    uint8_t shifter_x;              // Shifter X position (raw, 8 bit)
    uint8_t shifter_y;              // Shifter Y position (raw, 8 bit)
    uint8_t misc;                   // bit 0: Button 23 (reverse), bits 1-7 vendor defined
} g27_wheel_report_t;

#define DEV_REPORT_SIZE (sizeof(g27_wheel_report_t))
static_assert(sizeof(g27_wheel_report_t) == 11, "G27 input report must be 11 bytes");

// Last published report (returned on GET_REPORT); built in a local struct by
// the report task and copied in under the lock.
static g27_wheel_report_t wheel_report;
static portMUX_TYPE wheel_report_lock = portMUX_INITIALIZER_UNLOCKED;

// HID descriptor for G27 Racing Wheel
static const uint8_t hid_report_descriptor[] = {
    0x05, 0x01,        // Usage Page (Generic Desktop)
    0x09, 0x04,        // Usage (Joystick)
    0xA1, 0x01,        // Collection (Application)
    0x15, 0x00,        //   Logical minimum (0)
    0x25, 0x07,        //   Logical maximum (7)
    0x35, 0x00,        //   Physical minimum (0)
    0x46, 0x3B, 0x01,  //   Physical maximum (315)
    0x65, 0x14,        //   Unit (20)
    0x09, 0x39,        //   Usage (Hat switch)
    0x75, 0x04,        //   Report size (4)
    0x95, 0x01,        //   Report count (1)
    0x81, 0x42,        //   Item
    0x65, 0x00,        //   Unit (0)
    0x25, 0x01,        //   Logical maximum (1)
    0x45, 0x01,        //   Physical maximum (1)
    0x05, 0x09,        //   Usage Page (Button)
    0x19, 0x01,        //   Usage Minimum (Button 1)
    0x29, 0x16,        //   Usage Maximum (Button 22)
    0x75, 0x01,        //   Report size (1)
    0x95, 0x16,        //   Report count (22)
    0x81, 0x02,        //   Item
    0x26, 0xFF, 0x3F,  //   Logical maximum (16383)
    0x46, 0xFF, 0x3F,  //   Physical maximum (16383)
    0x75, 0x0E,        //   Report size (14)
    0x95, 0x01,        //   Report count (1)
    0x05, 0x01,        //   Usage Page (Generic Desktop)
    0x09, 0x30,        //   Usage (X)
    0x81, 0x02,        //   Item
    0x26, 0xFF, 0x00,  //   Logical maximum (255)
    0x46, 0xFF, 0x00,  //   Physical maximum (255)
    0x75, 0x08,        //   Report size (8)
    0x95, 0x03,        //   Report count (3)
    0x09, 0x32,        //   Usage (Z)
    0x09, 0x35,        //   Usage (Rz)
    0x09, 0x31,        //   Usage (Y)
    0x81, 0x02,        //   Item
    0x06, 0x00, 0xFF,  //   Usage Page (Vendor-defined)
    0x09, 0x01,        //   Usage (Vendor-defined {ff00:1))
    0x95, 0x02,        //   Report count (2)
    0x81, 0x02,        //   Item
    0x95, 0x01,        //   Report count (1)
    0x75, 0x01,        //   Report size (1)
    0x25, 0x01,        //   Logical maximum (1)
    0x45, 0x01,        //   Physical maximum (1)
    0x05, 0x09,        //   Usage Page (Button)
    0x09, 0x17,        //   Usage (Button 23)
    0x81, 0x02,        //   Item
    0x06, 0x00, 0xFF,  //   Usage Page (Vendor-defined)
    0x09, 0x01,        //   Usage (Vendor-defined {ff00:1))
    0x95, 0x07,        //   Report count (7)
    0x81, 0x02,        //   Item
    0x26, 0xFF, 0x00,  //   Logical maximum (255)
    0x46, 0xFF, 0x00,  //   Physical maximum (255)
    0x06, 0x00, 0xFF,  //   Usage Page (Vendor-defined)
    0x09, 0x02,        //   Usage (Vendor-defined {ff00:2))
    0x95, 0x07,        //   Report count (7)
    0x75, 0x08,        //   Report size (8)
    0x91, 0x02,        //   Item
    // Feature report (144 bytes) as on the real device. Note: it is larger
    // than CFG_TUD_HID_EP_BUFSIZE (64), so feature GET/SET requests stall.
    0x95, 0x90,        //   Report count (144)
    0x09, 0x03,        //   Usage (Vendor-defined {ff00:3))
    0xB1, 0x02,        //   Item
    0xC0,              // End Collection
};

// USB descriptor configuration
#define EPNUM_HID_IN    0x81  // Endpoint for HID IN (device to host)
#define EPNUM_HID_OUT   0x01  // Endpoint for HID OUT (host to device)

enum {
    ITF_NUM_HID,
    ITF_NUM_TOTAL
};

// Configuration descriptor - modified to match captured USB traffic
static const uint8_t desc_configuration[] = {
    // Config number, interface count, string index, total length, attribute, power in mA
    // bmAttributes = 0x80: bus-powered, no remote wakeup. (Self-powered would
    // be 0xC0 and requires VBUS monitoring, see tinyusb_config_t.)
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, TUD_CONFIG_DESC_LEN + TUD_HID_INOUT_DESC_LEN, 0x80, 98),

    // Custom HID Interface descriptor with proper bcdHID value
    // Interface descriptor
    9, TUSB_DESC_INTERFACE, ITF_NUM_HID, 0, 2, TUSB_CLASS_HID, 0, HID_ITF_PROTOCOL_NONE, 0,
    // HID descriptor with bcdHID = 0x0111 (version 1.11)
    9, HID_DESC_TYPE_HID, 0x11, 0x01, 0, 1, HID_DESC_TYPE_REPORT, U16_TO_U8S_LE(sizeof(hid_report_descriptor)),
    // Endpoint In
    7, TUSB_DESC_ENDPOINT, EPNUM_HID_IN, TUSB_XFER_INTERRUPT, U16_TO_U8S_LE(16), 2,
    // Endpoint Out
    7, TUSB_DESC_ENDPOINT, EPNUM_HID_OUT, TUSB_XFER_INTERRUPT, U16_TO_U8S_LE(16), 2
};

// String descriptors
static const char langid_english[] = {0x09, 0x04};
static const char *string_desc_arr[] = {
    langid_english,              // 0: Language ID (English)
    DEV_MANUFACTURER_NAME,       // 1: Manufacturer
    DEV_PRODUCT_NAME,            // 2: Product
    "G27-ESP32S3"                // 3: Serial number
};

// USB Device Descriptor. Not const: idProduct is changed when the host
// switches the identity (mode) of the wheel. esp_tinyusb keeps a pointer to
// this struct and returns it for every GET_DESCRIPTOR(Device).
static tusb_desc_device_t desc_device = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,         // USB 2.0 (full speed)
    .bDeviceClass = 0x00,     // Class defined at interface level
    .bDeviceSubClass = 0x00,
    .bDeviceProtocol = 0x00,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = DEV_VID,      // Logitech VID
    .idProduct = DEV_PID_G27, // G27 PID (native mode)
    .bcdDevice = DEV_BCD_DEVICE,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1
};

// First create the FFB controller
FfbController ffb_controller;

// Then create the wheel controller with a reference to the FFB controller
WheelController wheel_controller(&ffb_controller);

// Global instance of our LED controller
LedController led_controller;

// Button controllers for main buttons and shifter buttons
ButtonController button_controller;
// Use SHIFTER_BUTTONS_CLK_PIN as a clock (true for last parameter)
ButtonController shifter_button_controller(SHIFTER_BUTTONS_PL_PIN, SHIFTER_BUTTONS_CLK_PIN, SHIFTER_BUTTONS_Q7_PIN, SHIFTER_NUM_BUTTONS, true);

// ---------------------------------------------------------------------------
// Analog inputs
//
// WARNING (review finding H6, please verify): the G27 pedal pots are fed with
// 5 V on the original hardware, and the wheel connector VCC feeds the
// 74HC165/595. ESP32-S3 pins are NOT 5 V tolerant. Make sure the pots / shift
// registers are powered from 3.3 V or the signals are divided down.
//
// WARNING (review finding H5): SHIFTER_Y (GPIO10) is also used as the wheel
// button CLK_INH output, see buttons.h. Pin assignments intentionally left
// unchanged until the schematic is checked.
// ---------------------------------------------------------------------------
#define PEDAL_THROTTLE_CHANNEL ADC_CHANNEL_3 // GPIO4 = ADC1 channel 3
#define PEDAL_BRAKE_CHANNEL    ADC_CHANNEL_4 // GPIO5 = ADC1 channel 4
#define PEDAL_CLUTCH_CHANNEL   ADC_CHANNEL_5 // GPIO6 = ADC1 channel 5
#define SHIFTER_X_CHANNEL      ADC_CHANNEL_8 // GPIO9 = ADC1 channel 8
#define SHIFTER_Y_CHANNEL      ADC_CHANNEL_9 // GPIO10 = ADC1 channel 9

// ADC attenuation (0..~3.1 V full scale, same as the former ADC_ATTEN_DB_11)
#define ADC_ATTEN ADC_ATTEN_DB_12

static adc_oneshot_unit_handle_t adc1_handle = nullptr;

static int adc_read(adc_channel_t channel) {
    int raw = 0;
    if (adc1_handle == nullptr || adc_oneshot_read(adc1_handle, channel, &raw) != ESP_OK) {
        return 0;
    }
    return raw;
}

// Pedal smoothing filter
#define PEDAL_FILTER_SAMPLES 4
static int throttle_values[PEDAL_FILTER_SAMPLES] = {0};
static int brake_values[PEDAL_FILTER_SAMPLES] = {0};
static int clutch_values[PEDAL_FILTER_SAMPLES] = {0};
static int pedal_sample_index = 0;

// Simple moving average filter for pedal values
static int pedal_filter(int new_value, int* filter_array) {
    filter_array[pedal_sample_index] = new_value;

    // Calculate average
    int sum = 0;
    for (int i = 0; i < PEDAL_FILTER_SAMPLES; i++) {
        sum += filter_array[i];
    }
    return sum / PEDAL_FILTER_SAMPLES;
}

static uint8_t to_axis_byte(float value) {
    return (uint8_t)std::clamp(value, 0.0f, 255.0f);
}

// ---------------------------------------------------------------------------
// Identity / mode switching (protocol.pdf 3.3.1, 3.3.4 - 3.3.7, Appendix A.1)
// ---------------------------------------------------------------------------
enum WheelMode : uint8_t {
    MODE_DF_EX = 0,
    MODE_DFP = 1,
    MODE_G25 = 2,
    MODE_DFGT = 3,
    MODE_G27 = 4,
    MODE_COUNT
};

static const uint16_t mode_pids[MODE_COUNT] = {
    0xc294, // Driving Force EX
    0xc298, // Driving Force Pro
    0xc299, // G25
    0xc29a, // Driving Force GT
    0xc29b, // G27 (native, power-up default)
};

// Note on compatibility modes: only the USB identity (idProduct) changes.
// bcdDevice stays 0x1238 so hosts can still identify the wheel as a G27 in
// compatibility mode (Table 94), and the input/output report layout stays the
// G27 native one. That layout is fully described by our HID report
// descriptor, so generic HID hosts keep working; the exact DF-EX/DFP/G25/DFGT
// report formats are not reproduced because they could not be verified
// against real captures.

enum ModeRequestKind : uint8_t {
    MODE_REQ_SET_MODE,
    MODE_REQ_SET_REVERT,
};

typedef struct {
    ModeRequestKind kind;
    uint8_t mode;
    bool detach;
    uint8_t revert;
} mode_request_t;

static QueueHandle_t mode_queue = nullptr;
static std::atomic<uint8_t> current_mode{MODE_G27};
static std::atomic<bool> usb_detached{false};   // true while we are soft-disconnected
static uint8_t revert_identity = 1;             // EXT_CMD 0x0a flag, persisted in NVS (default 1)

#define NVS_NAMESPACE "g27"
#define NVS_KEY_REVERT "revert_id"
#define MODE_DETACH_TIME_MS 200

static void request_mode_change(uint8_t mode, bool detach) {
    if (mode_queue == nullptr || mode >= MODE_COUNT) {
        return;
    }
    mode_request_t req = {MODE_REQ_SET_MODE, mode, detach, 0};
    xQueueSend(mode_queue, &req, 0);
}

static void request_revert_identity(uint8_t revert) {
    if (mode_queue == nullptr) {
        return;
    }
    mode_request_t req = {MODE_REQ_SET_REVERT, 0, false, revert};
    xQueueSend(mode_queue, &req, 0);
}

static void load_revert_identity() {
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return; // nothing stored yet: keep the default (1)
    }
    uint8_t value = 1;
    if (nvs_get_u8(handle, NVS_KEY_REVERT, &value) == ESP_OK) {
        revert_identity = value ? 1 : 0;
    }
    nvs_close(handle);
}

static void store_revert_identity(uint8_t value) {
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_u8(handle, NVS_KEY_REVERT, value);
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to store revert identity flag: %s", esp_err_to_name(err));
    }
}

static void apply_mode_descriptor(uint8_t mode) {
    desc_device.idProduct = mode_pids[mode];
    current_mode.store(mode);
}

// Runs in the mode task (never in a TinyUSB callback).
static void switch_mode(uint8_t mode, bool detach, bool &suppress_revert) {
    ESP_LOGI(TAG, "Switching identity to PID 0x%04x (%s USB detach)",
             mode_pids[mode], detach ? "with" : "without");

    // The next USB reset belongs to this switch and must not revert it.
    suppress_revert = true;

    if (!detach) {
        // The new identity is presented at the next enumeration.
        apply_mode_descriptor(mode);
        return;
    }

    usb_detached.store(true);
    ffb_controller.reset();
    led_controller.set_rpm_pattern(0);
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(MODE_DETACH_TIME_MS));
    apply_mode_descriptor(mode);
    tud_connect();
    usb_detached.store(false);
}

static void mode_task(void *pvParameters) {
    (void)pvParameters;
    const TickType_t poll = std::max<TickType_t>(1, pdMS_TO_TICKS(5));
    bool was_mounted = tud_mounted();
    bool suppress_revert = false;

    while (true) {
        mode_request_t req;
        if (xQueueReceive(mode_queue, &req, poll) == pdTRUE) {
            switch (req.kind) {
                case MODE_REQ_SET_REVERT:
                    if (req.revert != revert_identity) {
                        revert_identity = req.revert;
                        store_revert_identity(revert_identity);
                    }
                    ESP_LOGI(TAG, "Revert identity on USB reset: %u", revert_identity);
                    break;
                case MODE_REQ_SET_MODE:
                    if (req.mode != current_mode.load()) {
                        switch_mode(req.mode, req.detach, suppress_revert);
                        was_mounted = tud_mounted();
                    }
                    break;
            }
        }

        // Detect USB resets / re-enumerations: tud_mounted() drops when the
        // bus is reset and comes back when the host configures the device.
        bool mounted = tud_mounted();
        if (was_mounted && !mounted && !usb_detached.load()) {
            // Host went away or reset the bus: stop all forces.
            ffb_controller.reset();
            if (suppress_revert) {
                // Re-enumeration caused by our own identity switch.
            } else if (revert_identity && current_mode.load() != MODE_G27) {
                // Revert to the power-up identity (native G27).
                switch_mode(MODE_G27, true, suppress_revert);
                mounted = tud_mounted();
            }
        }
        if (!was_mounted && mounted) {
            suppress_revert = false;
        }
        was_mounted = mounted;
    }
}

// ---------------------------------------------------------------------------
// Input report task
// ---------------------------------------------------------------------------
void g27_wheel_task(void *pvParameters)
{
    const TickType_t period = std::max<TickType_t>(1, pdMS_TO_TICKS(REPORT_PERIOD_MS));
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t counter = 0;

    while (1) {
        g27_wheel_report_t report;
        memset(&report, 0, sizeof(report));

        // Wheel position over the selected range (-1.0 .. 1.0). Reports the
        // centre until homing has completed.
        float wheel_range = std::clamp(wheel_controller.get_wheel_range(), (float)WHEEL_RANGE_MIN, (float)WHEEL_RANGE_MAX);
        float position = wheel_controller.get_position_zero_centered() * (900.0f / wheel_range);
        position = std::clamp(position, -1.0f, 1.0f);
        // 14 bit axis, 0..0x3FFF, centre 0x2000: X[5:0] in bits 2-7 of byte 3,
        // X[13:6] in byte 4 (bits 0-1 of byte 3 are buttons 21-22).
        uint16_t wheel_pos = (uint16_t)lroundf((position + 1.0f) * 0.5f * 0x3FFF);
        report.axis_wheel_lsb6_and_btns2 = (uint8_t)((wheel_pos & 0x3F) << 2);
        report.axis_wheel_msb = (uint8_t)(wheel_pos >> 6);

        // Read pedal values from ADC inputs
        int throttle_adc = adc_read(PEDAL_THROTTLE_CHANNEL);
        int brake_adc = adc_read(PEDAL_BRAKE_CHANNEL);
        int clutch_adc = adc_read(PEDAL_CLUTCH_CHANNEL);
        int shifter_x_adc = adc_read(SHIFTER_X_CHANNEL);
        int shifter_y_adc = adc_read(SHIFTER_Y_CHANNEL);
        // Apply smoothing filter
        throttle_adc = pedal_filter(throttle_adc, throttle_values);
        brake_adc = pedal_filter(brake_adc, brake_values);
        clutch_adc = pedal_filter(clutch_adc, clutch_values);

        // Update filter index for next sample
        pedal_sample_index = (pedal_sample_index + 1) % PEDAL_FILTER_SAMPLES;

        // Map calibrated 12-bit ADC ranges to 0..255 (255 = released, 0 = full press).
        // Calibrated from measured travel: throttle reached 93% (adc~240), brake & clutch 84% (adc~546).
        auto map_pedal = [](int adc, float adc_min, float adc_max) -> float {
            return 255.0f * (static_cast<float>(adc) - adc_min) / (adc_max - adc_min);
        };
        float throttle_val = map_pedal(throttle_adc, 270.0f, 3412.0f);
        float brake_val = map_pedal(brake_adc, 580.0f, 3412.0f);
        float clutch_val = map_pedal(clutch_adc, 580.0f, 3412.0f);

        report.axis_throttle = to_axis_byte(throttle_val);
        report.axis_brake = to_axis_byte(brake_val);
        report.axis_clutch = to_axis_byte(clutch_val);

        // Raw shifter position (bytes 8-9), 12 bit ADC -> 8 bit
        report.shifter_x = (uint8_t)(std::clamp(shifter_x_adc, 0, 4095) >> 4);
        report.shifter_y = (uint8_t)(std::clamp(shifter_y_adc, 0, 4095) >> 4);

        // Read button states from our button controllers
        uint16_t button_state = button_controller.get_all_buttons();
        uint16_t shifter_button_state = shifter_button_controller.get_all_buttons();

        // Map button states to the report structure
        // first 4 buttons are hat switch, so lets start from 5th button

        bool left_paddle = button_state & 1;
        bool right_paddle = button_state & 2;
        bool right_button_top = button_state & 4;
        bool right_button_center = button_state & 8;
        bool right_button_bottom = button_state & 16;
        bool left_button_top = button_state & 32;
        bool left_button_center = button_state & 64;
        bool left_button_bottom = button_state & 128;

        // Shifter buttons
        bool pov_up = shifter_button_state & 1;
        bool pov_down = shifter_button_state & 2;
        bool pov_left = shifter_button_state & 4;
        bool pov_right = shifter_button_state & 8;

        bool button_down = shifter_button_state & 16;
        bool button_left = shifter_button_state & 32;
        bool button_right = shifter_button_state & 64;
        bool button_up = shifter_button_state & 128;

        bool first_red_button = shifter_button_state & 256;
        bool second_red_button = shifter_button_state & 1024;
        bool third_red_button = shifter_button_state & 2048;
        bool fourth_red_button = shifter_button_state & 512;

        bool shifter_down = shifter_button_state & 16384;

        // D-Pad/Hat switch encoding
        uint8_t hat_switch;
        if (!pov_up && !pov_down && !pov_left && !pov_right) {
            hat_switch = 8; // Released/centered
        } else if (pov_up && !pov_down && !pov_left && !pov_right) {
            hat_switch = 0; // North
        } else if (pov_up && !pov_down && !pov_left && pov_right) {
            hat_switch = 1; // Northeast
        } else if (!pov_up && !pov_down && !pov_left && pov_right) {
            hat_switch = 2; // East
        } else if (!pov_up && pov_down && !pov_left && pov_right) {
            hat_switch = 3; // Southeast
        } else if (!pov_up && pov_down && !pov_left && !pov_right) {
            hat_switch = 4; // South
        } else if (!pov_up && pov_down && pov_left && !pov_right) {
            hat_switch = 5; // Southwest
        } else if (!pov_up && !pov_down && pov_left && !pov_right) {
            hat_switch = 6; // West
        } else if (pov_up && !pov_down && pov_left && !pov_right) {
            hat_switch = 7; // Northwest
        } else {
            hat_switch = 8; // Default to released for any other combination
        }


        int neutral_x = 2700;
        int neutral_y = 2700;

        int shifter_x = shifter_x_adc - neutral_x;
        int shifter_y = shifter_y_adc - neutral_y;

        shifter_x = std::clamp(shifter_x, -1000, 1000);

        shifter_y = std::clamp(shifter_y, -1000, 1000);

        // Define thresholds for more precise detection
        const int X_THRESHOLD = 400;  // Threshold for left/right detection
        const int Y_THRESHOLD = 400;  // Threshold for up/down detection
        const int NEUTRAL_ZONE = 200; // Smaller threshold for detecting neutral position

        // Shifter layout for standard H-pattern:
        //
        //    Y-
        //    ^
        //    |
        // 2     1
        // |     |
        // 4-----3---> X-
        // |     |
        // 6/R   5
        // |
        // R (with push down)
        //
        // Check if shifter is in neutral zone
        bool in_neutral_x = abs(shifter_x) < NEUTRAL_ZONE;
        bool in_neutral_y = abs(shifter_y) < NEUTRAL_ZONE;
        bool in_neutral = in_neutral_x && in_neutral_y;

        // Top row (gears 1-2)
        bool gear1 = !in_neutral && shifter_y < -Y_THRESHOLD && shifter_x > X_THRESHOLD;   // Top-right
        bool gear2 = !in_neutral && shifter_y < -Y_THRESHOLD && shifter_x < -X_THRESHOLD;  // Top-left

        // Middle row (gears 3-4)
        bool gear3 = !in_neutral && abs(shifter_y) <= Y_THRESHOLD && shifter_x > X_THRESHOLD;   // Middle-right
        const int GEAR4_X_THRESHOLD = 750; // Extra margin from neutral for 4th gear
        bool gear4 = !in_neutral && abs(shifter_y) <= Y_THRESHOLD && shifter_x < -GEAR4_X_THRESHOLD;  // Middle-left

        // Bottom row (gears 5-6)
        bool gear5 = !in_neutral && shifter_y > Y_THRESHOLD && shifter_x > X_THRESHOLD;   // Bottom-right without push down
        bool gear6 = !in_neutral && shifter_y > Y_THRESHOLD && shifter_x < -X_THRESHOLD && !shifter_down;  // Bottom-left without push down

        // Reverse (bottom-left with shifter pushed down)
        bool reverse = !in_neutral && shifter_down && shifter_y > Y_THRESHOLD && shifter_x < -X_THRESHOLD;

        // No need to check for conflicts since gear6 and reverse are in the same position
        // but explicitly differentiated by the shifter_down state

        // Debugging output for shifter positions (debug level, ~1 s)
        if (counter % 500 == 0) {
            ESP_LOGD(TAG, "Shifter: X=%d, Y=%d, Down=%d | Neutral=%d | Gears: 1=%d, 2=%d, 3=%d, 4=%d, 5=%d, 6=%d, R=%d, Buttons: %d",
                     shifter_x, shifter_y, shifter_down, in_neutral,
                     gear1, gear2, gear3, gear4, gear5, gear6, reverse, shifter_button_state);
        }

        // nice reference: https://gimx.fr/wiki/index.php?title=G27_PS3
        report.buttons_0 = (hat_switch & 0x0F)  // Hat switch value in bits 0-3
                               | (button_down << 4)   // button 18 (shifter)
                               | (button_left << 5)   // button 19 shifter
                               | (button_right << 6)  // button 16 (shifter)
                               | (button_up << 7);    // button 17 (shifter)

        report.buttons_1 = right_paddle
                               | (left_paddle << 1)
                               | (right_button_top << 2) // Button 7 (wheel)
                               | (left_button_top << 3) // Button 8 (wheel)
                               | (second_red_button << 4) // Button 3 (shifter)
                               | (first_red_button << 7) // Button 2 (shifter)
                               | (third_red_button << 5) // Button 4 (shifter)
                               | (fourth_red_button << 6); // Button 1 (shifter)
        report.buttons_2 = 0
                               | (gear1 << 0)
                               | (gear2 << 1)
                               | (gear3 << 2)
                               | (gear4 << 3)
                               | (gear5 << 4)
                               | (gear6 << 5)
                               | (right_button_center << 6) // Button 20 (wheel)
                               | (right_button_bottom << 7); // Button 22 (wheel)

        report.axis_wheel_lsb6_and_btns2 |= (left_button_center << 0)
          | (left_button_bottom << 1);

        // Byte 10: bit 0 is Button 23 in the report descriptor = gear R.
        // Stick pushed down goes to vendor bit 6 (was swapped before).
        report.misc = 0b10011100
                         | (reverse << 0)
                         | (shifter_down << 6);

        // Publish for GET_REPORT
        portENTER_CRITICAL(&wheel_report_lock);
        wheel_report = report;
        portEXIT_CRITICAL(&wheel_report_lock);

        // Send the report if USB is ready
        if (!usb_detached.load() && tud_hid_ready()) {
            tud_hid_report(DEV_REPORT_ID, &report, sizeof(report));
        }

        counter++;
        vTaskDelayUntil(&last_wake, period);
    }
}

// HID callbacks required by TinyUSB
uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id,
                              hid_report_type_t report_type, uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    // If we get a GET_REPORT request, send the current wheel state
    if (report_type == HID_REPORT_TYPE_INPUT && reqlen >= sizeof(g27_wheel_report_t)) {
        g27_wheel_report_t snapshot;
        portENTER_CRITICAL(&wheel_report_lock);
        snapshot = wheel_report;
        portEXIT_CRITICAL(&wheel_report_lock);
        memcpy(buffer, &snapshot, sizeof(snapshot));
        return sizeof(snapshot);
    }

    return 0;
}

// Default spring X is selected by F0/F1 (section 3.1.5/3.1.13); spring Y
// (F2/F3) does not exist on a wheel. F = 0000 is accepted as "X" as well.
static bool selects_spring_x(uint8_t force_mask) {
    return force_mask == 0 || (force_mask & 0x03) != 0;
}

static void process_extended_command(const uint8_t *buffer) {
    switch ((EnumExtendedCommand)buffer[1]) {
        case EnumExtendedCommand::CHANGE_MODE_TO_DRIVING_FORCE_PRO:
            request_mode_change(MODE_DFP, true);
            break;
        case EnumExtendedCommand::CHANGE_WHEEL_RANGE_TO_200_DEGREES:
            wheel_controller.set_wheel_range(200);
            break;
        case EnumExtendedCommand::CHANGE_WHEEL_RANGE_TO_900_DEGREES:
            wheel_controller.set_wheel_range(900);
            break;
        case EnumExtendedCommand::CHANGE_DEVICE_MODE:
            // f8 09 DEVICE DETACH (Tables 56/57)
            if (buffer[2] < MODE_COUNT) {
                request_mode_change(buffer[2], buffer[3] & 0x01);
            }
            break;
        case EnumExtendedCommand::REVERT_IDENTITY:
            // f8 0a REVERT (Tables 58/59)
            request_revert_identity(buffer[2] & 0x01);
            break;
        case EnumExtendedCommand::SWITCH_TO_G25_IDENTITY_WITH_USB_DETACH:
            request_mode_change(MODE_G25, true);
            break;
        case EnumExtendedCommand::SWITCH_TO_G25_IDENTITY_WITHOUT_USB_DETACH:
            request_mode_change(MODE_G25, false);
            break;
        case EnumExtendedCommand::SET_RPM_LEDS:
            led_controller.set_rpm_pattern(buffer[2] & 0x1F);
            break;
        case EnumExtendedCommand::WHEEL_RANGE_CHANGE:
            // RANGE7..0 in byte 2, RANGE15..8 in byte 3; clipped to 40..900
            wheel_controller.set_wheel_range((uint16_t)(buffer[2] | (buffer[3] << 8)));
            break;
        default:
            ESP_LOGD(TAG, "Unknown extended command: 0x%02x", buffer[1]);
            break;
    }
}

// Runs in the TinyUSB task: no blocking calls and no per-packet logging.
static void process_ffb_command(const uint8_t *buffer, uint16_t bufsize) {
    if (bufsize < FFB_OUTPUT_REPORT_SIZE) {
        return;
    }
    ffb_controller.notify_output_report();

    const uint8_t cmd = buffer[0] & 0x0F;
    const uint8_t force_mask = buffer[0] >> 4;
    const uint8_t force_type = buffer[1];
    const uint8_t *force_params = &buffer[2]; // bytes 2..6

    switch ((EnumFfbCmd)cmd) {
        case EnumFfbCmd::DOWNLOAD_FORCE:
            ffb_controller.download_force(force_mask, force_type, force_params);
            break;
        case EnumFfbCmd::DOWNLOAD_AND_PLAY_FORCE:
            ffb_controller.download_and_play_force(force_mask, force_type, force_params);
            break;
        case EnumFfbCmd::PLAY_FORCE:
            ffb_controller.play_force(force_mask);
            break;
        case EnumFfbCmd::STOP_FORCE:
            ffb_controller.stop_force(force_mask);
            break;
        case EnumFfbCmd::DEFAULT_SPRING_ON:
            if (selects_spring_x(force_mask)) {
                ffb_controller.set_default_spring_enabled(true);
            }
            break;
        case EnumFfbCmd::DEFAULT_SPRING_OFF:
            if (selects_spring_x(force_mask)) {
                ffb_controller.set_default_spring_enabled(false);
            }
            break;
        case EnumFfbCmd::NORMAL_MODE_OR_EXTENDED:
            if (force_mask == 0x0F) {
                process_extended_command(buffer);
            }
            // F = 0000: "restore normal mode" after raw mode. Raw mode is not
            // implemented, so the reports are always normal.
            break;
        case EnumFfbCmd::SET_LED:
            // Classic Set LED (section 3.1.8): LED allocation is device
            // specific; map LED0..LED4 onto the RPM LED pairs like EXT_CMD 0x12.
            led_controller.set_rpm_pattern(buffer[1] & 0x1F);
            break;
        case EnumFfbCmd::SET_WATCHDOG:
            ffb_controller.set_watchdog(buffer[1]);
            break;
        case EnumFfbCmd::RAW_MODE:
            // Not supported (device specific raw report format); ignored.
            break;
        case EnumFfbCmd::REFRESH_FORCE:
            ffb_controller.refresh_force(force_mask, force_type, force_params);
            break;
        case EnumFfbCmd::FIXED_TIME_LOOP:
            // The FFB loop always runs at a fixed FFB_MAIN_LOOP_MS period.
            break;
        case EnumFfbCmd::SET_DEFAULT_SPRING:
            // Table 19: byte 1 = 0, byte 2 = K1, byte 3 = K2, byte 4 = CLIP
            if (selects_spring_x(force_mask)) {
                ffb_controller.set_default_spring(buffer[2] & 0x07, buffer[3] & 0x07, buffer[4]);
            }
            break;
        case EnumFfbCmd::SET_DEAD_BAND:
            // The axis is always clipped at the ends of its travel.
            break;
        default:
            ESP_LOGD(TAG, "Unknown command: 0x%02x", buffer[0]);
            break;
    }
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id,
                          hid_report_type_t report_type, const uint8_t *buffer, uint16_t bufsize)
{
    (void)instance;
    (void)report_id;
    // Force feedback commands arrive either on the interrupt OUT endpoint
    // (report type INVALID) or as SET_REPORT(Output) on EP0 (section 3).
    if (report_type == HID_REPORT_TYPE_INVALID || report_type == HID_REPORT_TYPE_OUTPUT) {
        process_ffb_command(buffer, bufsize);
    }
    // Feature reports are not supported (see the report descriptor).
}

// Return the HID report descriptor
uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return hid_report_descriptor;
}

static void init_nvs() {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        if (nvs_flash_erase() == ESP_OK) {
            ret = nvs_flash_init();
        }
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "NVS init failed (%s), using defaults", esp_err_to_name(ret));
        return;
    }
    load_revert_identity();
}

static void init_adc() {
    adc_oneshot_unit_init_cfg_t unit_cfg = {};
    unit_cfg.unit_id = ADC_UNIT_1;
    unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    if (adc_oneshot_new_unit(&unit_cfg, &adc1_handle) != ESP_OK) {
        ESP_LOGE(TAG, "ADC init failed, pedals and shifter will read 0");
        adc1_handle = nullptr;
        return;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {};
    chan_cfg.atten = ADC_ATTEN;
    chan_cfg.bitwidth = ADC_BITWIDTH_12;
    const adc_channel_t channels[] = {
        PEDAL_THROTTLE_CHANNEL, PEDAL_BRAKE_CHANNEL, PEDAL_CLUTCH_CHANNEL,
        SHIFTER_X_CHANNEL, SHIFTER_Y_CHANNEL,
    };
    for (adc_channel_t channel : channels) {
        ESP_ERROR_CHECK_WITHOUT_ABORT(adc_oneshot_config_channel(adc1_handle, channel, &chan_cfg));
    }
}

// C++ implementation of app_main
extern "C" void cpp_app_main(void)
{
    ESP_LOGI(TAG, "G27 Racing Wheel Emulation Example");

    init_nvs();

    // Initialize shared pins first
    shared_pins_init();

    // Initialize the wheel controller (encoder + motor PWM, motor off).
    // Homing is started after USB so the host sees the device right away.
    wheel_controller.init();

    // Initialize controllers
    led_controller.init();
    button_controller.init();
    shifter_button_controller.init();

    // Initialize ADC for pedal inputs (after the buttons: see the GPIO10
    // note above, the order is kept as before)
    ESP_LOGI(TAG, "Initializing ADC for pedal inputs");
    init_adc();

    ESP_LOGW(TAG, "GPIO10 is both wheel button CLK_INH and shifter Y ADC input (review H5), check the schematic");
    ESP_LOGI(TAG, "Main buttons: PL=%d, CLK_INH=%d, Q7=%d", DEFAULT_BUTTONS_PL_PIN, DEFAULT_BUTTONS_CLK_INH_PIN, DEFAULT_BUTTONS_Q7_PIN);
    ESP_LOGI(TAG, "Shifter buttons: PL=%d, CLK=%d, Q7=%d", SHIFTER_BUTTONS_PL_PIN, SHIFTER_BUTTONS_CLK_PIN, SHIFTER_BUTTONS_Q7_PIN);

    // Mode switching requests from the USB callbacks are handled in a task
    mode_queue = xQueueCreate(4, sizeof(mode_request_t));
    apply_mode_descriptor(MODE_G27);

    // Initialize TinyUSB
    tinyusb_config_t tusb_cfg = {};
    tusb_cfg.device_descriptor = &desc_device;
    tusb_cfg.string_descriptor = string_desc_arr;
    tusb_cfg.string_descriptor_count = sizeof(string_desc_arr) / sizeof(string_desc_arr[0]);
    tusb_cfg.external_phy = false;
    tusb_cfg.configuration_descriptor = desc_configuration;

    ESP_ERROR_CHECK(tinyusb_driver_install(&tusb_cfg));
    ESP_LOGI(TAG, "TinyUSB initialized");

    xTaskCreate(mode_task, "usb_mode", 3072, NULL, 4, NULL);

    // Create task for wheel updates (reports the centre until homed)
    xTaskCreate(g27_wheel_task, "g27_task", 4096, NULL, 5, NULL);
    ESP_LOGI(TAG, "Wheel task started");

    // Start controller tasks
    led_controller.start_led_task();
    button_controller.start_button_task();

    // Add a small delay before starting the second button task
    vTaskDelay(pdMS_TO_TICKS(100));

    shifter_button_controller.start_button_task();

    // Calibrate the wheel travel. Runs in its own task; the FFB loop starts
    // when it has finished.
    ESP_LOGI(TAG, "Starting wheel homing procedure");
    wheel_controller.home();
}
