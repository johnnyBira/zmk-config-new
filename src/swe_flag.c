/*
 * Swedish flag on the per-key RGB of the splitkb Aurora Corne.
 *
 * Pieces:
 *  1. "zmk,swe-flag-strip": a pass-through LED strip that sits between ZMK's
 *     underglow code and the real WS2812 chain. When the flag is on it ignores
 *     whatever underglow wants to draw and writes the flag instead. That way
 *     underglow keeps running untouched (no saved settings are changed).
 *  2. "zmk,behavior-swe-flag": a GLOBAL behavior (runs on both halves) with
 *     one param: 1 = flag on, 0 = flag off.
 *  3. On the central (left) half: a listener that watches the layer state and
 *     invokes the behavior with an explicit on/off when the flag layer changes,
 *     and re-sends it a few seconds after the right half (re)connects.
 *
 * SPDX-License-Identifier: MIT
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/logging/log.h>

#include <drivers/behavior.h>
#include <zmk/behavior.h>
#include <zmk/ble.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/activity.h>
#include <zmk/rgb_underglow.h>
#include <zmk/workqueue.h>

#if ZMK_BLE_IS_CENTRAL
#include <zmk/keymap.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/split_peripheral_status_changed.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define STRIP_NODE DT_INST(0, zmk_swe_flag_strip)
#define BEHAVIOR_NODE DT_INST(0, zmk_behavior_swe_flag)
#define NUM_PIXELS DT_PROP(STRIP_NODE, chain_length)

BUILD_ASSERT(NUM_PIXELS == 21, "LED map below assumes 21 per-key LEDs (underglow bypassed)");

static const struct device *const real_strip = DEVICE_DT_GET(DT_PHANDLE(STRIP_NODE, led_strip));

static atomic_t flag_on = ATOMIC_INIT(0);
static atomic_t awake = ATOMIC_INIT(1);

/*
 * LED chain order on the Aurora Corne (per-key LEDs only), as {row, col}.
 * row 0 = top, row 3 = thumbs. col is the matrix column: 0 = outer (pinky)
 * edge, 5 = inner edge. Same order on both halves (mirrored PCB).
 */
static const uint8_t led_pos[NUM_PIXELS][2] = {
    {3, 5}, {3, 4}, {3, 3},                         // thumbs, inner -> outer
    {2, 5}, {2, 4}, {2, 3}, {2, 2}, {2, 1},         // bottom row, inner -> outer
    {1, 5}, {1, 4}, {1, 3}, {1, 2}, {1, 1},         // home row, inner -> outer
    {0, 5}, {0, 4}, {0, 3}, {0, 2}, {0, 1}, {0, 0}, // top row, inner -> outer
    {1, 0}, {2, 0},                                 // outer column, home + bottom
};

/*
 * The two flags mirror each other: the vertical bar is 2 columns in from
 * the outer edge on both halves, i.e. matrix col 2 on each side.
 *   left half:  B B Y B B B     right half:  B B B Y B B
 */
#define BAR_COL 2

#define SCALE(c) ((uint8_t)(((uint32_t)(c) * CONFIG_ZMK_SWE_FLAG_BRIGHTNESS) / 100))
static const struct led_rgb flag_blue = {.r = SCALE(0), .g = SCALE(106), .b = SCALE(167)};
static const struct led_rgb flag_yellow = {.r = SCALE(254), .g = SCALE(204), .b = SCALE(0)};

static int write_flag(void) {
    // Fresh buffer every time: some WS2812 drivers modify the buffer in place.
    struct led_rgb px[NUM_PIXELS];
    for (int i = 0; i < NUM_PIXELS; i++) {
        uint8_t row = led_pos[i][0], col = led_pos[i][1];
        px[i] = (row == 1 || col == BAR_COL) ? flag_yellow : flag_blue;
    }
    return led_strip_update_rgb(real_strip, px, NUM_PIXELS);
}

static int write_black(void) {
    struct led_rgb px[NUM_PIXELS] = {0};
    return led_strip_update_rgb(real_strip, px, NUM_PIXELS);
}

static bool flag_visible(void) { return atomic_get(&flag_on) && atomic_get(&awake); }

/* ---------------- pass-through strip ---------------- */

static int proxy_update_rgb(const struct device *dev, struct led_rgb *pixels, size_t num_pixels) {
    if (flag_visible()) {
        return write_flag();
    }
    return led_strip_update_rgb(real_strip, pixels, num_pixels);
}

static int proxy_update_channels(const struct device *dev, uint8_t *channels,
                                 size_t num_channels) {
    return led_strip_update_channels(real_strip, channels, num_channels);
}

static const struct led_strip_driver_api proxy_api = {
    .update_rgb = proxy_update_rgb,
    .update_channels = proxy_update_channels,
};

static int proxy_init(const struct device *dev) {
    if (!device_is_ready(real_strip)) {
        LOG_ERR("swe-flag: real LED strip not ready");
        return -ENODEV;
    }
    return 0;
}

DEVICE_DT_DEFINE(STRIP_NODE, proxy_init, NULL, NULL, NULL, POST_KERNEL,
                 CONFIG_APPLICATION_INIT_PRIORITY, &proxy_api);

/*
 * Redraw after a state change. Runs on the same low-priority work queue as
 * the underglow animation, so the two never write the strip at the same time.
 */
static void redraw_work_cb(struct k_work *work) {
    if (flag_visible()) {
        write_flag();
        return;
    }
    if (!atomic_get(&awake)) {
        write_black();
        return;
    }
    // Flag just turned off. If underglow is running it repaints within 50ms;
    // if it's off, clear the flag ourselves.
    bool ug_on = false;
    zmk_rgb_underglow_get_state(&ug_on);
    if (!ug_on) {
        write_black();
    }
}

static K_WORK_DEFINE(redraw_work, redraw_work_cb);

static void request_redraw(void) {
    k_work_submit_to_queue(zmk_workqueue_lowprio_work_q(), &redraw_work);
}

/* ---------------- behavior (runs on both halves) ---------------- */

#define DT_DRV_COMPAT zmk_behavior_swe_flag

static int swe_flag_pressed(struct zmk_behavior_binding *binding,
                            struct zmk_behavior_binding_event event) {
    atomic_set(&flag_on, binding->param1 ? 1 : 0);
    request_redraw();
    return ZMK_BEHAVIOR_OPAQUE;
}

static int swe_flag_released(struct zmk_behavior_binding *binding,
                             struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api swe_flag_behavior_api = {
    .binding_pressed = swe_flag_pressed,
    .binding_released = swe_flag_released,
    .locality = BEHAVIOR_LOCALITY_GLOBAL,
};

BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL,
                        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &swe_flag_behavior_api);

/* ---------------- central: follow the layer, keep the right half in sync ---------------- */

#if ZMK_BLE_IS_CENTRAL

static bool last_sent;
static bool ever_sent;

static void send_state(bool force) {
    bool want = zmk_keymap_layer_active(zmk_keymap_layer_index_to_id(CONFIG_ZMK_SWE_FLAG_LAYER));
    if (!force && ever_sent && want == last_sent) {
        return;
    }
    last_sent = want;
    ever_sent = true;

    struct zmk_behavior_binding binding = {
        .behavior_dev = DEVICE_DT_NAME(BEHAVIOR_NODE),
        .param1 = want,
    };
    struct zmk_behavior_binding_event event = {
        .position = 0,
        .timestamp = k_uptime_get(),
        .source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
    };
    // GLOBAL locality: runs here and is sent to every connected peripheral.
    zmk_behavior_invoke_binding(&binding, event, true);
    zmk_behavior_invoke_binding(&binding, event, false);
}

static void layer_work_cb(struct k_work *work) { send_state(false); }
static K_WORK_DEFINE(layer_work, layer_work_cb);

static void resync_work_cb(struct k_work *work) { send_state(true); }
static K_WORK_DELAYABLE_DEFINE(resync_work, resync_work_cb);

#endif // ZMK_BLE_IS_CENTRAL

/* ---------------- events ---------------- */

static int swe_flag_listener(const zmk_event_t *eh) {
    if (as_zmk_activity_state_changed(eh)) {
        atomic_set(&awake, zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE);
        request_redraw();
        return ZMK_EV_EVENT_BUBBLE;
    }

#if ZMK_BLE_IS_CENTRAL
    if (as_zmk_layer_state_changed(eh)) {
        k_work_submit(&layer_work);
        return ZMK_EV_EVENT_BUBBLE;
    }

    const struct zmk_split_peripheral_status_changed *ps =
        as_zmk_split_peripheral_status_changed(eh);
    if (ps && ps->connected) {
        // Give the BLE service discovery time to finish before sending.
        k_work_reschedule(&resync_work, K_MSEC(CONFIG_ZMK_SWE_FLAG_RESYNC_DELAY_MS));
        return ZMK_EV_EVENT_BUBBLE;
    }
#endif

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(swe_flag, swe_flag_listener);
ZMK_SUBSCRIPTION(swe_flag, zmk_activity_state_changed);
#if ZMK_BLE_IS_CENTRAL
ZMK_SUBSCRIPTION(swe_flag, zmk_layer_state_changed);
ZMK_SUBSCRIPTION(swe_flag, zmk_split_peripheral_status_changed);
#endif
