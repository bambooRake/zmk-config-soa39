#define DT_DRV_COMPAT zmk_input_processor_anti_jitter

#include <stdlib.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <drivers/input_processor.h>

struct anti_jitter_config {
    int32_t threshold;
    int32_t window_ms;
};

struct anti_jitter_data {
    int64_t last_ts;
    int32_t pending_x;
    int32_t pending_y;
};

static int anti_jitter_handle_event(const struct device *dev, struct input_event *event,
                                    uint32_t param1, uint32_t param2,
                                    struct zmk_input_processor_state *state) {
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    const struct anti_jitter_config *cfg = dev->config;
    struct anti_jitter_data *data = dev->data;

    int64_t now = k_uptime_get();
    bool within_window = (data->last_ts > 0) && ((now - data->last_ts) <= cfg->window_ms);

    if (!within_window) {
        data->pending_x = 0;
        data->pending_y = 0;
    }

    int32_t val = event->value;
    int32_t *pending = (event->code == INPUT_REL_X) ? &data->pending_x : &data->pending_y;

    data->last_ts = now;

    if (abs(val) <= cfg->threshold && !within_window) {
        *pending = val;
        return ZMK_INPUT_PROC_STOP;
    }

    if (*pending != 0) {
        event->value += *pending;
        *pending = 0;
    }

    return ZMK_INPUT_PROC_CONTINUE;
}

static struct zmk_input_processor_driver_api anti_jitter_driver_api = {
    .handle_event = anti_jitter_handle_event,
};

#define ANTI_JITTER_INST(n)                                                                        \
    static const struct anti_jitter_config anti_jitter_config_##n = {                              \
        .threshold = DT_INST_PROP(n, threshold),                                                   \
        .window_ms = DT_INST_PROP(n, window_ms),                                                   \
    };                                                                                             \
    static struct anti_jitter_data anti_jitter_data_##n = {0};                                     \
    DEVICE_DT_INST_DEFINE(n, NULL, NULL, &anti_jitter_data_##n, &anti_jitter_config_##n,           \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                        \
                          &anti_jitter_driver_api);

DT_INST_FOREACH_STATUS_OKAY(ANTI_JITTER_INST)
