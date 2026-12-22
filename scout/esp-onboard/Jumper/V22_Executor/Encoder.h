#pragma once
// Hardware x4 quadrature from V18R6. Accumulate over 16-bit limits on ESP32-S3.
#include <driver/pulse_cnt.h>
#include <esp_check.h>
namespace Board {
static pcnt_unit_handle_t counters[2] = {};
constexpr int PCNT_LIMIT = 30000;
constexpr const char* TAG = "V22";
static esp_err_t configure_encoder(pcnt_unit_handle_t &counter, int a, int b)
{
    pcnt_unit_config_t unit = {};
    unit.low_limit = -PCNT_LIMIT; unit.high_limit = PCNT_LIMIT; unit.flags.accum_count = true;
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit, &counter), TAG, "encoder");
    for (unsigned i = 0; i < 2; i++) {
        pcnt_chan_config_t pins = {
            .edge_gpio_num = i ? b : a, .level_gpio_num = i ? a : b,
        };
        pcnt_channel_handle_t channel;
        ESP_RETURN_ON_ERROR(pcnt_new_channel(counter, &pins, &channel), TAG, "PCNT channel");
        /* Preserve v12.2 positive AB sequence 00 -> 01 -> 11 -> 10 -> 00. */
        ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(channel,
            i ? PCNT_CHANNEL_EDGE_ACTION_DECREASE : PCNT_CHANNEL_EDGE_ACTION_INCREASE,
            i ? PCNT_CHANNEL_EDGE_ACTION_INCREASE : PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG, "edge");
        ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
            PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "level");
    }
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(counter, &filter), TAG, "filter");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(counter, -PCNT_LIMIT), TAG, "low limit");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(counter, PCNT_LIMIT), TAG, "high limit");
    ESP_RETURN_ON_ERROR(pcnt_unit_enable(counter), TAG, "enable encoder");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(counter), TAG, "zero encoder");
    return pcnt_unit_start(counter);
}

}
