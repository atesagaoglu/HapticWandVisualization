#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"

#define NUM_ENCODERS 6
#define PCNT_H_LIM_VAL 32000
#define PCNT_L_LIM_VAL -32000

// Encoder resolution: 5000 lines * 4 (X4 mode) = 20,000 counts per rev
// 360 degrees / 20,000 counts = 0.018 degrees per count
#define ENCODER_RES_X4 20000.0
#define DEGREE_PER_COUNT (360.0 / ENCODER_RES_X4)

typedef struct {
    pcnt_unit_handle_t unit;
    gpio_num_t pin_a;
    gpio_num_t pin_b;
} encoder_t;

encoder_t encoders[NUM_ENCODERS] = {
    { .pin_a = GPIO_NUM_13, .pin_b = GPIO_NUM_14 },
    { .pin_a = GPIO_NUM_16, .pin_b = GPIO_NUM_17 },
    { .pin_a = GPIO_NUM_18, .pin_b = GPIO_NUM_19 },
    { .pin_a = GPIO_NUM_26, .pin_b = GPIO_NUM_27 },
    { .pin_a = GPIO_NUM_32, .pin_b = GPIO_NUM_33 },
    { .pin_a = GPIO_NUM_34, .pin_b = GPIO_NUM_35 }
};

void init_encoder(int index) {
    pcnt_unit_config_t unit_config = {
        .high_limit = PCNT_H_LIM_VAL,
        .low_limit = PCNT_L_LIM_VAL,
    };
    pcnt_new_unit(&unit_config, &encoders[index].unit);

    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = 1000, // 1000ns filter
    };
    pcnt_unit_set_glitch_filter(encoders[index].unit, &filter_config);

    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = encoders[index].pin_a,
        .level_gpio_num = encoders[index].pin_b,
    };
    pcnt_channel_handle_t chan_a = NULL;
    pcnt_new_channel(encoders[index].unit, &chan_a_config, &chan_a);

    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = encoders[index].pin_b,
        .level_gpio_num = encoders[index].pin_a,
    };
    pcnt_channel_handle_t chan_b = NULL;
    pcnt_new_channel(encoders[index].unit, &chan_b_config, &chan_b);

    pcnt_channel_set_edge_action(chan_a, PCNT_LIGHT_EDGE_ACTION_INCREASE, PCNT_LIGHT_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(chan_a, PCNT_LEVEL_ACTION_KEEP, PCNT_LEVEL_ACTION_INVERSE);

    pcnt_channel_set_edge_action(chan_b, PCNT_LIGHT_EDGE_ACTION_DECREASE, PCNT_LIGHT_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(chan_b, PCNT_LEVEL_ACTION_KEEP, PCNT_LEVEL_ACTION_INVERSE);

    pcnt_unit_enable(encoders[index].unit);
    pcnt_unit_clear_count(encoders[index].unit);
    pcnt_unit_start(encoders[index].unit);
}

void app_main(void)
{
    for (int i = 0; i < NUM_ENCODERS; i++) {
        init_encoder(i);
    }

    int pulse_count = 0;
    float angles[NUM_ENCODERS];

    while (1) {
        for (int i = 0; i < NUM_ENCODERS; i++) {
            pcnt_unit_get_count(encoders[i].unit, &pulse_count);
            angles[i] = (float)pulse_count * DEGREE_PER_COUNT;
        }
        printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
               angles[0], angles[1], angles[2], angles[3], angles[4], angles[5]);

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
