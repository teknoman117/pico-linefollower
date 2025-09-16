/*
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 */

#include <stdio.h>
#include <math.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/multicore.h"

#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "hardware/timer.h"

struct blob {
    float centroid;
    float lposf;
    float rposf;
    int lpos;
    int rpos;
    int id;
};

// Define the pins in the robot
const uint LED_MUX_S0 = 2;
const uint LED_MUX_S1 = 3;
const uint LED_MUX_S2 = 0;
const uint LED_MUX_S3 = 1;
const uint LED_MUX_OUT = 26;

const uint BATTERY_CHARGER_CHG_N = 27;
const uint BATTERY_CHARGER_EN = 28;

const uint IMU_ACCELEROMETER_CS_N = 6;
const uint IMU_GYROSCOPE_CS_N = 9;
const uint IMU_INT1 = 7;
const uint IMU_INT2 = 8;
const uint IMU_INT3 = 4;
const uint IMU_INT4 = 5;

const uint LED_CS_N = 13;

const uint IMU_LED_SPI_SCK = 10;
const uint IMU_LED_SPI_MOSI = 11;
const uint IMU_LED_SPI_MISO = 12;
spi_inst_t *const imu_led_spi = spi1;

const uint MOTOR_A_PWM = 16;
const uint MOTOR_A_IN2 = 17;
const uint MOTOR_A_IN1 = 18;
const uint MOTOR_B_IN1 = 19;
const uint MOTOR_B_IN2 = 20;
const uint MOTOR_B_PWM = 21;

const uint BUTTON_START = 22;

void set_led_mux(uint32_t channel) {
    gpio_put_masked(0xf, ((channel & 0xCUL) >> 2UL) | ((channel & 0x3UL) << 2UL));
}

uint8_t read_led_register(uint8_t idx) {
    const uint8_t cmd[] = {(idx << 1) | 0x01, 0xff};
    gpio_put(LED_CS_N, false);
    spi_write_blocking(imu_led_spi, cmd, sizeof cmd);
    gpio_put(LED_CS_N, true);

    uint8_t data[] = {0, 0};
    gpio_put(LED_CS_N, false);
    spi_read_blocking(imu_led_spi, 0xff, data, sizeof data);
    gpio_put(LED_CS_N, true);

    return data[1];
}

void write_led_register(uint8_t idx, uint8_t value) {
    const uint8_t cmd[] = {idx << 1, value};
    gpio_put(LED_CS_N, false);
    spi_write_blocking(imu_led_spi, cmd, sizeof cmd);
    gpio_put(LED_CS_N, true);
}

void dump_registers() {
    for (uint8_t r = 0; r < 0x46; r++) {
        uint8_t v = read_led_register(r);
        printf("register %02xh = %02xh\n", r, v);
    }
}

void init_leds() {
    // Set current limit on all LEDs to full IREF (~48 mA)
    write_led_register(0x41, 0xff);
}

void set_led(uint8_t l) {
    uint32_t v = 1UL << (l*2);
    uint8_t *pv = (uint8_t*) &v;
    for (uint8_t i = 0; i < 4; i++) {
        write_led_register(2 + i, pv[i]);
    }
}

void on_leds() {
    for (uint8_t i = 0; i < 4; i++) {
        write_led_register(2 + i, 0x55);
    }
}

void off_leds() {
    for (uint8_t i = 0; i < 4; i++) {
        write_led_register(2 + i, 0);
    }
}

void setup_io() {
    // Phototransistors
    adc_init();
    adc_gpio_init(LED_MUX_OUT);
    adc_select_input(0);

    gpio_init_mask(0x0F);
    gpio_set_dir_out_masked(0x0F);
    set_led_mux(0);

    // Buttons
    gpio_init(BUTTON_START);
    gpio_set_dir(BUTTON_START, false);
    gpio_set_pulls(BUTTON_START, true, false);

    // Battery Charger
    gpio_init(BATTERY_CHARGER_CHG_N);
    gpio_set_dir(BATTERY_CHARGER_CHG_N, false);
    gpio_set_pulls(BATTERY_CHARGER_CHG_N, true, false);

    gpio_init(BATTERY_CHARGER_EN);
    gpio_set_dir(BATTERY_CHARGER_EN, true);
    gpio_put(BATTERY_CHARGER_EN, false);

    // IMU
    gpio_init_mask(
            (1UL << IMU_INT1) | (1UL << IMU_INT2) | (1UL << IMU_INT3) | (1UL << IMU_INT4));
    gpio_set_dir_in_masked(
            (1UL << IMU_INT1) | (1UL << IMU_INT2) | (1UL << IMU_INT3) | (1UL << IMU_INT4));

    // SPI
    gpio_init(IMU_ACCELEROMETER_CS_N);
    gpio_set_dir(IMU_ACCELEROMETER_CS_N, true);
    gpio_init(IMU_GYROSCOPE_CS_N);
    gpio_set_dir(IMU_GYROSCOPE_CS_N, true);
    gpio_init(LED_CS_N);
    gpio_set_dir(LED_CS_N, true);

    gpio_put(IMU_ACCELEROMETER_CS_N, true);
    gpio_put(IMU_GYROSCOPE_CS_N, true);
    gpio_put(LED_CS_N, true);

    spi_init(imu_led_spi, 10000000);
    gpio_set_function(IMU_LED_SPI_MISO, GPIO_FUNC_SPI);
    gpio_set_function(IMU_LED_SPI_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(IMU_LED_SPI_SCK, GPIO_FUNC_SPI);

    // Motors
    gpio_init_mask(
        (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2));
    gpio_set_dir_out_masked(
        (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2));
    gpio_put_masked(
        (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2),
        0UL);

    gpio_set_function(MOTOR_A_PWM, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR_B_PWM, GPIO_FUNC_PWM);

    pwm_set_wrap(pwm_gpio_to_slice_num(MOTOR_A_PWM), 4095);
    pwm_set_wrap(pwm_gpio_to_slice_num(MOTOR_B_PWM), 4095);
    pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_A_PWM), pwm_gpio_to_channel(MOTOR_A_PWM), 0);
    pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_B_PWM), pwm_gpio_to_channel(MOTOR_B_PWM), 0);
    pwm_set_enabled(pwm_gpio_to_slice_num(MOTOR_A_PWM), true);
    pwm_set_enabled(pwm_gpio_to_slice_num(MOTOR_B_PWM), true);

    // Provide a single pulse to the battery charger to enable 1A charging
    sleep_us(500);
    gpio_put(BATTERY_CHARGER_EN, true);
    sleep_us(500);
    gpio_put(BATTERY_CHARGER_EN, false);
}

void wait_for_press() {
    // debounce press
    while (1) {
        while (gpio_get(BUTTON_START)) {
            tight_loop_contents();
        }
        sleep_us(100);
        if (!gpio_get(BUTTON_START)) {
            break;
        }
    }
}

void wait_for_release() {
    // debounce release
    while (1) {
        while (!gpio_get(BUTTON_START)) {
            tight_loop_contents();
        }
        sleep_us(100);
        if (gpio_get(BUTTON_START)) {
            break;
        }
    }
}

uint16_t minimums[16] = {0};
uint16_t maximums[16] = {0};
float scaling[16] = {0};

volatile bool failed = false;

void read_sensors(uint16_t *samples) {
    for (int i = 0; i < 16; i++) {
        set_led(i);
        set_led_mux(i);
        sleep_us(62);
        samples[i] = adc_read();
    }
    off_leds();
}

void calibrate_sensors() {
    uint16_t samples[16];

    printf("Place on white and press button\n");
    wait_for_press();
    wait_for_release();
    read_sensors(minimums);
    for (int i = 1; i < 1000; i++) {
        read_sensors(samples);
        for (int j = 0; j < 16; j++) {
            if (samples[j] > minimums[j]) {
                minimums[j] = samples[j];
            }
        }
    }

    printf("Place on black and press button\n");
    wait_for_press();
    wait_for_release();
    read_sensors(maximums);
    for (int i = 1; i < 1000; i++) {
        read_sensors(samples);
        for (int j = 0; j < 16; j++) {
            if (samples[j] < maximums[j]) {
                maximums[j] = samples[j];
            }
        }
    }

    for (int i = 0; i < 16; i++) {
        scaling[i] = 1.f / (float) (maximums[i] - minimums[i]);
    }
}

struct blob previousBlobs[8] = {0};
int previousCount = 0;
int tracked_id = -1;
int next_id = 0;

int tick_marks = 0;

bool track_sensor = false;
bool course_sensor = false;

bool track_sensor_edge = false;
bool course_sensor_edge = false;

bool track_sensor_flag = false;
bool course_sensor_flag = false;

// find the closest existing blob to the provided centroid
int find_candidate(struct blob *blobs, int count, float centroid) {
    float min = 100.f;
    int idx = -1;

    for (int i = 0; i < count; i++) {
        float distance = fabsf(blobs[i].centroid - centroid);
        if (distance < 2.f && blobs[i].id != -1) {
            if (distance < min) {
                min = distance;
                idx = i;
            }
        }
    }

    return idx;
}

float read_line() {
    uint16_t state = 0;
    uint16_t samples[16];
    float fsamples[16];

    read_sensors(samples);
    for (int i = 0; i < 16; i++) {
        // generate the floating point sample
        fsamples[i] = (float) (samples[i] - minimums[i]) * scaling[i];
        fsamples[i] = 1.f - MAX(MIN(1.f, fsamples[i]), 0.f);

        // generate the binary sample
        if (fsamples[i] >= 0.16f) {
            state |= (1U << i);
        }
    }

    // if all sensors are dark, we're off the line
    if (!state) {
        failed = true;
        track_sensor = false;
        course_sensor = false;
        track_sensor_edge = false;
        course_sensor_edge = false;
        track_sensor_flag = false;
        course_sensor_flag = false;
        return 0.f;
    }

    // find blobs
    struct blob blobs[8] = {0};
    bool on_blob = false;
    int id = -1;

    for (int i = 1; i < 15; i++) {
        bool on = (state >> i) & 1U;
        if (on) {
            if (on_blob) {
                blobs[id].rpos = i;
            } else {
                // rising edge
                id++;
                blobs[id].lpos = blobs[id].rpos = i;
                on_blob = true;
            }
        } else if (on_blob) {
            // falling edge
            on_blob = false;
        }
    }

    float heading = 0.f;
    bool heading_assigned = false;
    for (int i = 0; i <= id; i++) {
        // compute the left and right bounds, adjusted for measured reflectance
        blobs[i].lposf = blobs[i].lpos;
        blobs[i].rposf = blobs[i].rpos;
        if (blobs[i].lpos != blobs[i].rpos) {
            blobs[i].lposf += (1.f - fsamples[blobs[i].lpos]);
            blobs[i].rposf -= (1.f - fsamples[blobs[i].rpos]);
        }

        // compute the centroid of the blob
        blobs[i].centroid = (blobs[i].lposf + blobs[i].rposf) * 0.5f;
        blobs[i].centroid -= 7.5f;

        // allocate an id for the blob
        int idx = find_candidate(previousBlobs, previousCount, blobs[i].centroid);
        if (idx == -1) {
            blobs[i].id = next_id++;
        } else {
            blobs[i].id = previousBlobs[idx].id;
            previousBlobs[idx].id = -1;
        }

        // if this is the tracked blob, store the heading
        if (tracked_id != -1 && tracked_id == blobs[i].id) {
            heading = blobs[i].centroid;
            heading_assigned = true;
        }
    }

    // if we haven't assigned a blob, just take the middle one
    if (!heading_assigned) {
        int idx = (id + 1) / 2;
        tracked_id = blobs[idx].id;
        heading = blobs[idx].centroid;
    }

    // track sensor falling edge
    if (fsamples[0] < 0.16f && track_sensor) {
        track_sensor = false;

        if (track_sensor_edge) {
            track_sensor_edge = false;
            track_sensor_flag = true;
        }
    }

    // course sensor falling edge
    if (fsamples[15] < 0.16f && course_sensor) {
        course_sensor = false;

        if (course_sensor_edge) {
            course_sensor_edge = false;
            course_sensor_flag = true;
        }
    }

    // track sensor rising edge
    if (fsamples[0] > 0.33f && !track_sensor) {
        track_sensor = true;

        if (course_sensor_edge) {
            course_sensor_edge = false;
        } else {
            track_sensor_edge = true;
        }
    }

    // course sensor rising edge
    if (fsamples[15] > 0.33f && !course_sensor) {
        course_sensor = true;

        if (track_sensor_edge) {
            track_sensor_edge = false;
        } else {
            course_sensor_edge = true;
        }
    }

    // print blobs
    /*printf("blobs: ");
    for (int i = 0; i <= id; i++) {
        printf("%d: %0.2f%s, ", blobs[i].id, blobs[i].centroid, ((tracked_id == blobs[i].id) ? " [tracked]" : ""));
    }
    printf("\n");*/

    memcpy(previousBlobs, blobs, sizeof blobs);
    previousCount = id + 1;
    return heading / 6.5f;
}

void core1_entry() {
    while (1) {
        if (failed) {
            wait_for_press();
            wait_for_release();
            failed = false;

            printf("tick marks: %d\n", tick_marks);
        }
    }
}

int main() {
    cyw43_arch_init();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    stdio_init_all();

    setup_io();
    init_leds();

    // button press to start system
    wait_for_press();
    wait_for_release();

    // Debug shit
    printf("Charging: %s\n", gpio_get(BATTERY_CHARGER_CHG_N) ? "no" : "yes");
    printf("Dumping LED controller registers:\n");
    dump_registers();

    // start adc
    //adc_fifo_setup(true, false, 1, false, false);
    adc_set_clkdiv(0);
    //adc_run(true);

    calibrate_sensors();

    // motor management on the other core
    printf("Press to start program\n");
    wait_for_press();
    wait_for_release();
    multicore_launch_core1(core1_entry);

    const float POWER = 850.f;

    const float Kp =    2.000f;
    const float Ki =    0.000f;
    const float Kd = 330.0000f;

    float heading = 0.f;
    float previousHeading = 0.f;
    float I = 0.f;

    bool track_started = false;

    while (1) {
        float heading = read_line();
        uint16_t left_speed = 0;
        uint16_t right_speed = 0;

        // track sensor checks
        if (track_sensor_flag) {
            if (track_started) {
                // TODO: we've just completed the track, this will stop us
                failed = true;
                track_started = false;
            } else {
                track_started = true;
                tick_marks = 0;
            }

            track_sensor_flag = false;
        }

        if (course_sensor_flag) {
            tick_marks++;
            course_sensor_flag = false;
        }

        // output power calculations to motors
        if (!failed) {
            I = I + heading;
            float D = heading - previousHeading;
            float output = heading * Kp + I * Ki + D * Kd;
            previousHeading = heading;

            if (output > 0) {
                left_speed = POWER;
                right_speed = POWER * MAX(1.f - output, 0.f);
            } else {
                left_speed = POWER * MAX(1.f + output, 0.f);
                right_speed = POWER;
            }
        }

        if (left_speed > 0) {
            gpio_put_masked((1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2), (1UL << MOTOR_A_IN1));
            pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_A_PWM), pwm_gpio_to_channel(MOTOR_A_PWM), left_speed);
        } else {
            gpio_put_masked((1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2), (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2));
            pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_A_PWM), pwm_gpio_to_channel(MOTOR_A_PWM), 0);
        }

        if (right_speed > 0) {
            gpio_put_masked((1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2), (1UL << MOTOR_B_IN2));
            pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_B_PWM), pwm_gpio_to_channel(MOTOR_B_PWM), right_speed);
        } else {
            gpio_put_masked((1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2), (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2));
            pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_B_PWM), pwm_gpio_to_channel(MOTOR_B_PWM), 0);
        }
    }
    return 0;
}
