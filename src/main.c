#include <stdio.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/multicore.h"

#include "hardware/adc.h"
#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "hardware/timer.h"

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

volatile float shared_heading = 0.f;
volatile bool failed = false;

void core1_entry() {
    while (1) {
        float heading = shared_heading;
        uint16_t left_speed = 0;
        uint16_t right_speed = 0;
        if (heading < 0.f) {
            right_speed = 400;
            left_speed = 400 + MAX(5.f * heading, -400.f);
        } else {
            right_speed = 400 - MIN(5.f * heading, 400.f);
            left_speed = 400;
        }
        gpio_put_masked(
                (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2),
                (1UL << MOTOR_A_IN1) | (1UL << MOTOR_B_IN2));
        pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_A_PWM), pwm_gpio_to_channel(MOTOR_A_PWM), left_speed);
        pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_B_PWM), pwm_gpio_to_channel(MOTOR_B_PWM), right_speed);
        printf("heading = %0.1f, left = %u, right = %u\n", heading, left_speed, right_speed);

        if (failed) {
            gpio_put_masked(
                    (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2),
                    (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2));
            wait_for_press();
            wait_for_release();
        }
    }
}

void read_sensors(uint16_t *samples) {
    for (int i = 0; i < 16; i++) {
        set_led(i);
        set_led_mux(i);
        sleep_us(100);
        samples[i] = adc_read();
    }
    off_leds();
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

    uint16_t samples[16];
    uint16_t minimums[16];
    uint16_t maximums[16];

    float fsamples[16];
    float scaling[16];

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

    // motor management on the other core
    printf("Press to start program\n");
    wait_for_press();
    wait_for_release();
    multicore_launch_core1(core1_entry);

    const float weights[16] = {
        0.f, -48.f, -24.f, -12.f, -6.f, -3.f, -2.f, -1.f,
        1.f, 2.f, 3.f, 6.f, 12.f, 24.f, 48.f, 0.f
    };
    while (1) {
        float heading = 0.f;
        read_sensors(samples);

        int nonwhite = 0;
        for (int i = 0; i < 16; i++) {
            fsamples[i] = (float) (samples[i] - minimums[i]) * scaling[i];
            fsamples[i] = 1.f - MAX(MIN(1.f, fsamples[i]), 0.f);
            heading += fsamples[i] * weights[i];
            if (fsamples[i] < 0.25f) {
                nonwhite++;
            }
        }
        shared_heading = heading;
        if (nonwhite == 16) {
            failed = true;
        } else {
            failed = false;
        }

        /*printf("heading = %0.1f, samples = {", heading);
        for (int i = 0; i < 16; i++) {
            printf("%0.1f, ", fsamples[i]);
        }
        printf("}\n");*/
    }
    return 0;
}
