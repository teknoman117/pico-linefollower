#include <stdio.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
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

void set_led_mux(uint8_t channel) {
    uint32_t value = ((channel & 0x3) << 2) | ((channel & 0xC0) >> 2);
    gpio_put_masked(
            (1UL << LED_MUX_S3) | (1UL << LED_MUX_S2) | (1UL << LED_MUX_S1) | (1UL << LED_MUX_S0),
            value);
}

void setup_io() {
    // Buttons
    gpio_init(BUTTON_START);
    gpio_set_dir(BUTTON_START, false);
    gpio_set_pulls(BUTTON_START, true, false);

    // Phototransistors
    gpio_init(LED_MUX_S0);
    gpio_set_dir(LED_MUX_S0, true);
    gpio_init(LED_MUX_S1);
    gpio_set_dir(LED_MUX_S1, true);
    gpio_init(LED_MUX_S2);
    gpio_set_dir(LED_MUX_S2, true);
    gpio_init(LED_MUX_S3);
    gpio_set_dir(LED_MUX_S3, true);
    set_led_mux(0);

    adc_init();
    adc_gpio_init(LED_MUX_OUT);
    adc_select_input(0);

    // Battery Charger
    gpio_init(BATTERY_CHARGER_CHG_N);
    gpio_set_dir(BATTERY_CHARGER_CHG_N, false);
    gpio_set_pulls(BATTERY_CHARGER_CHG_N, true, false);

    gpio_init(BATTERY_CHARGER_EN);
    gpio_set_dir(BATTERY_CHARGER_EN, true);
    gpio_put(BATTERY_CHARGER_EN, false);

    // IMU
    gpio_init(IMU_INT1);
    gpio_set_dir(IMU_INT1, false);
    gpio_init(IMU_INT2);
    gpio_set_dir(IMU_INT2, false);
    gpio_init(IMU_INT3);
    gpio_set_dir(IMU_INT3, false);
    gpio_init(IMU_INT4);
    gpio_set_dir(IMU_INT4, false);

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
    gpio_init(MOTOR_A_IN1);
    gpio_set_dir(MOTOR_A_IN1, true);
    gpio_put(MOTOR_A_IN1, false);
    gpio_init(MOTOR_A_IN2);
    gpio_set_dir(MOTOR_A_IN2, true);
    gpio_put(MOTOR_A_IN2, false);
    gpio_init(MOTOR_B_IN1);
    gpio_set_dir(MOTOR_B_IN1, true);
    gpio_put(MOTOR_B_IN1, false);
    gpio_init(MOTOR_B_IN2);
    gpio_set_dir(MOTOR_B_IN2, true);
    gpio_put(MOTOR_B_IN2, false);

    gpio_set_function(MOTOR_A_PWM, GPIO_FUNC_PWM);
    gpio_set_function(MOTOR_B_PWM, GPIO_FUNC_PWM);

    // at 12-bit PWM, 125 MHz sysclk provides ~30.5 KHz PWM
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

int main() {
    setup_io();

    cyw43_arch_init();
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
    stdio_init_all();

    // button press to start message
    wait_for_press();
    wait_for_release();
    printf("Charging: %s\n", gpio_get(BATTERY_CHARGER_CHG_N) ? "no" : "yes");

    while (1) {
        printf("press to turn on motors\n");
        wait_for_press();
        wait_for_release();

        // turn on motors
        gpio_put_masked(
                (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2),
                (1UL << MOTOR_A_IN1) | (1UL << MOTOR_B_IN2));
        pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_A_PWM), pwm_gpio_to_channel(MOTOR_A_PWM), 310);
        pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_B_PWM), pwm_gpio_to_channel(MOTOR_B_PWM), 310);

        printf("press to turn off motors\n");
        wait_for_press();
        wait_for_release();

        // turn off motors
        gpio_put_masked(
                (1UL << MOTOR_A_IN1) | (1UL << MOTOR_A_IN2) | (1UL << MOTOR_B_IN1) | (1UL << MOTOR_B_IN2),
                (1UL << MOTOR_A_IN1) | (1UL << MOTOR_B_IN2));
        pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_A_PWM), pwm_gpio_to_channel(MOTOR_A_PWM), 0);
        pwm_set_chan_level(pwm_gpio_to_slice_num(MOTOR_B_PWM), pwm_gpio_to_channel(MOTOR_B_PWM), 0);
    }
    return 0;
}
