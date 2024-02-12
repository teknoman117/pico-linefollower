#include <stdio.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "hardware/timer.h"

int main() {
    stdio_init_all();
    cyw43_arch_init();

    printf("Hello, world!\n");

    while (1) {
        tight_loop_contents();
    }
    return 0;
}
