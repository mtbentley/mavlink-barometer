/* Read QGC's mixed stream from stdin, including unrelated ground-station traffic. */
#include <stdio.h>
#include "generated.h"

int main(void) {
    m2_stream stream = {0};
    unsigned seen = 0;
    int byte;
    while ((byte = getchar()) != EOF) {
        size_t n = m2_feed(&stream, (uint8_t)byte);
        if (!n) continue;
        const uint8_t *frame = stream.frame;
        m2_scaled_pressure first;
        m2_scaled_pressure2 second;
        m2_scaled_pressure3 third;
        m2_highres_imu imu;
        if (m2_scaled_pressure_decode(&first, frame, n) &&
            first.f_time_boot_ms == 1234 && first.f_press_abs == 1013.25f &&
            first.f_press_diff == 0 && first.f_temperature == 2150) seen |= 1;
        if (m2_scaled_pressure2_decode(&second, frame, n) &&
            second.f_time_boot_ms == 1235 && second.f_press_abs == 998.5f &&
            second.f_press_diff == 0 && second.f_temperature == -450) seen |= 2;
        if (m2_scaled_pressure3_decode(&third, frame, n) &&
            third.f_time_boot_ms == 1236 && third.f_press_abs == 1001 &&
            third.f_press_diff == 1 && third.f_temperature == 2500) seen |= 4;
        if (m2_highres_imu_decode(&imu, frame, n) &&
            imu.f_time_usec == 1237000 && imu.f_abs_pressure == 1003 &&
            imu.f_diff_pressure == 2 && imu.f_temperature == 23) seen |= 8;
    }
    if (seen != 15) {
        fprintf(stderr, "Missing or incorrect C readings (expected mask 0xf, got %#x)\n", seen);
        return 1;
    }
    return 0;
}
