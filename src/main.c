/*
 * Copyright (c) 2021 Jonathan Hahn
 * Copyright (c) 2026 Priax
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "fusion.h"
#include <stdio.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>

#define SAMPLING_INTERVAL_MS 10
#define DISPLAY_INTERVAL_MS 10

/*
Gyroscope     DEVICE_DT_GET_ONE(st_i3g4250d)  SENSOR_CHAN_GYRO_XYZ
Accéléromètre DEVICE_DT_GET(DT_ALIAS(accel0)) SENSOR_CHAN_ACCEL_XYZ
Magnétomètre  DEVICE_DT_GET(DT_ALIAS(magn0))  SENSOR_CHAN_MAGN_XYZ
*/

static int set_sampling_frequency(const struct device *sensor,
                                  enum sensor_channel chan,
                                  double sampling_frequency)
{
    struct sensor_value setting;

    (void)sensor_value_from_double(&setting, sampling_frequency);

    return sensor_attr_set(sensor, chan, SENSOR_ATTR_SAMPLING_FREQUENCY,
                           &setting);
}

static vec3 accel_to_frd(vec3 a)
{
    return vec_set(a.y, a.x, -a.z);
}

static vec3 gyro_to_frd(vec3 g)
{
    return vec_set(-g.y, g.x, g.z);
}

static vec3 read_vec3(const struct device *sensor, enum sensor_channel chan)
{

    struct sensor_value v[3];

    int rc = sensor_sample_fetch(sensor);

    if (rc != 0) {
        printf("ERROR: Failed fetching sensor values: %d.\n", rc);
        return (vec3){0};
    }

    rc = sensor_channel_get(sensor, chan, v);

    if (rc != 0) {
        printf("ERROR: Failed getting sensor values: %d\n", rc);
        return (vec3){0};
    }
    return vec_set(sensor_value_to_float(&v[0]), sensor_value_to_float(&v[1]),
                   sensor_value_to_float(&v[2]));
}

int main(void)
{
    const double sampling_frequency = 1000.0 / SAMPLING_INTERVAL_MS;
    const struct device *const gyro = DEVICE_DT_GET_ONE(st_i3g4250d);
    const struct device *const accel = DEVICE_DT_GET(DT_ALIAS(accel0));
    const struct device *const mag = DEVICE_DT_GET(DT_ALIAS(magn0));

    fusion_state s;

    if (!device_is_ready(gyro)) {
        printf("Gyro sensor %s is not ready\n", gyro->name);
        return 0;
    }

    if (!device_is_ready(accel)) {
        printf("Accelerator sensor %s is not ready\n", accel->name);
        return 0;
    }

    if (!device_is_ready(mag)) {
        printf("Magnetometer sensor %s is not ready\n", mag->name);
        return 0;
    }

    printf("Set sensors sampling frequency to %f Hz.\n", sampling_frequency);
    if (set_sampling_frequency(gyro, SENSOR_CHAN_GYRO_XYZ,
                               sampling_frequency) != 0) {
        printf("Gyro cannot accept %f Hz\n", sampling_frequency);
    }
    if (set_sampling_frequency(accel, SENSOR_CHAN_ACCEL_XYZ,
                               sampling_frequency) != 0) {
        printf("Accel cannot accept %f Hz\n", sampling_frequency);
    }
    if (set_sampling_frequency(mag, SENSOR_CHAN_MAGN_XYZ, sampling_frequency) !=
        0) {
        printf("Magn cannot accept %f Hz\n", sampling_frequency);
    }

    int n = 0;
    vec3 a0 = accel_to_frd(read_vec3(accel, SENSOR_CHAN_ACCEL_XYZ));
    fusion_init(&s, a0, (vec3){0});
    uint32_t avant = k_cycle_get_32();
    printf("Start polling with an interval of %d ms\n", DISPLAY_INTERVAL_MS);
    while (true) {
        vec3 g = gyro_to_frd(read_vec3(gyro, SENSOR_CHAN_GYRO_XYZ));
        vec3 a = accel_to_frd(read_vec3(accel, SENSOR_CHAN_ACCEL_XYZ));
        // vec3 m = read_vec3(mag, SENSOR_CHAN_MAGN_XYZ);

        uint32_t maintenant = k_cycle_get_32();
        float dt = (float)(maintenant - avant) / sys_clock_hw_cycles_per_sec();
        avant = maintenant;
        fusion_update(&s, g, a, (vec3){0}, dt);

        // printf("%u ms: gyro x %f , y %f , z %f\naccel x %f , y %f , z "
        //        "%f\nmagn "
        //        "x %f , y %f , z %f\n",
        //        k_uptime_get_32(), (double)g.x, (double)g.y, (double)g.z,
        //        (double)a.x, (double)a.y, (double)a.z, (double)m.x,
        //        (double)m.y, (double)m.z);

        if (n++ % 10 == 0) {
            printf("q %f %f %f %f %f\n", (double)s.q.w, (double)s.q.x,
                   (double)s.q.y, (double)s.q.z, (double)dt);
        }

        /* Wait some time before printing the next value */
        k_sleep(K_MSEC(DISPLAY_INTERVAL_MS));
    }
    return 0;
}
