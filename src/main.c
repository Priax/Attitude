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

// calibration du magnétomètre dans les axes du capteur, en gauss:
// tools/mesures.py calib donne ces deux valeurs
static const vec3 MAG_OFFSET = {0.266f, -0.375f, -0.121f};
// déformation du champ (soft iron)
static const float MAG_SOFT[3][3] = {
    {0.9525f, 0.0051f, -0.0019f},
    {0.0051f, 0.9996f, -0.0168f},
    {-0.0019f, -0.0168f, 1.0506f},
};

K_TIMER_DEFINE(cadence, NULL, NULL);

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
    return vec_set(a.y, -a.x, -a.z);
}

static vec3 gyro_to_frd(vec3 g)
{
    return vec_set(g.y, g.x, -g.z);
}

static vec3 magn_to_frd(vec3 m)
{
    m = vec_add(m, vec_scale(MAG_OFFSET, -1));
    m = vec_set(
        MAG_SOFT[0][0] * m.x + MAG_SOFT[0][1] * m.y + MAG_SOFT[0][2] * m.z,
        MAG_SOFT[1][0] * m.x + MAG_SOFT[1][1] * m.y + MAG_SOFT[1][2] * m.z,
        MAG_SOFT[2][0] * m.x + MAG_SOFT[2][1] * m.y + MAG_SOFT[2][2] * m.z);
    return vec_set(m.y, -m.x, -m.z);
}

static int read_vec3(const struct device *sensor, enum sensor_channel chan,
                     vec3 *out)
{

    struct sensor_value v[3];

    int rc = sensor_sample_fetch(sensor);

    if (rc != 0) {
        printf("ERROR: Failed fetching sensor %s values: %d.\n", sensor->name,
               rc);
        return rc;
    }

    rc = sensor_channel_get(sensor, chan, v);

    if (rc != 0) {
        printf("ERROR: Failed getting sensor %s values: %d\n", sensor->name,
               rc);
        return rc;
    }
    *out = vec_set(sensor_value_to_float(&v[0]), sensor_value_to_float(&v[1]),
                   sensor_value_to_float(&v[2]));
    return rc;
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
    vec3 a0 = {0};
    if (read_vec3(accel, SENSOR_CHAN_ACCEL_XYZ, &a0) == 0) {
        a0 = accel_to_frd(a0);
    }
    vec3 m0 = {0};
    if (read_vec3(mag, SENSOR_CHAN_MAGN_XYZ, &m0) == 0) {
        m0 = magn_to_frd(m0);
    }

    fusion_init(&s, a0, m0);
    uint32_t avant = k_cycle_get_32();
    printf("Start polling with an interval of %d ms\n", SAMPLING_INTERVAL_MS);
    k_timer_start(&cadence, K_MSEC(SAMPLING_INTERVAL_MS),
                  K_MSEC(SAMPLING_INTERVAL_MS));
    while (true) {
        k_timer_status_sync(&cadence);
        vec3 g = {0};
        if (read_vec3(gyro, SENSOR_CHAN_GYRO_XYZ, &g) == 0) {
            g = gyro_to_frd(g);
        }
        vec3 a = {0};
        if (read_vec3(accel, SENSOR_CHAN_ACCEL_XYZ, &a) == 0) {
            a = accel_to_frd(a);
        }
        vec3 m_brut = {0};
        vec3 m = {0};
        if (read_vec3(mag, SENSOR_CHAN_MAGN_XYZ, &m_brut) == 0) {
            m = magn_to_frd(m_brut);
        }

        uint32_t maintenant = k_cycle_get_32();
        float dt = (float)(maintenant - avant) / sys_clock_hw_cycles_per_sec();
        avant = maintenant;
        fusion_update(&s, g, a, m, dt);
        // temps de calcul du filtre seul, en µs
        uint32_t calcul = k_cycle_get_32() - maintenant;
        uint32_t calcul_us = (uint32_t)k_cyc_to_us_floor64(calcul);

        if (n % 3 == 0) {
            printf("q %f %f %f %f %f %u\n", (double)s.q.w, (double)s.q.x,
                   (double)s.q.y, (double)s.q.z, (double)dt, calcul_us);
        } else if (n % 3 == 1) {
            printf("m %f %f %f\n", (double)m_brut.x, (double)m_brut.y,
                   (double)m_brut.z);
        }
        n++;
    }
    return 0;
}
