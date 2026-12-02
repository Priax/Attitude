#include "fusion.h"
#include <math.h>
#include <stdio.h>
#include <zephyr/ztest.h>

void print_quat(quat q)
{
    printf("(%f, %f, %f, %f)\n", q.w, q.x, q.y, q.z);
}

void print_vec(vec3 v)
{
    printf("(%f, %f, %f)\n", v.x, v.y, v.z);
}

int compare_quat(quat q1, quat q2)
{
    quat tmp = quat_set(q1.w - q2.w, q1.x - q2.x, q1.y - q2.y, q1.z - q2.z);
    if (quat_norm(tmp) > 1e-4f) {
        return 1;
    }
    return 0;
}

ZTEST(fusion, test_rotation_90_z)
{
    // ω = (0, 0, π/2)
    vec3 omega = vec_set(0.0f, 0.0f, PI_F / 2);
    quat q = quat_set(1.0f, 0.0f, 0.0f, 0.0f);
    quat q_expected = quat_set(cosf(45.0f * DEG_TO_RAD), 0.0f, 0.0f,
                               sinf(45.0f * DEG_TO_RAD));
    float dt = 0.01f;

    for (int i = 0; i < 100; i++) {
        q = fusion_step(q, omega, dt);
    }

    // compare q avec (cosf(45°), 0, 0, sinf(45°))
    zassert_equal(compare_quat(q, q_expected), 0, "q = (%f, %f, %f, %f)",
                  (double)q.w, (double)q.x, (double)q.y, (double)q.z);
}

// Sans rotation, q ne doit pas changer.
ZTEST(fusion, test_gyro_immobile)
{
    vec3 omega = vec_set(0.0f, 0.0f, 0.0f);
    quat q = quat_set(1.0f, 0.0f, 0.0f, 0.0f);
    float dt = 0.01f;

    for (int i = 0; i < 100; i++) {
        q = fusion_step(q, omega, dt);
    }

    zassert_equal(compare_quat(q, quat_set(1.0f, 0.0f, 0.0f, 0.0f)), 0,
                  "q = (%f, %f, %f, %f)", (double)q.w, (double)q.x, (double)q.y,
                  (double)q.z);
}

// tanguer de 90° (autour de y) fait pointer l'avant de la carte vers le haut,
// soit -z en NED. Avec le mauvais sens de quaternion, on obtiendrait +z.
ZTEST(fusion, test_sens_tangage)
{
    vec3 omega = vec_set(0.0f, PI_F / 2, 0.0f);
    quat q = quat_set(1.0f, 0.0f, 0.0f, 0.0f);
    float dt = 0.01f;

    for (int i = 0; i < 100; i++) {
        q = fusion_step(q, omega, dt);
    }

    vec3 avant = vec_rotate(q, vec_set(1.0f, 0.0f, 0.0f));
    zassert_within(avant.x, 0.0f, 1e-4f, "x = %f", (double)avant.x);
    zassert_within(avant.y, 0.0f, 1e-4f, "y = %f", (double)avant.y);
    zassert_within(avant.z, -1.0f, 1e-4f, "z = %f", (double)avant.z);
}

ZTEST_SUITE(fusion, NULL, NULL, NULL, NULL, NULL);
