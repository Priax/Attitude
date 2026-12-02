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
        q = gyro_integrate(q, omega, dt);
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
        q = gyro_integrate(q, omega, dt);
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
        q = gyro_integrate(q, omega, dt);
    }

    vec3 avant = vec_rotate(q, vec_set(1.0f, 0.0f, 0.0f));
    zassert_within(avant.x, 0.0f, 1e-4f, "x = %f", (double)avant.x);
    zassert_within(avant.y, 0.0f, 1e-4f, "y = %f", (double)avant.y);
    zassert_within(avant.z, -1.0f, 1e-4f, "z = %f", (double)avant.z);
}

// Roulis en degrés (rotation autour de x)
// formule classique des angles d'Euler.
static float roll_deg(quat q)
{
    return atan2f(2.0f * (q.w * q.x + q.y * q.z),
                  1.0f - 2.0f * (q.x * q.x + q.y * q.y)) /
           DEG_TO_RAD;
}

// Tangage en degrés (rotation autour de y), angles d'Euler.
static float pitch_deg(quat q)
{
    float v = 2.0f * (q.w * q.y - q.z * q.x);
    v = v > 1.0f ? 1.0f : (v < -1.0f ? -1.0f : v);
    return asinf(v) / DEG_TO_RAD;
}

// Carte immobile, inclinée de 30° en roulis. Grâce à la première mesure de
// l'accéléro, le filtre démarre déjà à 30° et doit y rester.
ZTEST(fusion, test_init_roulis)
{
    quat q_vrai = quat_set(cosf(15.0f * DEG_TO_RAD), sinf(15.0f * DEG_TO_RAD),
                           0.0f, 0.0f);
    vec3 accel = vec_scale(
        vec_rotate(quat_conj(q_vrai), vec_set(0.0f, 0.0f, -1.0f)), 9.81f);
    vec3 gyro = vec_set(0.0f, 0.0f, 0.0f);
    fusion_state s;
    float dt = 0.01f;

    fusion_init(&s, accel);
    zassert_within(roll_deg(s.q), 30.0f, 0.1f, "roulis au départ = %f",
                   (double)roll_deg(s.q));

    for (int i = 0; i < 1000; i++) {
        fusion_update(&s, gyro, accel, dt);
    }

    zassert_within(roll_deg(s.q), 30.0f, 0.5f, "roulis après 10 s = %f",
                   (double)roll_deg(s.q));
}

// Carte cabrée de 20°: vérifie la formule du tangage dans fusion_init.
ZTEST(fusion, test_init_tangage)
{
    quat q_vrai = quat_set(cosf(10.0f * DEG_TO_RAD), 0.0f,
                           sinf(10.0f * DEG_TO_RAD), 0.0f);
    vec3 accel = vec_scale(
        vec_rotate(quat_conj(q_vrai), vec_set(0.0f, 0.0f, -1.0f)), 9.81f);
    fusion_state s;

    fusion_init(&s, accel);

    zassert_within(pitch_deg(s.q), 20.0f, 0.1f, "tangage = %f",
                   (double)pitch_deg(s.q));
    zassert_within(roll_deg(s.q), 0.0f, 0.1f, "roulis = %f",
                   (double)roll_deg(s.q));
}

// Carte à plat et immobile, mais le gyro a un biais de 0,01 rad/s.
ZTEST(fusion, test_accel_biais_gyro)
{
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 gyro = vec_set(0.01f, 0.0f, 0.0f);
    fusion_state s;
    float dt = 0.01f;

    fusion_init(&s, accel);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, dt);
    }

    zassert_within(roll_deg(s.q), 0.0f, 1.0f, "roulis = %f",
                   (double)roll_deg(s.q));
}

// Accéléro à zéro (chute libre)
ZTEST(fusion, test_accel_nul)
{
    vec3 accel = vec_set(0.0f, 0.0f, 0.0f);
    vec3 gyro = vec_set(0.0f, 0.0f, PI_F / 2);
    fusion_state s;
    float dt = 0.01f;

    fusion_init(&s, accel);
    quat q_gyro = s.q;
    for (int i = 0; i < 100; i++) {
        fusion_update(&s, gyro, accel, dt);
        q_gyro = gyro_integrate(q_gyro, gyro, dt);
    }
    quat q = s.q;

    zassert_false(isnan(q.w) || isnan(q.x) || isnan(q.y) || isnan(q.z),
                  "q contient un NaN");
    zassert_equal(compare_quat(q, q_gyro), 0, "q = (%f, %f, %f, %f)",
                  (double)q.w, (double)q.x, (double)q.y, (double)q.z);
}

// Même biais de 0,01 rad/s, mais avec le terme Ki: le filtre apprend le biais
// et l'écart restant de test_accel_biais_gyro (~0,57°) doit disparaître.
ZTEST(fusion, test_ki_annule_biais)
{
    fusion_state s;
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 gyro = vec_set(0.01f, 0.0f, 0.0f);
    float dt = 0.01f;

    fusion_init(&s, accel);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, dt);
    }

    zassert_within(roll_deg(s.q), 0.0f, 0.05f, "roulis = %f",
                   (double)roll_deg(s.q));
}

// Le biais est appris pendant 60 s, puis l'accéléro tombe à zéro pendant
// 10 s. Le garde-fou doit garder la correction: sans elle, 5,7° de dérive.
ZTEST(fusion, test_garde_fou_garde_biais)
{
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 accel_nul = vec_set(0.0f, 0.0f, 0.0f);
    vec3 gyro = vec_set(0.01f, 0.0f, 0.0f);
    fusion_state s;
    float dt = 0.01f;

    fusion_init(&s, accel);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, dt);
    }
    for (int i = 0; i < 1000; i++) {
        fusion_update(&s, gyro, accel_nul, dt);
    }

    zassert_within(roll_deg(s.q), 0.0f, 0.1f, "roulis = %f",
                   (double)roll_deg(s.q));
}

ZTEST_SUITE(fusion, NULL, NULL, NULL, NULL, NULL);
