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

// le mauvais sens de quaternion donnerait +z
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

static float roll_deg(quat q)
{
    return atan2f(2.0f * (q.w * q.x + q.y * q.z),
                  1.0f - 2.0f * (q.x * q.x + q.y * q.y)) /
           DEG_TO_RAD;
}

static float pitch_deg(quat q)
{
    float v = 2.0f * (q.w * q.y - q.z * q.x);
    v = v > 1.0f ? 1.0f : (v < -1.0f ? -1.0f : v);
    return asinf(v) / DEG_TO_RAD;
}

ZTEST(fusion, test_init_roulis)
{
    quat q_vrai = quat_set(cosf(15.0f * DEG_TO_RAD), sinf(15.0f * DEG_TO_RAD),
                           0.0f, 0.0f);
    vec3 accel = vec_scale(
        vec_rotate(quat_conj(q_vrai), vec_set(0.0f, 0.0f, -1.0f)), 9.81f);
    vec3 gyro = vec_set(0.0f, 0.0f, 0.0f);
    fusion_state s;
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    zassert_within(roll_deg(s.q), 30.0f, 0.1f, "roulis au départ = %f",
                   (double)roll_deg(s.q));

    for (int i = 0; i < 1000; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
    }

    zassert_within(roll_deg(s.q), 30.0f, 0.5f, "roulis après 10 s = %f",
                   (double)roll_deg(s.q));
}

ZTEST(fusion, test_init_tangage)
{
    quat q_vrai = quat_set(cosf(10.0f * DEG_TO_RAD), 0.0f,
                           sinf(10.0f * DEG_TO_RAD), 0.0f);
    vec3 accel = vec_scale(
        vec_rotate(quat_conj(q_vrai), vec_set(0.0f, 0.0f, -1.0f)), 9.81f);
    fusion_state s;
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);

    fusion_init(&s, accel, mag);

    zassert_within(pitch_deg(s.q), 20.0f, 0.1f, "tangage = %f",
                   (double)pitch_deg(s.q));
    zassert_within(roll_deg(s.q), 0.0f, 0.1f, "roulis = %f",
                   (double)roll_deg(s.q));
}

ZTEST(fusion, test_accel_biais_gyro)
{
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 gyro = vec_set(0.01f, 0.0f, 0.0f);
    fusion_state s;
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
    }

    zassert_within(roll_deg(s.q), 0.0f, 1.0f, "roulis = %f",
                   (double)roll_deg(s.q));
}

// chute libre
ZTEST(fusion, test_accel_nul)
{
    vec3 accel = vec_set(0.0f, 0.0f, 0.0f);
    vec3 gyro = vec_set(0.0f, 0.0f, PI_F / 2);
    fusion_state s;
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    quat q_gyro = s.q;
    for (int i = 0; i < 100; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
        q_gyro = gyro_integrate(q_gyro, gyro, dt);
    }
    quat q = s.q;

    zassert_false(isnan(q.w) || isnan(q.x) || isnan(q.y) || isnan(q.z),
                  "q contient un NaN");
    zassert_equal(compare_quat(q, q_gyro), 0, "q = (%f, %f, %f, %f)",
                  (double)q.w, (double)q.x, (double)q.y, (double)q.z);
}

// sans Ki il reste environ 0,57° (biais / Kp)
ZTEST(fusion, test_ki_annule_biais)
{
    fusion_state s;
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 gyro = vec_set(0.01f, 0.0f, 0.0f);
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
    }

    zassert_within(roll_deg(s.q), 0.0f, 0.05f, "roulis = %f",
                   (double)roll_deg(s.q));
}

// sans le biais appris on dérive de 5,7° en 10 s
ZTEST(fusion, test_garde_fou_garde_biais)
{
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 accel_nul = vec_set(0.0f, 0.0f, 0.0f);
    vec3 gyro = vec_set(0.01f, 0.0f, 0.0f);
    fusion_state s;
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
    }
    for (int i = 0; i < 1000; i++) {
        fusion_update(&s, gyro, accel_nul, mag, dt);
    }

    zassert_within(roll_deg(s.q), 0.0f, 0.1f, "roulis = %f",
                   (double)roll_deg(s.q));
}

static float yaw_deg(quat q)
{
    return atan2f(2.0f * (q.w * q.z + q.x * q.y),
                  1.0f - 2.0f * (q.y * q.y + q.z * q.z)) /
           DEG_TO_RAD;
}

// cap puis tangage puis roulis
static quat quat_euler_deg(float roll, float pitch, float yaw)
{
    float r = roll * DEG_TO_RAD / 2;
    float p = pitch * DEG_TO_RAD / 2;
    float y = yaw * DEG_TO_RAD / 2;
    quat qz = quat_set(cosf(y), 0.0f, 0.0f, sinf(y));
    quat qy = quat_set(cosf(p), 0.0f, sinf(p), 0.0f);
    quat qx = quat_set(cosf(r), sinf(r), 0.0f, 0.0f);
    return quat_mul(quat_mul(qz, qy), qx);
}

// champ de 0,5 G qui plonge de 60° comme en France
static vec3 champ_ned(void)
{
    return vec_set(0.5f * cosf(60.0f * DEG_TO_RAD), 0.0f,
                   0.5f * sinf(60.0f * DEG_TO_RAD));
}

static void mesures(quat q, vec3 *accel, vec3 *mag)
{
    *accel =
        vec_scale(vec_rotate(quat_conj(q), vec_set(0.0f, 0.0f, -1.0f)), 9.81f);
    *mag = vec_rotate(quat_conj(q), champ_ned());
}

ZTEST(fusion, test_init_cap)
{
    vec3 accel, mag;
    fusion_state s;

    mesures(quat_euler_deg(20.0f, -15.0f, -120.0f), &accel, &mag);
    fusion_init(&s, accel, mag);

    zassert_within(roll_deg(s.q), 20.0f, 0.1f, "roulis = %f",
                   (double)roll_deg(s.q));
    zassert_within(pitch_deg(s.q), -15.0f, 0.1f, "tangage = %f",
                   (double)pitch_deg(s.q));
    zassert_within(yaw_deg(s.q), -120.0f, 0.1f, "cap = %f",
                   (double)yaw_deg(s.q));
}

// sans magnéto le cap dériverait de 34° en 60 s
ZTEST(fusion, test_mag_tient_cap)
{
    vec3 accel, mag;
    vec3 gyro = vec_set(0.0f, 0.0f, 0.01f);
    fusion_state s;
    float dt = 0.01f;

    mesures(quat_euler_deg(0.0f, 0.0f, 0.0f), &accel, &mag);
    fusion_init(&s, accel, mag);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
    }

    zassert_within(yaw_deg(s.q), 0.0f, 0.1f, "cap = %f", (double)yaw_deg(s.q));
}

// sans la projection sur la verticale le roulis bougeait de 8°
ZTEST(fusion, test_mag_laisse_roulis)
{
    vec3 accel, mag;
    vec3 mag_nul = vec_set(0.0f, 0.0f, 0.0f);
    vec3 gyro = vec_set(0.0f, 0.0f, 0.0f);
    fusion_state s;
    float dt = 0.01f;
    float ecart_max = 0.0f;

    mesures(quat_euler_deg(30.0f, 0.0f, 45.0f), &accel, &mag);
    fusion_init(&s, accel, mag_nul);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
        float ecart = fabsf(roll_deg(s.q) - 30.0f);
        if (ecart > ecart_max) {
            ecart_max = ecart;
        }
    }

    zassert_true(ecart_max < 0.5f, "roulis écarté jusqu'à %f°",
                 (double)ecart_max);
    zassert_within(yaw_deg(s.q), 45.0f, 1.0f, "cap après 60 s = %f",
                   (double)yaw_deg(s.q));
}

ZTEST(fusion, test_mag_nul)
{
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    vec3 gyro = vec_set(0.0f, 0.0f, PI_F / 2);
    fusion_state s;
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    for (int i = 0; i < 100; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
    }
    quat q = s.q;

    zassert_false(isnan(q.w) || isnan(q.x) || isnan(q.y) || isnan(q.z),
                  "q contient un NaN");
    zassert_within(yaw_deg(q), 90.0f, 0.5f, "cap = %f", (double)yaw_deg(q));
}

// secousse de 8 m/s^2 vers l'avant
// sans le garde-fou le tangage partirait vers 39°
ZTEST(fusion, test_secousse_ignoree)
{
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 secousse = vec_set(8.0f, 0.0f, -9.81f);
    vec3 gyro = vec_set(0.0f, 0.0f, 0.0f);
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    fusion_state s;
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    for (int i = 0; i < 100; i++) {
        fusion_update(&s, gyro, secousse, mag, dt);
    }

    zassert_within(pitch_deg(s.q), 0.0f, 0.1f, "tangage = %f",
                   (double)pitch_deg(s.q));
    zassert_within(roll_deg(s.q), 0.0f, 0.1f, "roulis = %f",
                   (double)roll_deg(s.q));
}

// un biais de 0,2 rad/s dépasse la borne: le biais appris s'y arrête
ZTEST(fusion, test_biais_borne)
{
    vec3 accel = vec_set(0.0f, 0.0f, -9.81f);
    vec3 gyro = vec_set(0.2f, 0.0f, 0.0f);
    vec3 mag = vec_set(0.0f, 0.0f, 0.0f);
    fusion_state s;
    float dt = 0.01f;

    fusion_init(&s, accel, mag);
    for (int i = 0; i < 6000; i++) {
        fusion_update(&s, gyro, accel, mag, dt);
    }

    zassert_within(s.bias.x, -FUSION_BIAS_MAX, 1e-6f, "biais x = %f",
                   (double)s.bias.x);
}

ZTEST_SUITE(fusion, NULL, NULL, NULL, NULL, NULL);
