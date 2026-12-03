#include "fusion.h"
#include <math.h>

/*
Pas d'intégration (si |ω| ≈ 0, dq = (1, 0, 0, 0))
θ  = |ω| · dt                       (angle tourné pendant le pas)
dq = (cos(θ/2), sin(θ/2) · ω/|ω|)  (rotation de θ autour de l'axe de ω)
q  = q ⊗ dq
q  = q / |q|
*/
quat gyro_integrate(quat q, vec3 omega, float dt)
{
    float norm_omega = vec_norm(omega);
    if (norm_omega < 1e-6f)
        return q;
    float theta = norm_omega * dt;
    float theta_2 = theta / 2;
    float s = sinf(theta_2);

    quat dq = quat_set(cosf(theta_2), s * omega.x / norm_omega,
                       s * omega.y / norm_omega, s * omega.z / norm_omega);
    q = quat_mul(q, dq);
    float norm_q = quat_norm(q);
    q = quat_scale(q, 1.0f / norm_q);

    return q;
}

/*
a_n  = a / |a| -> accéléro normalisé (direction du « haut » mesuré)
haut = vec_rotate(q*, (0.0f, 0.0f, -1.0f)) -> le « haut » NED exprimé dans le
       repère de la carte
e    = a_n × haut -> produit vectoriel = l'erreur d'orientation
ω'   = ω + Kp · e -> gyro corrigé
q    = gyro_integrate(q, ω', dt)
*/
quat fusion_step(quat q, vec3 gyro, vec3 accel, float dt)
{
    float norm_accel = vec_norm(accel);
    if (norm_accel < 1e-6f)
        return gyro_integrate(q, gyro, dt);
    vec3 a_n = vec_scale(accel, 1.0f / norm_accel);
    vec3 haut = vec_rotate(quat_conj(q), (vec3){0.0f, 0.0f, -1.0f});
    vec3 e = vec_cross(a_n, haut);
    vec3 omega_prime = vec_add(gyro, vec_scale(e, FUSION_KP));

    return gyro_integrate(q, omega_prime, dt);
}

// carte immobile car l'accéléro donne l'inclinaison et le magnéto le cap
void fusion_init(fusion_state *s, vec3 accel, vec3 mag)
{
    float norm_accel = vec_norm(accel);
    float norm_mag = vec_norm(mag);

    s->q = quat_set(1.0f, 0.0f, 0.0f, 0.0f);
    s->bias = vec_set(0.0f, 0.0f, 0.0f);
    if (norm_accel < 1e-6f)
        return;

    float roll = atan2f(-accel.y, -accel.z);
    float pitch = atan2f(accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z));
    float cr = cosf(roll / 2);
    float sr = sinf(roll / 2);
    float cp = cosf(pitch / 2);
    float sp = sinf(pitch / 2);

    s->q = quat_set(cp * cr, cp * sr, sp * cr, -sp * sr);

    if (norm_mag >= 1e-6f) {
        vec3 m_n = vec_scale(mag, 1.0f / norm_mag);
        vec3 h = vec_rotate(s->q, m_n);
        float cap = atan2f(-h.y, h.x);
        // le cap tourne autour de la verticale du monde donc à gauche
        s->q =
            quat_mul(quat_set(cosf(cap / 2), 0.0f, 0.0f, sinf(cap / 2)), s->q);
    }
}

// anti-windup du terme intégral
static float borne(float v)
{
    if (v > FUSION_BIAS_MAX)
        return FUSION_BIAS_MAX;
    if (v < -FUSION_BIAS_MAX)
        return -FUSION_BIAS_MAX;
    return v;
}

// filtre de Mahony avec terme intégral (référence dans fusion.h)
void fusion_update(fusion_state *s, vec3 gyro, vec3 accel, vec3 mag, float dt)
{
    float norm_accel = vec_norm(accel);
    float norm_mag = vec_norm(mag);

    if (norm_accel < 1e-6f) {
        s->q = gyro_integrate(s->q, vec_add(gyro, s->bias), dt);
        return;
    }

    vec3 a_n = vec_scale(accel, 1.0f / norm_accel);
    vec3 haut = vec_rotate(quat_conj(s->q), (vec3){0.0f, 0.0f, -1.0f});
    vec3 e = vec_set(0.0f, 0.0f, 0.0f);
    if (fabsf(norm_accel / FUSION_G - 1.0f) < FUSION_ACCEL_TOL)
        e = vec_cross(a_n, haut);

    if (norm_mag >= 1e-6f) {
        vec3 m_n = vec_scale(mag, 1.0f / norm_mag);
        vec3 h = vec_rotate(s->q, m_n);
        vec3 b = vec_set(sqrtf(h.x * h.x + h.y * h.y), 0.0f, h.z);
        vec3 w = vec_rotate(quat_conj(s->q), b);
        vec3 e_mag = vec_cross(m_n, w);
        e_mag = vec_scale(haut, vec_dot(e_mag, haut));
        e = vec_add(e, e_mag);
    }

    vec3 omega_prime = vec_add(vec_add(gyro, vec_scale(e, FUSION_KP)), s->bias);
    s->bias = vec_add(s->bias, vec_scale(vec_scale(e, FUSION_KI), dt));
    s->bias = vec_set(borne(s->bias.x), borne(s->bias.y), borne(s->bias.z));
    s->q = gyro_integrate(s->q, omega_prime, dt);
}
