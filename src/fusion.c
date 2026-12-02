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

/*
Orientation de départ tirée de l'accéléro (carte immobile), cap à 0
roulis  φ = atan2(-a.y, -a.z)
tangage θ = atan2(a.x, √(a.y² + a.z²))
q =
  (cos(θ/2)·cos(φ/2), cos(θ/2)·sin(φ/2), sin(θ/2)·cos(φ/2), -sin(θ/2)·sin(φ/2))
Si |a| ≈ 0, q reste (1, 0, 0, 0).
*/
void fusion_init(fusion_state *s, vec3 accel)
{
    s->q = quat_set(1.0f, 0.0f, 0.0f, 0.0f);
    s->bias = vec_set(0.0f, 0.0f, 0.0f);
    if (vec_norm(accel) < 1e-6f)
        return;

    float roll = atan2f(-accel.y, -accel.z);
    float pitch = atan2f(accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z));
    float cr = cosf(roll / 2);
    float sr = sinf(roll / 2);
    float cp = cosf(pitch / 2);
    float sp = sinf(pitch / 2);

    s->q = quat_set(cp * cr, cp * sr, sp * cr, -sp * sr);
}

/*
Mahony avec terme intégral (si |a| ≈ 0: gyro + bias, sans correction)
a_n  = a / |a|
haut = q* ⊗ (0, 0, -1) ⊗ q     (le « haut » NED vu depuis la carte)
e    = a_n × haut              (erreur d'orientation)
ω'   = ω + Kp · e + bias
bias = bias + Ki · e · dt      (biais du gyro)
q    = gyro_integrate(q, ω', dt)
*/
void fusion_update(fusion_state *s, vec3 gyro, vec3 accel, float dt)
{
    float norm_accel = vec_norm(accel);
    if (norm_accel < 1e-6f) {
        s->q = gyro_integrate(s->q, vec_add(gyro, s->bias), dt);
        return;
    }
    vec3 a_n = vec_scale(accel, 1.0f / norm_accel);
    vec3 haut = vec_rotate(quat_conj(s->q), (vec3){0.0f, 0.0f, -1.0f});
    vec3 e = vec_cross(a_n, haut);
    vec3 omega_prime = vec_add(vec_add(gyro, vec_scale(e, FUSION_KP)), s->bias);
    s->bias = vec_add(s->bias, vec_scale(vec_scale(e, FUSION_KI), dt));
    s->q = gyro_integrate(s->q, omega_prime, dt);
}
