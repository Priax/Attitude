#include "fusion.h"
#include <math.h>

quat quat_set(float w, float x, float y, float z)
{
    return (quat){w, x, y, z};
}

quat quat_mul(quat a, quat b)
{
    return (quat){
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

quat quat_divide_by_value(quat q, float len)
{
    return (quat){q.w / len, q.x / len, q.y / len, q.z / len};
}

// |q| = √(qw² + qx² + qy² + qz²)
float quat_norm(quat q)
{
    return sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

vec3 vec_set(float x, float y, float z)
{
    return (vec3){x, y, z};
}

// |ω| = √(ωx² + ωy² + ωz²)
float vec_norm(vec3 v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

/*
Pas d'intégration (si |ω| ≈ 0, dq = (1, 0, 0, 0))
θ  = |ω| · dt                       (angle tourné pendant le pas)
dq = (cos(θ/2), sin(θ/2) · ω/|ω|)  (rotation de θ autour de l'axe de ω)
q  = q ⊗ dq
q  = q / |q|
*/
quat fusion_step(quat q, vec3 omega, float dt)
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
    q = quat_divide_by_value(q, norm_q);
    return q;
}

// q* = (w, -x, -y, -z)
quat quat_conj(quat q)
{
    return quat_set(q.w, -q.x, -q.y, -q.z);
}

// Exprime dans le monde (NED) un vecteur mesuré dans le repère de la carte.
// v_NED = q ⊗ (0, v) ⊗ q*
vec3 vec_rotate(quat q, vec3 v)
{
    quat p = quat_set(0.0f, v.x, v.y, v.z);
    quat r = quat_mul(quat_mul(q, p), quat_conj(q));
    return vec_set(r.x, r.y, r.z);
}
