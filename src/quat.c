#include "quat.h"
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

// |q| = √(qw² + qx² + qy² + qz²)
float quat_norm(quat q)
{
    return sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}

// k · q
quat quat_scale(quat q, float k)
{
    return (quat){q.w * k, q.x * k, q.y * k, q.z * k};
}

// a + b
quat quat_add(quat a, quat b)
{
    return (quat){a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z};
}

quat quat_conj(quat q)
{
    return quat_set(q.w, -q.x, -q.y, -q.z);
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

// k · v
vec3 vec_scale(vec3 v, float k)
{
    return (vec3){v.x * k, v.y * k, v.z * k};
}

// a + b
vec3 vec_add(vec3 a, vec3 b)
{
    return (vec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

float vec_dot(vec3 a, vec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

vec3 vec_cross(vec3 a, vec3 b)
{
    return vec_set(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                   a.x * b.y - a.y * b.x);
}

// passe un vecteur du repère de la carte au repère monde (NED)
vec3 vec_rotate(quat q, vec3 v)
{
    quat p = quat_set(0.0f, v.x, v.y, v.z);
    quat r = quat_mul(quat_mul(q, p), quat_conj(q));
    return vec_set(r.x, r.y, r.z);
}
