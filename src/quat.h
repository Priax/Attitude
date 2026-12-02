#ifndef QUAT_H
#define QUAT_H

// arXiv 1711.02508 pour la convention Hamilton: (qw, qv) Carte -> NED

#define PI_F 3.14159265f
#define DEG_TO_RAD (PI_F / 180.0f)

typedef struct vec3D {
    float x;
    float y;
    float z;
} vec3;

typedef struct quaternion {
    float w;
    float x;
    float y;
    float z;
} quat;

quat quat_set(float w, float x, float y, float z);

float quat_norm(quat q);

__attribute__((warn_unused_result)) quat quat_scale(quat q, float k);

__attribute__((warn_unused_result)) quat quat_add(quat a, quat b);

__attribute__((warn_unused_result)) quat quat_mul(quat a, quat b);

quat quat_conj(quat q);

vec3 vec_set(float x, float y, float z);

float vec_norm(vec3 v);

__attribute__((warn_unused_result)) vec3 vec_scale(vec3 v, float k);

__attribute__((warn_unused_result)) vec3 vec_add(vec3 a, vec3 b);

__attribute__((warn_unused_result)) float vec_dot(vec3 a, vec3 b);

__attribute__((warn_unused_result)) vec3 vec_cross(vec3 v1, vec3 v2);

__attribute__((warn_unused_result)) vec3 vec_rotate(quat q, vec3 v);

#endif // !QUAT_H
