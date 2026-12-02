#ifndef FUSION_H
#define FUSION_H

// zephyr/include/zephyr/drivers/sensor.h. Unités: accelero en m/s^2, gyro en
// rad/s, magneto en gauss

// NED (North, East, Down, x, y, z) repère monde

// arXiv 1711.02508 pour la convention Hamilton: (qw, qv) Carte -> NED

/*axes des capteurs via I3G4250D et LSM303AGR, manuel UM1570
supposé: x vers l'USB USER, y à droite vu du dessus USB vers l'avant, z vers le
dessous de la carte, à vérifier sur la carte*/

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

__attribute__((warn_unused_result)) quat quat_mul(quat a, quat b);

quat quat_divide_by_value(quat q, float len);

vec3 vec_set(float x, float y, float z);

float vec_norm(vec3 v);

__attribute__((warn_unused_result)) quat fusion_step(quat q, vec3 omega,
                                                     float dt);

quat quat_conj(quat q);

__attribute__((warn_unused_result)) vec3 vec_rotate(quat q, vec3 v);

#endif // !FUSION_H
