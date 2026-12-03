#ifndef FUSION_H
#define FUSION_H

#include "quat.h"

// zephyr/include/zephyr/drivers/sensor.h. Unités: accelero en m/s^2, gyro en
// rad/s, magneto en gauss

// NED (North, East, Down, x, y, z) repère monde

// axes des capteurs via I3G4250D et LSM303AGR, manuel UM1570

/* Mahony, Hamel et Pflimlin (2008), Nonlinear Complementary Filters on the
 * Special Orthogonal Group */

#define FUSION_KP 1.0f
#define FUSION_KI 0.1f

// gravité en m/s^2, et écart relatif à 1 g au-delà duquel la carte accélère
#define FUSION_G 9.81f
#define FUSION_ACCEL_TOL 0.15f

// borne du biais appris en rad/s, environ 3 fois le biais mesuré sur cette
// carte (0,018 rad/s) pour éviter les pertubations magnétiques
#define FUSION_BIAS_MAX 0.05f

typedef struct fusion_state_s {
    quat q;
    vec3 bias;
} fusion_state;

void fusion_init(fusion_state *s, vec3 accel, vec3 mag);

void fusion_update(fusion_state *s, vec3 gyro, vec3 accel, vec3 mag, float dt);

__attribute__((warn_unused_result)) quat gyro_integrate(quat q, vec3 omega,
                                                        float dt);

__attribute__((warn_unused_result)) quat fusion_step(quat q, vec3 gyro,
                                                     vec3 accel, float dt);

#endif // !FUSION_H
