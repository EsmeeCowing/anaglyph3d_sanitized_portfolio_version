#ifndef _QUAT_H
#define _QUAT_H

typedef struct {
    float x;
    float y;
    float z;
} vec_t;

typedef struct {
    float a;
    float b;
    float c;
    float d;
} quat_t;

float Q_rsqrt( float number );

float vec_dot(vec_t v1, vec_t v2);

vec_t vec_scale(vec_t v, float scale);

vec_t vec_add(vec_t v1, vec_t v2);

void quat_scale(quat_t *q, float scale);

quat_t make_quat(vec_t axis, float angle);

quat_t quat_mul(quat_t q1, quat_t q2);

vec_t rotate_vec(vec_t v, quat_t q);

#endif