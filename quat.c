#include "quat.h"
#include "assert.h"
#include "strings.h"

#define PI 3.14159265359
#define HALF_PI (PI / 2.0f)
#define TAU (2 * PI)
#define INV_TAU (1.0f / TAU)

// en.wikipedia.org/wiki/Taylor_series#Trigonometric_functions
static float sinf(float x) {
    
    if (x >= 0) x -= TAU * (int)(x * INV_TAU + 0.5f);
    else x -= TAU * (int)(x * INV_TAU - 0.5f);
    
    if (x > HALF_PI) x = PI -x;
    else if (x < -HALF_PI) x = -PI - x;

    float x2 = x*x;

    // sin(x) ~ x - x^3/6 + x^5/120
    return x * (1 + x2 * ((-1.0f/6) + x2 * (1.0f/120)));
}

// en.wikipedia.org/wiki/List_of_trigonometric_identities#Shifts_and_periodicity
static float cosf(float x) {
    return sinf(x + HALF_PI);
}

// Adapted from en.wikipedia.org/wiki/Fast_inverse_square_root#Overview_of_the_code
float Q_rsqrt( float number ) {
	long i;
	float x2 = number * 0.5F;
    float y = number;
	const float threehalfs = 1.5F;
	
    memcpy( &i, &y, sizeof( i ) );
	i  = 0x5f3759df - ( i >> 1 );               // what the fuck?
	memcpy( &y, &i, sizeof( y ) );
    
	y  = y * ( threehalfs - ( x2 * y * y ) );   // 1st iteration
    // y  = y * ( threehalfs - ( x2 * y * y ) );   // 2nd iteration, this can be removed

	return y;
}

float vec_dot(vec_t v1, vec_t v2) {
    return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
}

vec_t vec_scale(vec_t v, float scale) {
    return (vec_t) {
        v.x * scale, 
        v.y * scale, 
        v.z * scale
    };
}

vec_t vec_add(vec_t v1, vec_t v2) {
    return (vec_t) {
        v1.x + v2.x, 
        v1.y + v2.y, 
        v1.z + v2.z
    };
}

static vec_t vec_cross(vec_t v1, vec_t v2) {
    return (vec_t) {
        v1.y * v2.z - v1.z * v2.y,
        v1.z * v2.x - v1.x * v2.z,
        v1.x * v2.y - v1.y * v2.x
    };
}

void quat_scale(quat_t *q, float scale) {
    q->a *= scale;
    q->b *= scale;
    q->c *= scale;
    q->d *= scale;
}

// danceswithcode.net/engineeringnotes/quaternions/quaternions.html
quat_t make_quat(vec_t axis, float angle) {
    // if (angle > PI || angle < -PI) error("angle in make_quat cannot be greater than pi");
    float s = sinf(angle/2);
    return (quat_t) {
        cosf(angle * 0.5f), axis.x * s, axis.y * s, axis.z * s
    };
}

// en.wikipedia.org/wiki/Euler%E2%80%93Rodrigues_formula
quat_t quat_mul(quat_t q1, quat_t q2) {

    return (quat_t) {
        q1.a * q2.a - q1.b * q2.b - q1.c * q2.c - q1.d * q2.d,
        q1.a * q2.b + q2.a * q1.b + q1.c * q2.d - q1.d * q2.c,
        q1.a * q2.c + q2.a * q1.c + q1.d * q2.b - q1.b * q2.d,
        q1.a * q2.d + q2.a * q1.d + q1.b * q2.c - q1.c * q2.b
    };
}

// https://faculty.sites.iastate.edu/jia/files/inline-files/quaternion.pdf#page=4
vec_t rotate_vec(vec_t v, quat_t q) {
    vec_t u = (vec_t) {q.b, q.c, q.d};
    return vec_add(vec_add(vec_scale(v, q.a * q.a - vec_dot(u,u)), 
                           vec_scale(vec_cross(u,v), 2*q.a)),
                           vec_scale(u, 2*vec_dot(u,v))
    );
}
