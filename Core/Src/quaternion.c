#include "quaternion.h"

#include <math.h>

void quat_mult(quaternion *out, quaternion a, quaternion b)
{
    *out = (quaternion){
        .s = a.s * b.s - a.i * b.i - a.j * b.j - a.k * b.k,
        .i = a.s * b.i + a.i * b.s + a.j * b.k - a.k * b.j,
        .j = a.s * b.j - a.i * b.k + a.j * b.s + a.k * b.i,
        .k = a.s * b.k + a.i * b.j - a.j * b.i + a.k * b.s
    };
}

void quat_norm(quaternion *q)
{
    const float norm = sqrtf(
        q->s * q->s + q->i * q->i + q->j * q->j + q->k * q->k
    );

    if (norm == 0.0f)
    {
        return;
    }

    const float inv_norm = 1.0f / norm;
    q->s *= inv_norm;
    q->i *= inv_norm;
    q->j *= inv_norm;
    q->k *= inv_norm;
}
