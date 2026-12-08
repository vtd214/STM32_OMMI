#ifndef QUATERNION_H
#define QUATERNION_H

typedef struct
{
    float s;
    float i;
    float j;
    float k;
} quaternion;

void quat_mult(quaternion *out, quaternion a, quaternion b);
void quat_norm(quaternion *q);

#endif
