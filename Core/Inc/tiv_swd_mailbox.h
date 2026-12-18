#ifndef TIV_SWD_MAILBOX_H
#define TIV_SWD_MAILBOX_H
#include <stdint.h>
typedef struct {
    uint32_t magic, version, seq, t_ms;
    float v[6];
} tiv_swd_mailbox_t;
extern volatile tiv_swd_mailbox_t tiv_swd_mailbox;
/* One producer only; call after reading BMI088, before correction/filter. SI units. */
void tiv_swd_publish(uint32_t t_ms, const float accel[3], const float gyro[3]);
#endif
