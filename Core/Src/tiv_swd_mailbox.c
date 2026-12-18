#include "tiv_swd_mailbox.h"
#include <stddef.h>
_Static_assert(sizeof(tiv_swd_mailbox_t)==40, "mailbox ABI");
_Static_assert(offsetof(tiv_swd_mailbox_t,v)==16, "mailbox ABI");
volatile tiv_swd_mailbox_t tiv_swd_mailbox = {0x54495632u,1u,0u,0u,{0}};
static inline void barrier(void) {
#if defined(__arm__) || defined(__thumb__)
    __asm__ volatile("dmb" ::: "memory");
#elif defined(__GNUC__)
    __asm__ volatile("" ::: "memory");
#endif
}
void tiv_swd_publish(uint32_t t_ms, const float a[3], const float w[3]) {
    uint32_t next=tiv_swd_mailbox.seq+1u;
    tiv_swd_mailbox.seq=next;
    barrier();
    tiv_swd_mailbox.t_ms=t_ms;
    for (unsigned i=0;i<3;i++){
        tiv_swd_mailbox.v[i]=a[i];
        tiv_swd_mailbox.v[i+3]=w[i];
    }
    barrier();
    tiv_swd_mailbox.seq=next+1u;
}
