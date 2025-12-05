// AnMinh Vuong
// 9/26/25

#ifndef POINTER_ASM_H_
#define POINTER_ASM_H_

#include <stdint.h>
#include <stdbool.h>
#include "kernel.h"

extern uint32_t* getMSP(void);
extern uint32_t* getPSP(void);
extern void usePSP(void);
extern void setPSP(uint32_t *p);
extern void setPrivilege(void);
extern void clearPrivilege(void);
extern uint32_t getStackUsed(void);
extern uint32_t getCONTROL(void);
extern void myPop(void);
extern void myPush(void);
extern void setTMPL(void);
extern void excReturn(void);
extern void start(void *fn);
extern void svc_ipcs(void *out);  // will execute SVC #14
extern void svc_ps(void *out);    // will execute SVC #16
extern uint32_t svcRestartThread(_fn fn); // will executive SVC #17

#endif
