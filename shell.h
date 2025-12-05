// Shell functions
// J Losh

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target uC:       TM4C123GH6PM
// System Clock:    40 MHz

#ifndef SHELL_H_
#define SHELL_H_

#include "kernel.h"

typedef struct
{
    uint32_t pid;
    char name[16];
    uint8_t state;
    uint32_t sleep;   // if STATE_DELAYED
    uint32_t ticks;   // we can only reuse tcb[i].ticks
    uint8_t cpu;      // will be 0 unless you add accounting
} PS_ROW;

typedef struct
{
    uint8_t count;
    PS_ROW row[MAX_TASKS];
} PS_SNAPSHOT;

typedef struct
{
    uint8_t id;
    uint32_t ownerPid;   // 0 if none
    uint8_t qSize;
    uint32_t qPid[MAX_MUTEX_QUEUE_SIZE];
} MUTEX_ROW;

typedef struct
{
    uint8_t id;
    uint8_t count;
    uint8_t qSize;
    uint32_t qPid[MAX_SEMAPHORE_QUEUE_SIZE];
} SEMA_ROW;

typedef struct
{
    MUTEX_ROW mutex[MAX_MUTEXES];
    SEMA_ROW sema[MAX_SEMAPHORES];
} IPCS_SNAPSHOT;

static PS_SNAPSHOT psSnap;
static IPCS_SNAPSHOT ipcsSnap;

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

void shell(void);
void reboot(void);
void yield(void);
void ps(void);
void ipcs(void);
void kill(uint32_t pid);
void pkill(const char name[]);
void pi(bool on);
void preempt(bool on);
void sched(bool prio_on);
void pidof(const char name[]);
void mallocCmd(uint32_t size);
void freeCmd(uint32_t addr);
static bool strComp(char *strA, char *strB);
static bool onOffBool(const char *s, bool *out);
static bool prioRrToBool(const char *s, bool *prio_on);
void showHeap(void);
void blockRegionTest(void *addr, uint32_t region_size);
void testMpuAccess(void);

#endif
