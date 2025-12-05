// Shell functions
// J Losh
// AnMinh Vuong
// 10/13/2025

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target uC:       TM4C123GH6PM
// System Clock:    40 MHz

//-----------------------------------------------------------------------------
// Device includes, defines, and assembler directives
//-----------------------------------------------------------------------------

#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <errno.h>

#include "tm4c123gh6pm.h"
#include "shell.h"
#include "wait.h"
#include "clock.h"
#include "gpio.h"
#include "uart0.h"
#include "faults.h"
#include "pointer_asm.h"
#include "mm.h"

// Add header files here for your strings functions, ...

extern allocation memory_map[MAX_ALLOCATIONS];

struct _tcb
{
    uint8_t state;                 // see STATE_ values above
    void *pid;                     // used to uniquely identify thread (add of task fn)
    void *sp;                      // current stack pointer
    void *spInit;                  // initial pointer to stack top
    uint8_t priority;              // 0=highest
    uint8_t currentPriority;       // 0=highest (needed for pi)
    uint32_t ticks;                // ticks until sleep complete
    uint64_t srd;                  // MPU subregion disable bits
    char name[16];                 // name of task used in ps command
    uint8_t mutex;                 // index of the mutex in use or blocking the thread
    uint8_t semaphore;             // index of the semaphore that is blocking the thread
} tcb[MAX_TASKS];

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

void ps(void)
{
    putsUart0("PS called\n");
    svc_ps(&psSnap);

    putsUart0("Name            PID        State     Sleep  Ticks  CPU%\n");

    uint8_t i;
    for (i = 0; i < psSnap.count; i++)
    {
        PS_ROW *p = &psSnap.row[i];

        putsUart0(p->name);
        putsUart0("  ");
        putHex32(p->pid);
        putsUart0("  ");

        switch (p->state)
        {
            case STATE_READY: putsUart0("READY   "); break;
            case STATE_UNRUN: putsUart0("UNRUN   "); break;
            case STATE_DELAYED: putsUart0("SLEEP   "); break;
            case STATE_BLOCKED_MUTEX: putsUart0("MUTEX   "); break;
            case STATE_BLOCKED_SEMAPHORE: putsUart0("SEMA    "); break;
            case STATE_KILLED: putsUart0("KILLED  "); break;
            default: putsUart0("------  "); break;
        }

        char buf[12];

        uintToStr(p->sleep, buf);
        putsUart0(buf);
        putsUart0("   ");
        uintToStr(p->ticks, buf);
        putsUart0(buf);
        putsUart0("   ");
        uintToStr(p->cpu, buf);
        putsUart0(buf);
        putsUart0("\n");
    }
}

void ipcs(void)
{
    svc_ipcs(&ipcsSnap);

    putsUart0("Mutexes:\n");
    uint8_t m;
    for (m = 0; m < MAX_MUTEXES; m++)
    {
        MUTEX_ROW *mx = &ipcsSnap.mutex[m];
        putsUart0(" M"); putHex32(mx->id);
        putsUart0(" owner="); putHex32(mx->ownerPid);
        putsUart0(" queue=[");

        uint8_t q;
        for (q = 0; q < mx->qSize; q++)
        {
            putHex32(mx->qPid[q]);
            if (q + 1 < mx->qSize)
                putsUart0(", ");
        }
        putsUart0("]\n");
    }

    putsUart0("\nSemaphores:\n");
    uint8_t s;
    for (s = 0; s < MAX_SEMAPHORES; s++)
    {
        SEMA_ROW *sm = &ipcsSnap.sema[s];
        putsUart0(" S"); putHex32(sm->id);
        putsUart0(" count=");

        char buf[12];
        uintToStr(sm->count, buf);
        putsUart0(buf);

        putsUart0(" queue=[");
        uint8_t q;
        for (q = 0; q < sm->qSize; q++)
        {
            putHex32(sm->qPid[q]);
            if (q + 1 < sm->qSize)
                putsUart0(", ");
        }
        putsUart0("]\n");
    }

}

void kill(uint32_t pid)
{
    char str[12];
    uintToStr(pid, str);
    putsUart0("PID ");
    putsUart0(str);
    putsUart0(" killed.\n");
    __asm volatile ("   SVC #11");
}

void pkill(const char name[])
{
    putsUart0("Process ");
    putsUart0(name);
    putsUart0(" killed.\n");
    __asm volatile ("   SVC #12");
}

void pi(bool on)
{
    putsUart0(on ? "pi on\n" : "pi off\n");
}

void preempt(bool on)
{
    putsUart0(on ? "preempt on\n" : "preempt off\n");
    __asm volatile ("   SVC #9");
}

void sched(bool prio_on)
{
    putsUart0(prio_on ? "sched prio\n" : "sched rr\n");
    __asm volatile ("   SVC #8");
}

void pidof(const char name[])
{
    putsUart0(name);
    putsUart0(" launched\n");
    __asm volatile ("   SVC #10");
}

void run(const char name[])
{
    if (!name || name[0] == '\0')
    {
        putsUart0("run: missing task name\n");
        return;
    }

    int found = -1;
    int i;
    for (i = 0; i < MAX_TASKS; i++)
    {
        if (tcb[i].state != STATE_INVALID &&
            stringCompare(name, tcb[i].name, false))
        {
            found = i;
            break;
        }
    }

    if (found < 0)
    {
        putsUart0("Unknown task\n");
        return;
    }

    // if task is alive: running, ready, blocked, sleeping
    if (tcb[found].state != STATE_KILLED)
    {
        putsUart0("Task already running\n");
        return;
    }

    restartThread((_fn)tcb[found].pid);
    putsUart0("Task restarted\n");
}

void reboot(void)
{
    putsUart0("Reboot time! B)\n");
    __asm volatile ("   SVC #7");
}

void mallocCmd(uint32_t size)
{
    void *ptr = mallocHeap(size);
    if (ptr)
    {
        putsUart0("Allocated ");
        char sizeStr[12];
        uintToStr(size, sizeStr);
        putsUart0(sizeStr);
        putsUart0(" bytes at ");
        putHex32((uint32_t)ptr);
        putsUart0("\n");
    }
    else
    {
        putsUart0("Malloc failed\n");
    }
    showHeap();
}

void freeCmd(uint32_t addr)
{
    freeHeap((void *)addr);
    putsUart0("Freed block at ");
    putHex32(addr);
    putsUart0("\n");
    showHeap();
}

static bool strComp(char *strA, char *strB)
{
    uint16_t i = 0;
    while (strA[i] != '\0' && strB[i] != '\0')
    {
        if (strA[i] != strB[i])
        {
            return false;
        }
        i++;
    }
    return (strA[i] == '\0' && strB[i] == '\0');
}

// used in priority inheritance to set bool
static bool onOffBool(const char *s, bool *out)
{
    if (!s)
    {
        return false;
    }

    if (strComp(s, "on"))
    {
        *out = true;
        return true;
    }

    if (strComp(s, "off"))
    {
        *out = false;
        return true;
    }

    return false;
}

// used for scheduler
static bool prioRrToBool(const char *s, bool *prio_on)
{
    if (!s)
    {
        return false;
    }

    if (strComp(s, "prio"))
    {
        *prio_on = true;
        return true;
    }

    if (strComp(s, "rr"))
    {
        *prio_on = false;
        return true;
    }

    return false;
}

void showHeap(void)
{
    putsUart0("Start Addr   Size    Allocated  PID\n");

    int i;
    for (i = 0; i < MAX_ALLOCATIONS; i++)
    {
        if (memory_map[i].start != 0)
        {
            // Print start address
            putHex32((uint32_t)memory_map[i].start);
            putsUart0("   ");

            // Print size
            char sizeStr[12];
            uintToStr(memory_map[i].length, sizeStr);
            putsUart0(sizeStr);
            putsUart0("   ");

            // Print "yes"
            putsUart0("yes   ");

            // Print PID
            char pidStr[12];
            //uintToStr(memory_map[i].pid, pidStr);
            //putsUart0(pidStr);
        }
        else
        {
            // If slot is empty, just mark as not allocated
            putsUart0("----          0       no     -");
        }
        putsUart0("\n");
    }
}

void blockRegionTest(void *addr, uint32_t region_size)
{
    uint32_t a = (uint32_t)addr;

    // compute size code
    int size_code = -1;
    int N;
    for (N = 4; N <= 17; ++N)
    {
        if ((1u << (N + 1)) == region_size)
        {
            size_code = N;
            break;
        }
    }
    if (size_code < 0)
    {
        putsUart0("Invalid region size\n");
        return;
    }

    // align base to region size
    uint32_t base = a & ~(region_size - 1u);

    uint32_t psp = (uint32_t)getPSP();
    uint32_t msp = (uint32_t)getMSP();
    if ((psp >= base && psp < base + region_size) || (msp >= base && msp < base + region_size))
    {
        putsUart0("Refusing: region overlaps stack\n");
        return;
    }

    putsUart0("\nSetting MPU region for no-access test...\n");

    // disable MPU
    NVIC_MPU_CTRL_R &= ~NVIC_MPU_CTRL_ENABLE;
    __asm volatile("    dsb");
    __asm volatile("    isb");

    // program region 7 as no-access window
    NVIC_MPU_NUMBER_R = 7;
    NVIC_MPU_BASE_R   = base;
    NVIC_MPU_ATTR_R   = (1u << 0)               // ENABLE
                      | (size_code << 1)        // region size
                      | (0u << 24)              // AP=0 (no access)
                      | (1u << 28);             // XN = true (no execute)

    NVIC_MPU_CTRL_R = NVIC_MPU_CTRL_ENABLE | NVIC_MPU_CTRL_PRIVDEFEN;
    __asm volatile("dsb");
    __asm volatile("isb");

    // drop to unprivileged and attempt invalid write
    setPrivilege();
    volatile uint32_t *p = (volatile uint32_t *)a;
    putsUart0("Attempting write to blocked address...\n");
    *p = 0xDEADBEEFu;

    putsUart0("\nFault did not occur :((((\n");
    clearPrivilege();
}

void testMpuAccess(void)
{
    putsUart0("\n Testing MPU Access...\n");

    int i;
    for (i = 0; i < MAX_ALLOCATIONS; i++)
    {
        memory_map[i].start = 0;
        memory_map[i].length = 0;
        //memory_map[i].pid = 0;
    }
    subregions = 0x000000FFFFFFFFFFULL;   // reset all 40 bits to free

    uint32_t sizes[] = {1024, 512, 1536, 1024, 1024, 1024, 1024, 512, 4096};
    void *ptrs[MAX_ALLOCATIONS + 2] = {0};

    // allocate
    for (i = 0; i < 9; i++)
    {
        void *p = mallocHeap(sizes[i]);
        ptrs[i] = p;

        putsUart0("malloc(");
        char buf[12];
        uintToStr(sizes[i], buf);
        putsUart0(buf);
        putsUart0(") -> ");

        if (p)
        {
            putHex32((uint32_t)p);
            putsUart0("\n");
        }
        else
        {
            putsUart0("FAILED\n");
        }
    }

    putsUart0("\nHeap after allocations:\n");
    showHeap();

    // free blocks to simulate fragmentation
    putsUart0("\nFreeing blocks 1 and 3...\n");
    if (ptrs[1]) freeHeap(ptrs[1]);
    if (ptrs[3]) freeHeap(ptrs[3]);

    showHeap();

    // reusing free blocks
    putsUart0("\nAllocating 512 after frees...\n");
    void *reuse = mallocHeap(512);
    if (reuse)
    {
        putsUart0("Reused block at ");
        putHex32((uint32_t)reuse);
        putsUart0("\n");
    }
    else
    {
        putsUart0("Cannot reuse\n");
    }

    showHeap();

    putsUart0("Triggering MPU fault on freed region...\n");

    if (ptrs[1])
    {
        blockRegionTest(ptrs[1], 1024u);  // block and trigger fault on freed region
    }
    else
    {
        putsUart0("No valid freed block to test.\n");
    }
}

// REQUIRED: add processing for the shell commands through the UART here
void shell(void)
{
    USER_DATA data;

    while (true)
    {
        putsUart0("> ");

        getsUart0(&data); // non-blocking / yields while waiting
        parseFields(&data);

        bool valid = false;

        if (isCommand(&data, "ps", 0))
        {
            ps();
            valid = true;
        }
        else if (isCommand(&data, "ipcs", 0))
        {
            ipcs();
            valid = true;
        }
        else if (isCommand(&data, "kill", 1))
        {
            kill((uint32_t)getFieldInteger(&data,1));
            valid = true;
        }
        else if (isCommand(&data, "pkill", 1))
        {
            pkill(getFieldString(&data,1));
            valid = true;
        }
        else if (isCommand(&data, "pi", 1))
        {
            bool on;
            if (onOffBool(getFieldString(&data,1), &on))
            {
                pi(on);
                valid = true;
            }
        }
        else if (isCommand(&data, "preempt", 1))
        {
            bool on;
            if (onOffBool(getFieldString(&data,1), &on))
            {
                preempt(on);
                valid = true;
            }
        }
        else if (isCommand(&data, "sched", 1))
        {
            bool prio_on;
            if (prioRrToBool(getFieldString(&data,1), &prio_on))
            {
                sched(prio_on);
                valid = true;
            }
        }
        else if (isCommand(&data, "pidof", 1))
        {
            pidof(getFieldString(&data,1));
            valid = true;
        }
        else if (isCommand(&data, "run", 1))
        {
            run(getFieldString(&data,1));
            valid = true;
        }
        else if (isCommand(&data, "reboot", 0))
        {
            reboot();
            valid = true;
        }
        else if (isCommand(&data, "showheap", 0))
        {
            showHeap();
            valid = true;
        }
        else if (isCommand(&data, "malloc", 1))
        {
            uint32_t size = (uint32_t)getFieldInteger(&data, 1);
            mallocCmd(size);
            valid = true;
        }
        else if (isCommand(&data, "free", 1))
        {
            uint32_t addr = (uint32_t)getFieldInteger(&data, 1);
            freeCmd(addr);
            valid = true;
        }
        else if (isCommand(&data, "testmpu", 0))
        {
            testMpuAccess();
            valid = true;
        }

        if (!valid)
            putsUart0("Invalid command\n");
    }
}
