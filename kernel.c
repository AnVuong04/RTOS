// Kernel functions
// J Losh
// AnMinh Vuong

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target uC:       TM4C123GH6PM
// System Clock:    40 MHz

//-----------------------------------------------------------------------------
// Device includes, defines, and assembler directives
//-----------------------------------------------------------------------------

#include <stdint.h>
#include "tm4c123gh6pm.h"
#include "mm.h"
#include "kernel.h"
#include "tasks.h"
#include "gpio.h"
#include "uart0.h"
#include "pointer_asm.h"
#include "shell.h"

//-----------------------------------------------------------------------------
// RTOS Defines and Kernel Variables
//-----------------------------------------------------------------------------

/*
// mutex
typedef struct _mutex
{
    bool lock;
    uint8_t queueSize;
    uint8_t processQueue[MAX_MUTEX_QUEUE_SIZE];
    uint8_t lockedBy;
} mutex;
mutex mutexes[MAX_MUTEXES];

// semaphore
typedef struct _semaphore
{
    uint8_t count;
    uint8_t queueSize;
    uint8_t processQueue[MAX_SEMAPHORE_QUEUE_SIZE];
} semaphore;
semaphore semaphores[MAX_SEMAPHORES];
*/

// task states
#define STATE_INVALID           0 // no task
#define STATE_UNRUN             1 // task has never been run
#define STATE_READY             2 // has run, can resume at any time
#define STATE_DELAYED           3 // has run, but now awaiting timer
#define STATE_BLOCKED_SEMAPHORE 4 // has run, but now blocked by semaphore
#define STATE_BLOCKED_MUTEX     5 // has run, but now blocked by mutex
#define STATE_KILLED            6 // task has been killed


// task
uint8_t taskCurrent = 0;          // index of last dispatched task
uint8_t taskCount = 0;            // total number of valid tasks

// control
bool priorityScheduler = true;    // priority (true) or round-robin (false)
bool priorityInheritance = false; // priority inheritance for mutexes
bool preemption = false;          // preemption (true) or cooperative (false)

// tcb
#define NUM_PRIORITIES   8
uint32_t taskStackBytes[MAX_TASKS];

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

extern allocation memory_map[MAX_ALLOCATIONS];

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

bool initMutex(uint8_t mutex)
{
    bool ok = (mutex < MAX_MUTEXES);
    if (ok)
    {
        mutexes[mutex].lock = false;
        mutexes[mutex].lockedBy = 0;
    }
    return ok;
}

bool initSemaphore(uint8_t semaphore, uint8_t count)
{
    bool ok = (semaphore < MAX_SEMAPHORES);
    {
        semaphores[semaphore].count = count;
    }
    return ok;
}

// initialize systick for 1ms system timer
void initRtos(void)
{
    uint8_t i;
    // no tasks running
    taskCount = 0;
    // clear out tcb records
    for (i = 0; i < MAX_TASKS; i++)
    {
        tcb[i].state = STATE_INVALID;
        tcb[i].pid = 0;
    }

    // sysTick
    NVIC_ST_CTRL_R = 0; // disable

    NVIC_ST_CTRL_R |= NVIC_ST_CTRL_CLK_SRC | NVIC_ST_CTRL_INTEN; // sys clock

    NVIC_ST_RELOAD_R = 40000;   // 1ms

    NVIC_ST_CTRL_R |= NVIC_ST_CTRL_ENABLE; // enable sysTick

    putsUart0("&tcb[0]      = "); putHex32((uint32_t)&tcb[0]); putsUart0("\n");
    putsUart0("&mutexes[0]  = "); putHex32((uint32_t)&mutexes[0]); putsUart0("\n");
    putsUart0("&semaphores[0]= "); putHex32((uint32_t)&semaphores[0]); putsUart0("\n");

    putsUart0("&taskCurrent = "); putHex32((uint32_t)&taskCurrent); putsUart0("\n");
    putsUart0("&taskCount   = "); putHex32((uint32_t)&taskCount); putsUart0("\n");
}

// Implement prioritization to NUM_PRIORITIES
uint8_t rtosScheduler(void)
{
    static uint8_t lastIndex = 0xFF; // wraps to 0 on first increment
    static uint8_t lastRunByPrio[NUM_PRIORITIES] = {0};

    // PRIORITY
    if (priorityScheduler)
    {

        // 0 is highest, 7 is lowest.
        uint8_t pr;
        for (pr = 0; pr < NUM_PRIORITIES; pr++)
        {
            // starting index for this priority level
            uint8_t start = lastRunByPrio[pr];
            uint8_t n;
            for (n = 0; n < MAX_TASKS; n++)
            {
                uint8_t tid = start + 1;
                if (tid >= MAX_TASKS)
                {
                    tid = 0;
                }

                // task matches priority
                if (tcb[tid].priority == pr && (tcb[tid].state == STATE_READY || tcb[tid].state == STATE_UNRUN))
                {
                    lastRunByPrio[pr] = tid;    // remember last
                    return tid;                 // found next task
                }

                start = tid; // move to next candidate
            }
        }

        return 0;
    }

    // ROUND ROBIN
    bool ok;
    static uint8_t task = 0xFF;
    ok = false;
    while (!ok)
    {
        task++;
        if (task >= MAX_TASKS)
            task = 0;
        ok = (tcb[task].state == STATE_READY || tcb[task].state == STATE_UNRUN);
    }
    return task;
}

// modify this function to start the operating system
// by calling scheduler, set srd bits, setting PSP, ASP bit, call fn with fn add in R0
// fn set TMPL bit, and PC <= fn
void startRtos(void)
{

    taskCurrent = rtosScheduler();

    putHex32(NVIC_MPU_CTRL_R);
    putsUart0(" MPU_CTRL\n");
    NVIC_MPU_NUMBER_R = 0; putHex32(NVIC_MPU_ATTR_R); putsUart0(" R0_ATTR\n");
    NVIC_MPU_NUMBER_R = 1; putHex32(NVIC_MPU_ATTR_R); putsUart0(" R1_ATTR\n");
    NVIC_MPU_NUMBER_R = 2; putHex32(NVIC_MPU_ATTR_R); putsUart0(" R2_ATTR\n");
    NVIC_MPU_NUMBER_R = 3; putHex32(NVIC_MPU_ATTR_R); putsUart0(" R3_ATTR\n");
    if (tcb[taskCurrent].state == STATE_UNRUN)
    {
        tcb[taskCurrent].state = STATE_READY;
    }

    // Switch thread-mode stack to PSP and apply its SRAM window
    setPSP((uint32_t*)tcb[taskCurrent].sp);
    usePSP();

    applySramAccessMask(tcb[taskCurrent].srd);

    //setPrivilege(); // Set unpriv

    putsUart0("startRtos: launching ");
    putsUart0(tcb[taskCurrent].name);
    putsUart0(" pid=");
    putHex32((uint32_t)tcb[taskCurrent].pid);
    putsUart0(" srd=");
    putHex32((uint32_t)(tcb[taskCurrent].srd & 0xFFFFFFFF));
    putsUart0("\n");

    putsUart0("CONTROL="); putHex32(getCONTROL()); putsUart0("\n"); // should be at 0x2

    start(tcb[taskCurrent].pid);

    while (1) { }
}


// add task if room in task list
// store the thread name
// allocate stack space and store top of stack in sp and spInit
// set the srd bits based on the memory allocation
bool createThread(_fn fn, const char name[], uint8_t priority, uint32_t stackBytes)
{
    bool ok = false;
    uint8_t i = 0;
    bool found = false;
    if (taskCount < MAX_TASKS)
    {
        // make sure fn not already in list (prevent reentrancy)
        while (!found && (i < MAX_TASKS))
        {
            found = (tcb[i++].pid ==  fn);
        }
        if (!found)
        {
            // find first available tcb record
            i = 0;
            while (tcb[i].state != STATE_INVALID && i < MAX_TASKS) {i++;}
            if (i < MAX_TASKS)
            {

                tcb[i].state = STATE_UNRUN;
                tcb[i].pid = fn;
                tcb[i].priority = priority;
                tcb[i].currentPriority = priority;
                tcb[i].mutex = 0xFF;
                tcb[i].semaphore = 0xFF;
                tcb[i].ticks = 0;
                //tcb[i].srd = 0;
                tcb[i].srd = createNoAccessMask();
                tcb[i].sp = 0;

                // task name
                stringCopy(tcb[i].name, name, sizeof(tcb[i].name) - 1);

                // allocate stack space
                void *stackBase = mallocHeap(stackBytes);
                if (stackBase == NULL)
                {
                    return false;
                }

                taskStackBytes[i] = stackBytes;

                // DEBUG: Check if heap address is in valid SRAM range
                char buf[20];
                putsUart0("Allocated stack at: ");
                uintToStringHex(buf, (uint32_t)stackBase);
                putsUart0(buf);
                if ((uint32_t)stackBase >= 0x20000000 && (uint32_t)stackBase < 0x20008000) {
                    putsUart0(" (valid SRAM)\n");
                } else {
                    putsUart0(" (INVALID! Not in SRAM!)\n");
                }

                // MPU SRD fields based on allocation
                tcb[i].srd = 0x000000FFFFFFFFFF;
                addSramAccessWindow(&(tcb[i].srd), stackBase, stackBytes);

                // move SP to top of allocated stack
                uint32_t *sp = (uint32_t *)((uint32_t)stackBase + stackBytes);
                //sp = (uint32_t *)((uint32_t)sp & ~0x7); // assure alignment

                /*
                // hardware registers: xPSR, PC, LR, R12, R3-R0, then software
                *(--sp) = 0x01000000;   // xPSR (Thumb bit)
                *(--sp) = (uint32_t)fn; // PC = task entry point
                *(--sp) = 0xFFFFFFFD;   // LR (return to thread mode via PSP)
                *(--sp) = 0xCCCCCCCC;   // R12 (debug pattern)
                *(--sp) = 0x33333333;   // R3
                *(--sp) = 0x22222222;   // R2
                *(--sp) = 0x11111111;   // R1
                *(--sp) = 0x00000000;    // R0
                *(--sp) = 0xFFFFFFFD;   // LR
                *(--sp) = 0x44444444;   // R11
                *(--sp) = 0x55555555;   // R10
                *(--sp) = 0x66666666;   // R9
                *(--sp) = 0x77777777;   // R8
                *(--sp) = 0x88888888;   // R7
                *(--sp) = 0x99999999;   // R6
                *(--sp) = 0xAAAAAAAA;   // R5
                *(--sp) = 0xBBBBBBBB;   // R4
                */

                // save working SP
                tcb[i].sp = sp;
                tcb[i].spInit = sp;

                // increment task count
                taskCount++;
                ok = true;
            }
        }
    }

    return ok;
}

// modify this function to kill a thread
// free memory, remove any pending semaphore waiting,
//           unlock any mutexes, mark state as killed
void killThread(_fn fn)
{

    __asm volatile ("   SVC #18");

    /*
    int idx = -1;

    int i;
    for (i = 0; i < MAX_TASKS; i++)
    {
        if (tcb[i].state != STATE_INVALID && tcb[i].pid == (void*)fn)
        {
            idx = i;
            break;
        }
    }
    if (idx < 0)
    {
        return;
    }

    tcb[idx].state = STATE_KILLED;

    // remove from sema queue
    int s;
    for (s = 0; s < MAX_SEMAPHORES; s++)
    {
        int q;
        for (q = 0; q < semaphores[s].queueSize; q++)
        {
            if (semaphores[s].processQueue[q] == (uint8_t)idx)
            {
                int k;
                for (k = q; k < semaphores[s].queueSize - 1; k++)
                {
                    semaphores[s].processQueue[k] = semaphores[s].processQueue[k + 1];
                }

                semaphores[s].queueSize--;
                if (semaphores[s].queueSize < MAX_SEMAPHORE_QUEUE_SIZE)
                {
                    semaphores[s].processQueue[semaphores[s].queueSize] = 0xFF;
                }

                break;

            }

        }
    }

    // remove from mutex queue
    int m;
    for (m = 0; m < MAX_MUTEXES; m++)
    {
        // if waiting in queue, remove it
        int q;
        for (q = 0; q < mutexes[m].queueSize; q++)
        {
            if (mutexes[m].processQueue[q] == (uint8_t)idx)
            {
                int k;
                for (k = q; k < mutexes[m].queueSize - 1; k++)
                {
                    mutexes[m].processQueue[k] = mutexes[m].processQueue[k + 1];
                }

                mutexes[m].queueSize--;
                if (mutexes[m].queueSize < MAX_MUTEX_QUEUE_SIZE)
                {
                    mutexes[m].processQueue[mutexes[m].queueSize] = 0xFF;
                }

                break;

            }
        }

        // transfer or unlock if mutex owned
        if (mutexes[m].lockedBy == (uint8_t)idx)
        {
            // restore base priority if PI is enabled
            tcb[idx].currentPriority = tcb[idx].priority;

            if (mutexes[m].queueSize > 0)
            {
                uint8_t next = mutexes[m].processQueue[0];
                mutexes[m].lockedBy = next;
                tcb[next].state = STATE_READY;
                tcb[next].mutex = (uint8_t)m;

                int k;
                for (k = 0; k < mutexes[m].queueSize - 1; k++)
                {
                    mutexes[m].processQueue[k] = mutexes[m].processQueue[k + 1];
                }

                mutexes[m].queueSize--;
                if (mutexes[m].queueSize < MAX_MUTEX_QUEUE_SIZE)
                {
                    mutexes[m].processQueue[mutexes[m].queueSize] = 0xFF;
                }
            }
            else
            {
                mutexes[m].lock = false;
                mutexes[m].lockedBy = 0xFF;
            }
        }
    }

    if ((uint8_t)idx == taskCurrent)
    {
        tcb[idx].state = STATE_KILLED;
        NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
        return;
    }

    if (tcb[idx].spInit != NULL)
    {
        freeHeap(tcb[idx].spInit);
    }

    tcb[idx].state = STATE_INVALID;
    tcb[idx].pid = 0;
    tcb[idx].sp = 0;
    tcb[idx].spInit = 0;
    tcb[idx].srd = 0;
    tcb[idx].mutex = 0xFF;
    tcb[idx].semaphore = 0xFF;
    tcb[idx].name[0] = '\0';

    if (taskCount > 0)
    {
        taskCount--;
    }

    */
}

// modify this function to restart a thread, including creating a stack
void restartThread(_fn fn)
{
    /*
    int idx = -1;

    int i;
    for (i = 0; i < MAX_TASKS; i++)
    {
        if (tcb[i].pid == (void*)fn)
        {
            idx = i;
            break;
        }
    }
    if (idx < 0)
    {
        return;
    }

    // reset the thread's state
    tcb[idx].state = STATE_UNRUN;
    tcb[idx].ticks = 0;
    tcb[idx].currentPriority = tcb[idx].priority;

    // rebuild the initial stack frame at existing stack pointer
    uint32_t *sp = (uint32_t*)tcb[idx].spInit;

    *(--sp) = 0x01000000;       // xPSR
    *(--sp) = (uint32_t)fn;     // PC
    *(--sp) = 0xFFFFFFFD;       // LR
    *(--sp) = 0xCCCCCCCC;       // R12
    *(--sp) = 0x33333333;       // R3
    *(--sp) = 0x22222222;       // R2
    *(--sp) = 0x11111111;       // R1
    *(--sp) = 0x00000000;       // R0

    *(--sp) = 0x44444444;       // R11
    *(--sp) = 0x55555555;       // R10
    *(--sp) = 0x66666666;       // R9
    *(--sp) = 0x77777777;       // R8
    *(--sp) = 0x88888888;       // R7
    *(--sp) = 0x99999999;       // R6
    *(--sp) = 0xAAAAAAAA;       // R5
    *(--sp) = 0xBBBBBBBB;       // R4

    tcb[idx].sp = sp;
    tcb[idx].spInit = sp;

    // sched to pick new thread
    NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
    */

    svcRestartThread(fn);

}

// modify this function to set a thread priority
void setThreadPriority(_fn fn, uint8_t priority)
{
    /*
    // range for priorities
    if (priority >= NUM_PRIORITIES)
    {
        priority = NUM_PRIORITIES - 1;
    }

    int idx = -1;

    // locate the thread by PID
    int i;
    for (i = 0; i < MAX_TASKS; i++)
    {
        if (tcb[i].state != STATE_INVALID && tcb[i].pid == (void*)fn)
        {
            idx = i;
            break;
        }
    }

    // thread not found
    if (idx < 0)
    {
        return;
    }

    // update the base priority
    tcb[idx].priority = priority;

    // if no priority inheritance, update currentPriority
    if (!priorityInheritance)
    {
        tcb[idx].currentPriority = priority;
    }

    // checks current task for scheduling
    if (idx == taskCurrent)
    {
        NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
    }
    */
    __asm volatile ("   SVC #19");
}

// modify this function to yield execution back to scheduler using pendsv
void yield(void)
{
    __asm volatile ("    SVC #1"); // pendsv trigger
}

// modify this function to support 1ms system timer
// execution yielded back to scheduler until time elapses using pendsv
void sleep(uint32_t tick)
{
    __asm volatile ("    SVC #2"); // Sleep proc
}

// modify this function to wait a semaphore using pendsv
void wait(int8_t semaphore)
{
    __asm volatile ("    SVC #5"); // Wait Semaphore
}

// modify this function to signal a semaphore is available using pendsv
void post(int8_t semaphore)
{
    __asm volatile ("    SVC #6"); // Post Semaphore
}

// modify this function to lock a mutex using pendsv
void lock(int8_t mutex)
{
    __asm volatile ("    SVC #3"); // Lock Mutex
}

// modify this function to unlock a mutex using pendsv
void unlock(int8_t mutex)
{
    __asm volatile ("    SVC #4"); // Unlock Mutuex
}

// modify this function to add support for the system timer
// in preemptive code, add code to request task switch
void systickIsr(void)
{

    uint8_t i;
    // system timer support
    for (i = 0; i < MAX_TASKS; i++)
    {
        if (tcb[i].ticks > 0)
        {
            tcb[i].ticks--;

            if (tcb[i].ticks == 0)
            {
                if (tcb[i].state != STATE_BLOCKED_MUTEX &&
                    tcb[i].state != STATE_BLOCKED_SEMAPHORE &&
                    tcb[i].state != STATE_KILLED)
                {
                    tcb[i].state = STATE_READY;
                }
            }
        }
    }

    // preemption
    if (preemption)
    {
        // trigger pendSV for context switch
        NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
    }
}

// in coop and preemptive, modify this function to add support for task switching
// process UNRUN and READY tasks differently __attribute__((naked))
void pendSvIsr(void)
{
    NVIC_INT_CTRL_R |= NVIC_INT_CTRL_UNPEND_SV;

    if (NVIC_FAULT_STAT_R & (NVIC_FAULT_STAT_IERR | NVIC_FAULT_STAT_DERR))
    {
        NVIC_FAULT_STAT_R = NVIC_FAULT_STAT_IERR | NVIC_FAULT_STAT_DERR | NVIC_FAULT_STAT_MMARV;
        NVIC_SYS_HND_CTRL_R &= ~NVIC_SYS_HND_CTRL_MEMP;
        tcb[taskCurrent].state = STATE_KILLED;
    }
    else if (NVIC_FAULT_STAT_R)
    {
        while (1);
    }

    if (tcb[taskCurrent].state == STATE_KILLED)
    {
        if (tcb[taskCurrent].spInit != NULL)
        {
            freeHeap(tcb[taskCurrent].spInit);
        }

        tcb[taskCurrent].state = STATE_INVALID;
        tcb[taskCurrent].pid = 0;
        tcb[taskCurrent].sp = 0;
        tcb[taskCurrent].spInit = 0;
        tcb[taskCurrent].srd = 0;
        tcb[taskCurrent].mutex = 0xFF;
        tcb[taskCurrent].semaphore = 0xFF;
        tcb[taskCurrent].name[0] = '\0';

        if (taskCount)
            taskCount--;

        taskCurrent = rtosScheduler();

        // build initial frames if unrun
        if (tcb[taskCurrent].state == STATE_UNRUN)
        {
            uint32_t *sp = (uint32_t*)tcb[taskCurrent].sp;

            // HW frame
            sp -= 8;
            sp[7] = 0x01000000;
            sp[6] = (uint32_t)tcb[taskCurrent].pid;
            sp[5] = 0x00000000;
            sp[4] = 0x0000000C;
            sp[3] = 0x00000003;
            sp[2] = 0x00000002;
            sp[1] = 0x00000001;
            sp[0] = 0x00000000;

            // SW frame
            sp -= 9;
            sp[0] = 0xFFFFFFFD;
            sp[1] = 0x0000000B;
            sp[2] = 0x0000000A;
            sp[3] = 0x00000009;
            sp[4] = 0x00000008;
            sp[5] = 0x00000007;
            sp[6] = 0x00000006;
            sp[7] = 0x00000005;
            sp[8] = 0x00000004;

            tcb[taskCurrent].sp = sp;
            tcb[taskCurrent].state = STATE_READY;
        }

        applySramAccessMask(tcb[taskCurrent].srd);
        setPSP((uint32_t*)tcb[taskCurrent].sp);
        myPop();
        return;
    }

    myPush();
    tcb[taskCurrent].sp = (void*)getPSP();

    taskCurrent = rtosScheduler();

    if (tcb[taskCurrent].state == STATE_UNRUN)
    {
        uint32_t *sp = (uint32_t*)tcb[taskCurrent].sp;

        // HW frame
        sp -= 8;
        sp[7] = 0x01000000;
        sp[6] = (uint32_t)tcb[taskCurrent].pid;
        sp[5] = 0x00000000;
        sp[4] = 0x0000000C;
        sp[3] = 0x00000003;
        sp[2] = 0x00000002;
        sp[1] = 0x00000001;
        sp[0] = 0x00000000;

        // SW frame for pop
        sp -= 9;
        sp[0] = 0xFFFFFFFD;
        sp[1] = 0x0000000B;
        sp[2] = 0x0000000A;
        sp[3] = 0x00000009;
        sp[4] = 0x00000008;
        sp[5] = 0x00000007;
        sp[6] = 0x00000006;
        sp[7] = 0x00000005;
        sp[8] = 0x00000004;

        tcb[taskCurrent].sp = sp;
        tcb[taskCurrent].state = STATE_READY;
    }

    applySramAccessMask(tcb[taskCurrent].srd);
    setPSP((uint32_t*)tcb[taskCurrent].sp);
    myPop();

}

// modify this function to add support for the service call
// in preemptive code, add code to handle synchronization primitives
void svCallIsr(void)
{

    // PSP frame: R0,R1,R2,R3,R12,LR,PC,xPSR
    uint32_t *psp = getPSP();
    uint32_t pc = psp[6];

    // read opcode at PC - 2
    uint8_t *inst = ((uint8_t *)(pc - 2));
    uint8_t svcNum = inst[0];

    switch (svcNum)
    {
        // START
        case 0:
        {
            // enable MPU with default region for privileged
       //     NVIC_MPU_CTRL_R |= NVIC_MPU_CTRL_ENABLE | NVIC_MPU_CTRL_PRIVDEFEN;

            //taskCurrent = rtosScheduler();
         //   setPSP((uint32_t *)tcb[taskCurrent].sp);

         //   applySramAccessMask(tcb[taskCurrent].srd);

            //uint32_t *sp = (uint32_t *)tcb[taskCurrent].sp;
            //sp += 8;  // skip 8 hw reg
            //setPSP(sp);

            //myPop();
            //NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
            break;
        }

        // REQUEST PENDSV
        case 1:
        {
            NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
            break;
        }

        // SLEEP
        case 2:
        {
            uint32_t ticks = psp[0];
            tcb[taskCurrent].ticks = ticks;
            tcb[taskCurrent].state = STATE_DELAYED;

            NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
            break;
        }

        // MUTEX LOCK
        case 3:
        {
            uint8_t mid = (uint8_t)psp[0];

            if (mid >= MAX_MUTEXES)
            {
                break;
            }

            if (!mutexes[mid].lock)
            {
                mutexes[mid].lock = true;
                mutexes[mid].lockedBy = taskCurrent;
                tcb[taskCurrent].mutex = mid;
            }
            else
            {

                if (priorityInheritance)
                {
                    uint8_t owner = mutexes[mid].lockedBy;
                    if (tcb[taskCurrent].currentPriority < tcb[owner].currentPriority)
                    {
                        tcb[owner].currentPriority = tcb[taskCurrent].currentPriority;
                    }
                }

                tcb[taskCurrent].state = STATE_BLOCKED_MUTEX;
                tcb[taskCurrent].mutex = mid;

                // enqueue
                if (mutexes[mid].queueSize < MAX_MUTEX_QUEUE_SIZE)
                {
                    mutexes[mid].processQueue[mutexes[mid].queueSize++] = taskCurrent;
                }

                NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
            }

            break;

        }

        // MUTEX UNLOCK
        case 4:
        {
            uint8_t mid = (uint8_t)psp[0];

            if (mid >= MAX_MUTEXES)
            {
                break;
            }

            // only owner can unlock
            if (mutexes[mid].lockedBy == taskCurrent)
            {
                if (mutexes[mid].queueSize > 0)
                {
                    // wake next
                    uint8_t next = mutexes[mid].processQueue[0];
                    tcb[next].state = STATE_READY;
                    mutexes[mid].lockedBy = next;

                    // shift queue left
                    int i;
                    for (i = 1; i < mutexes[mid].queueSize; i++)
                    {
                        mutexes[mid].processQueue[i - 1] = mutexes[mid].processQueue[i];
                    }

                    mutexes[mid].queueSize--;
                    mutexes[mid].processQueue[mutexes[mid].queueSize] = 0xFF;
                }
                else
                {
                    mutexes[mid].lock = false;
                    mutexes[mid].lockedBy = 0xFF;
                }

                tcb[taskCurrent].mutex = 0xFF;
            }
            else
            {
                // not owner
                NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
            }

            break;

        }

        // SEMA WAIT
        case 5:
        {
            uint8_t sid = (uint8_t)psp[0];

            if (sid >= MAX_SEMAPHORES)
            {
                break;
            }

            if (semaphores[sid].count > 0)
            {
                    semaphores[sid].count--;
            }
            else
            {
                tcb[taskCurrent].state = STATE_BLOCKED_SEMAPHORE;
                tcb[taskCurrent].semaphore = sid;

                if (semaphores[sid].queueSize < MAX_SEMAPHORE_QUEUE_SIZE)
                {
                    semaphores[sid].processQueue[semaphores[sid].queueSize++] = taskCurrent;
                }

                NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
            }

            break;

        }

        // SEMA POST
        case 6:
        {
            uint8_t sid = (uint8_t)psp[0];

            if (sid >= MAX_SEMAPHORES)
            {
                break;
            }

            if (semaphores[sid].queueSize > 0)
            {
                uint8_t next = semaphores[sid].processQueue[0];
                tcb[next].state = STATE_READY;

                // shift queue
                int j;
                for (j = 1; j < semaphores[sid].queueSize; j++)
                {
                    semaphores[sid].processQueue[j - 1] = semaphores[sid].processQueue[j];
                }

                semaphores[sid].queueSize--;
                semaphores[sid].processQueue[semaphores[sid].queueSize] = 0xFF;

            }
            else
            {
                if (semaphores[sid].count < 255)
                {
                    semaphores[sid].count++;
                }
            }

            break;

        }

        // REBOOT
        case 7:
        {
            NVIC_APINT_R = NVIC_APINT_VECTKEY | NVIC_APINT_SYSRESETREQ;
            break;
        }

        // SET SCHED
        case 8:
        {
            priorityScheduler = (psp[0] != 0);
            break;
        }

        // PREEMPTION SET
        case 9:
        {
            preemption = (psp[0] != 0);
            break;
        }

        // PIDOF
        case 10:
        {
            char *name = (char *)psp[0];
            char buf[12];
            stringCopy(buf, "INVALID", sizeof(buf)-1);

            int k;
            for (k = 0; k < MAX_TASKS; k++)
            {
                if (stringCompare(name, tcb[k].name, false))
                {
                    uintToStringHex(buf, (uint32_t)tcb[k].pid);
                    break;
                }
            }

            putsUart0(buf);
            putcUart0('\n');
            break;
        }

        // KILL
        case 11:
        {
            _fn target = (_fn) psp[0];   // PID function pointer passed in R0
            killThread(target);
            break;
        }

        // PKILL
        case 12:
        {
            char *name = (char *)psp[0];

            int l;
            for (l = 0; l < MAX_TASKS; l++)
            {
                if (stringCompare(name, tcb[l].name, false))
                {
                    killThread((_fn)tcb[l].pid);
                    break;
                }
            }

            break;

        }

        // MALLOC
        case 13:
        {
            uint32_t size = psp[0];
            psp[0] = (uint32_t)mallocHeap(size);
            break;
        }

        // IPCS
        case 14:
        {
            putsUart0("IPCS from svCallIsr\n");

            IPCS_SNAPSHOT *out = (IPCS_SNAPSHOT*)psp[0];
            if (!out) break;

            // mutexes
            uint8_t m;
            for (m = 0; m < MAX_MUTEXES; m++)
            {
                out->mutex[m].id = m;

                // Owner PID (0 if none / invalid)
                if (mutexes[m].lock && mutexes[m].lockedBy != 0xFF &&
                    tcb[mutexes[m].lockedBy].state != STATE_INVALID)
                {
                    out->mutex[m].ownerPid = (uint32_t)tcb[mutexes[m].lockedBy].pid;
                }
                else
                {
                    out->mutex[m].ownerPid = 0;
                }

                out->mutex[m].qSize = mutexes[m].queueSize;
                if (out->mutex[m].qSize > MAX_MUTEX_QUEUE_SIZE)
                    out->mutex[m].qSize = MAX_MUTEX_QUEUE_SIZE;

                uint8_t q;
                for (q = 0; q < out->mutex[m].qSize; q++)
                {
                    uint8_t tid = mutexes[m].processQueue[q];
                    out->mutex[m].qPid[q] =
                        (tid < MAX_TASKS && tcb[tid].state != STATE_INVALID) ? (uint32_t)tcb[tid].pid : 0;
                }
            }

            // semaphores
            uint8_t s;
            for (s = 0; s < MAX_SEMAPHORES; s++)
            {
                out->sema[s].id = s;
                out->sema[s].count = semaphores[s].count;

                out->sema[s].qSize = semaphores[s].queueSize;
                if (out->sema[s].qSize > MAX_SEMAPHORE_QUEUE_SIZE)
                    out->sema[s].qSize = MAX_SEMAPHORE_QUEUE_SIZE;

                uint8_t q;
                for (q = 0; q < out->sema[s].qSize; q++)
                {
                    uint8_t tid = semaphores[s].processQueue[q];
                    out->sema[s].qPid[q] =
                        (tid < MAX_TASKS && tcb[tid].state != STATE_INVALID) ? (uint32_t)tcb[tid].pid : 0;
                }
            }

            break;
        }

        // STOP
        case 15:
        {
            putsUart0("STOP from svCallIsr\n");
            putsUart0("Process: ");
            putsUart0(tcb[taskCurrent].name);
            putsUart0("\n");
            putsUart0("Stopping\n");

            killThread((_fn)tcb[taskCurrent].pid);

            NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;

            break;

        }

        case 16: // PS
        {
            PS_SNAPSHOT *out = (PS_SNAPSHOT*)psp[0];
            if (!out) break;

            uint8_t w = 0;
            uint8_t i;
            for (i = 0; i < MAX_TASKS; i++)
            {
                if (tcb[i].state == STATE_INVALID) continue;

                out->row[w].pid = (uint32_t)tcb[i].pid;

                // copy name (fixed 16 bytes)
                uint8_t k;
                for (k = 0; k < 16; k++)
                {
                    out->row[w].name[k] = tcb[i].name[k];
                }

                out->row[w].state = tcb[i].state;

                out->row[w].sleep = (tcb[i].state == STATE_DELAYED) ? tcb[i].ticks : 0;

                out->row[w].ticks = tcb[i].ticks;

                out->row[w].cpu = 0;

                w++;
            }
            out->count = w;
            break;
        }

        // restart thread
        case 17:
        {
            putsUart0("RESTARTING\n");
            _fn fn = (_fn)psp[0];   // function pointer passed in R0

            int idx = -1;
            int i;
            for (i = 0; i < MAX_TASKS; i++)
            {
                if (tcb[i].pid == (void*)fn)
                {
                    idx = i;
                    break;
                }
            }

            // not found
            if (idx < 0)
            {
                psp[0] = 0;
                break;
            }

            // cannot restart the currently running task
            if ((uint8_t)idx == taskCurrent)
            {
                psp[0] = 0;
                break;
            }

            // remove from semaphore queue
            int s;
            for (s = 0; s < MAX_SEMAPHORES; s++)
            {
                int q;
                for (q = 0; q < semaphores[s].queueSize; q++)
                {
                    if (semaphores[s].processQueue[q] == (uint8_t)idx)
                    {
                        int k;
                        for (k = q; k < semaphores[s].queueSize - 1; k++)
                            semaphores[s].processQueue[k] = semaphores[s].processQueue[k + 1];

                        semaphores[s].queueSize--;
                        semaphores[s].processQueue[semaphores[s].queueSize] = 0xFF;
                        break;
                    }
                }
            }

            // remove from mutex queue
            int m;
            for (m = 0; m < MAX_MUTEXES; m++)
            {
                int q;
                for (q = 0; q < mutexes[m].queueSize; q++)
                {
                    if (mutexes[m].processQueue[q] == (uint8_t)idx)
                    {
                        int k;
                        for (k = q; k < mutexes[m].queueSize - 1; k++)
                            mutexes[m].processQueue[k] = mutexes[m].processQueue[k + 1];

                        mutexes[m].queueSize--;
                        mutexes[m].processQueue[mutexes[m].queueSize] = 0xFF;
                        break;
                    }
                }

                // if owned the mutex, release and transfer
                if (mutexes[m].lockedBy == (uint8_t)idx)
                {
                    if (mutexes[m].queueSize > 0)
                    {
                        uint8_t next = mutexes[m].processQueue[0];
                        tcb[next].state = STATE_READY;
                        mutexes[m].lockedBy = next;
                        tcb[next].mutex = (uint8_t)m;

                        int k;
                        for (k = 0; k < mutexes[m].queueSize - 1; k++)
                            mutexes[m].processQueue[k] = mutexes[m].processQueue[k + 1];

                        mutexes[m].queueSize--;
                        mutexes[m].processQueue[mutexes[m].queueSize] = 0xFF;
                    }
                    else
                    {
                        mutexes[m].lock = false;
                        mutexes[m].lockedBy = 0xFF;
                    }
                }
            }

            putsUart0("RESTART idx="); putHex32(idx);
            putsUart0(" fn="); putHex32((uint32_t)fn);
            putsUart0(" pidAtIdx="); putHex32((uint32_t)tcb[idx].pid);
            putsUart0(" state="); putHex32(tcb[idx].state);
            putsUart0("\n");

            // old stack size
            uint32_t stackSize = taskStackBytes[idx];

            /*
            if (tcb[idx].spInit != NULL)
            {
                int a;
                for (a = 0; a < MAX_ALLOCATIONS; a++)
                {
                    if (memory_map[a].start == tcb[idx].spInit)
                    {
                        stackSize = memory_map[a].length;
                        break;
                    }
                }
            }
            */

            if (stackSize == 0)
            {
                psp[0] = 0;
                break;
            }

            // malloc and heap to update thread (srd)
            uint8_t savedTaskCurrent = taskCurrent;
            taskCurrent = (uint8_t)idx;

            // free old stack
            if (tcb[idx].spInit != NULL)
                freeHeap(tcb[idx].spInit);

            // reset its access, then allocate a fresh stack
            tcb[idx].srd = createNoAccessMask();

            void *newBase = mallocHeap(stackSize);

            if (newBase == NULL)
            {
                // restore caller context and mark failure
                tcb[idx].state = STATE_INVALID;
                taskCurrent = savedTaskCurrent;
                psp[0] = 0;
                break;
            }

           // set new stack pointers
            tcb[idx].spInit = newBase;
            tcb[idx].sp = (void *)((uint32_t)newBase + stackSize);

            // srd stack window
            uint32_t srd32 = (uint32_t)tcb[idx].srd;
            addSramAccessWindow(&srd32, (uint32_t)newBase, stackSize);
            tcb[idx].srd = (tcb[idx].srd & 0xFFFFFFFF00000000ULL) | (uint64_t)srd32;

            // reset TCB runtime fields
            tcb[idx].state = STATE_UNRUN;          // pendSV will make frames
            tcb[idx].ticks = 0;
            tcb[idx].currentPriority = tcb[idx].priority;
            tcb[idx].mutex = 0xFF;
            tcb[idx].semaphore = 0xFF;

            // restore taskCurrent
            taskCurrent = savedTaskCurrent;


            // success return to R0
            psp[0] = 1;

            // reschedule
            NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
            break;
        }

        //KILL THREAD
        case 18:
        {
            _fn fn = (_fn)psp[0];   // R0 argument from thread
            int idx = -1;

            // find task index by function pointer
            int i;
            for (i = 0; i < MAX_TASKS; i++)
            {
                if (tcb[i].state != STATE_INVALID && tcb[i].pid == (void*)fn)
                {
                    idx = i;
                    break;
                }
            }

            if (idx < 0)
            {
                psp[0] = 0;
                break;
            }

            tcb[idx].state = STATE_KILLED;

            // semaphores
            int s;
            for (s = 0; s < MAX_SEMAPHORES; s++)
            {
                int q;
                for (q = 0; q < semaphores[s].queueSize; q++)
                 {
                    if (semaphores[s].processQueue[q] == (uint8_t)idx)
                    {
                        int k;
                        for (k = q; k < semaphores[s].queueSize - 1; k++)
                            semaphores[s].processQueue[k] = semaphores[s].processQueue[k + 1];

                        semaphores[s].queueSize--;
                        if (semaphores[s].queueSize < MAX_SEMAPHORE_QUEUE_SIZE)
                            semaphores[s].processQueue[semaphores[s].queueSize] = 0xFF;

                        break;
                    }
                }
            }

            // mutex
            int m;
            for (m = 0; m < MAX_MUTEXES; m++)
            {
                // if waiting in the mutex queue, remove it
                int q;
                for (q = 0; q < mutexes[m].queueSize; q++)
                {
                    if (mutexes[m].processQueue[q] == (uint8_t)idx)
                    {
                        int k;
                        for (k = q; k < mutexes[m].queueSize - 1; k++)
                            mutexes[m].processQueue[k] = mutexes[m].processQueue[k + 1];

                        mutexes[m].queueSize--;
                        if (mutexes[m].queueSize < MAX_MUTEX_QUEUE_SIZE)
                            mutexes[m].processQueue[mutexes[m].queueSize] = 0xFF;

                        break;
                    }
                }

                // if this task owns the mutex, unlock
                if (mutexes[m].lockedBy == (uint8_t)idx)
                {
                    // restore base priority
                    tcb[idx].currentPriority = tcb[idx].priority;

                    if (mutexes[m].queueSize > 0)
                    {
                        uint8_t next = mutexes[m].processQueue[0];
                        mutexes[m].lockedBy = next;

                        tcb[next].state = STATE_READY;
                        tcb[next].mutex = (uint8_t)m;

                        // shift queue left
                        int k;
                        for (k = 0; k < mutexes[m].queueSize - 1; k++)
                            mutexes[m].processQueue[k] = mutexes[m].processQueue[k + 1];

                        mutexes[m].queueSize--;
                        if (mutexes[m].queueSize < MAX_MUTEX_QUEUE_SIZE)
                           mutexes[m].processQueue[mutexes[m].queueSize] = 0xFF;
                    }
                    else
                    {
                        mutexes[m].lock = false;
                        mutexes[m].lockedBy = 0xFF;
                    }
                }
            }

            // if current task, let PendSV clean it up
            if ((uint8_t)idx == taskCurrent)
            {
                NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;
                psp[0] = 1;
                break;
            }

            // free stack
            if (tcb[idx].spInit != NULL)
            {
                uint8_t saved = taskCurrent;
                taskCurrent = (uint8_t)idx;
                freeHeap(tcb[idx].spInit);
                taskCurrent = saved;
            }

            // clear tcb
            //tcb[idx].state = STATE_INVALID;
            //tcb[idx].pid = 0;
            tcb[idx].sp = 0;
            tcb[idx].spInit = 0;
            tcb[idx].priority = 0;
            tcb[idx].currentPriority = tcb[idx].priority;
            tcb[idx].ticks = 0;
            tcb[idx].srd = createNoAccessMask();;
            tcb[idx].mutex = 0xFF;
            tcb[idx].semaphore = 0xFF;
            //tcb[idx].name[0] = '\0';

            //if (taskCount > 0)
            //    taskCount--;

            // reschedule
            NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;

            psp[0] = 1;
            break;
        }

        // setThreadPriority
        case 19:
        {
            _fn fn = (_fn)psp[0];                 // R0 from caller
            uint8_t priority = (uint8_t)psp[1];   // R1 from caller

            if (priority >= NUM_PRIORITIES)
                priority = NUM_PRIORITIES - 1;

            int idx = -1;
            int i;
            for (i = 0; i < MAX_TASKS; i++)
            {
                if (tcb[i].state != STATE_INVALID && tcb[i].pid == (void*)fn)
                {
                    idx = i;
                    break;
                }
            }

            if (idx < 0)
            {
                psp[0] = 0;
                break;
            }

            tcb[idx].priority = priority;

            putHex32(tcb[idx].priority);

            if (!priorityInheritance)
                tcb[idx].currentPriority = priority;

            NVIC_INT_CTRL_R |= NVIC_INT_CTRL_PEND_SV;

            psp[0] = 1;
            break;
        }

        default:
        {
            break;
        }
    }

}

