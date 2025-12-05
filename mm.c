// Memory manager functions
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
#include <stdbool.h>
#include "tm4c123gh6pm.h"
#include "mm.h"
#include "pointer_asm.h"
#include "kernel.h"

extern uint32_t heap[7168];
extern allocation memory_map[MAX_ALLOCATIONS];
extern uint8_t map_count;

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

uint64_t subregions = 0x000000FFFFFFFFFF;

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

// add your malloc code here and update the SRD bits for the current thread
void * mallocHeap(uint32_t size_in_bytes)
{
    if (size_in_bytes <= 0 || size_in_bytes > 0x2000)
            return (void*)0;   // invalid or too large

        uint32_t size = (uint32_t)size_in_bytes;
        uint32_t* address = 0;
        bool ready = false;

        // round up
        if (size <= 512)
            size = 512;
        else if (size <= 1024)
            size = 1024;
        else if (size <= 1536)
            size = 1536;
        else if (size <= 2048)
            size = 2048;
        else if (size <= 4096)
            size = 4096;
        else if (size <= 8192)
            size = 8192;

        uint8_t index = 0;

        // allocate 512B
        if (size == 512)
        {
            for (index = 0; index < 24; ++index)
            {
                if ((subregions >> index) & 1)
                {
                    subregions &= ~(1ULL << index);    // mark as used
                    address = heap + (index * (512 / sizeof(uint32_t)));  // 512B offset
                    ready = true;
                    tcb[taskCurrent].srd &= ~(1U << index);
                    break;
                }
            }
        }

        // 1KB allocation
        else if (size == 1024)
        {
            for (index = 24; index < 40; ++index)
            {
                if ((subregions >> index) & 1)
                {
                    subregions &= ~(1ULL << index);
                    address = (uint32_t*)((uint8_t*)heap + 0x3000 + ((index - 24) * 1024));
                    ready = true;
                    tcb[taskCurrent].srd &= ~(1U << index);
                    break;
                }
            }
        }

        // 1536B allocation
        else if (size == 1536)
        {
            for (index = 0; index <= 21; ++index) // up to 21,22,23 fit
            {
                if ( ((subregions >> index) & 1ULL) &&
                     ((subregions >> (index + 1)) & 1ULL) &&
                     ((subregions >> (index + 2)) & 1ULL) )
                {
                    subregions &= ~(0b111ULL << index);  // mark 3 subregions used
                    address = (uint32_t*)((uint8_t*)heap + (index * 512));
                    ready = true;
                    tcb[taskCurrent].srd &= ~(1U << index);
                    tcb[taskCurrent].srd &= ~(1U << (index + 1));
                    tcb[taskCurrent].srd &= ~(1U << (index + 2));
                    break;
                }
            }
        }

        // larger
        else if (size > 1536)
        {
            // number of contiguous 1 KiB subregions needed
            uint8_t blocks = (size + 1023) / 1024;

            // search in the 1 KiB zone (bits 24-39)
            for (index = 24; index <= 40 - blocks; ++index)
            {
                bool contiguous = true;

                uint8_t j;
                for (j = 0; j < blocks; j++)
                {
                    if (!((subregions >> (index + j)) & 1ULL))
                    {
                        contiguous = false;
                        break;
                    }
                }

                if (contiguous)
                {
                    // mark all used
                    uint8_t j;
                    for (j = 0; j < blocks; j++)
                    {
                        subregions &= ~(1ULL << (index + j));
                        tcb[taskCurrent].srd &= ~(1U << (index + j));
                    }

                    // compute address (1 KiB zone starts at heap + 0x3000)
                    address = (uint32_t *)((uint8_t *)heap + 0x3000 + ((index - 24) * 1024));
                    ready = true;
                    break;
                }
            }
        }

        // for new allocation in memory_map
        if (ready && address)
        {
            uint8_t i;
            for (i = 0; i < MAX_ALLOCATIONS; ++i)
            {
                if (memory_map[i].start == 0)
                {
                    memory_map[i].start = address;
                    memory_map[i].length = size;
                    memory_map[i].pid = tcb[taskCurrent].pid;
                    memory_map[i].end = (uint32_t *)((uint8_t *)address + size);
                    return address;
                }
            }
        }

        return (void*)0;  // failed
}

// add your free code here and update the SRD bits for the current thread
void freeHeap(void *address_from_malloc)
{
    if (address_from_malloc == 0)
        {
            return;
        }

        int i;
        for (i = 0; i < MAX_ALLOCATIONS; ++i)
        {
            if (memory_map[i].start == address_from_malloc)
            {
                uint32_t *start = memory_map[i].start;
                uint32_t size = memory_map[i].length;

                // calculate subregions to free
                uint32_t base = (uint32_t)start;
                uint32_t offset = base - (uint32_t)heap;

                // 512B region (subregions 0-23)
                if (offset < 24 * 512)
                {
                    int index = offset / 512;

                    // free 512B = one subregion
                    subregions |= (1ULL << index);
                    tcb[taskCurrent].srd |= (1U << index);
                }

                // 1536B region (3 - 512B)
                else if (size == 1536 && offset < 24 * 512)
                {
                    int index = offset / 512;

                    subregions |= (0b111ULL << index);
                    tcb[taskCurrent].srd |= (1U << index);
                    tcb[taskCurrent].srd |= (1U << (index+1));
                    tcb[taskCurrent].srd |= (1U << (index+2));
                }

                // 1KB and larger (subregions 24-39)
                else
                {
                    // 1KB region starts at heap+0x3000
                    uint32_t offset1k = base - ((uint32_t)heap + 0x3000);
                    int index = (offset1k / 1024) + 24;   // convert to subregion index

                    int blocks = (size + 1023) / 1024;    // number of subregions used

                    int j;
                    for (j = 0; j < blocks; j++)
                    {
                        subregions |= (1ULL << (index + j));       // mark free
                        tcb[taskCurrent].srd |= (1U << (index + j)); // disable access
                    }
                }

                memory_map[i].start = 0;
                memory_map[i].length = 0;
                memory_map[i].pid = 0;
                memory_map[i].end = 0;
                return;
            }
        }
}

// add your custom MPU functions here (eg to return the srd bits)
void allowFlashAccess(void)
{
    NVIC_MPU_NUMBER_R = 5;             // region 5
    NVIC_MPU_BASE_R = 0x00000000;      // flash base
    NVIC_MPU_ATTR_R = (1)
                    | (17 << 1)        // 256 KB
                    | (0b11 << 24);    // r/w, exec-able
}

// Setup region for peripheral access
void allowPeripheralAccess(void)
{
    NVIC_MPU_NUMBER_R = 6;             // region 6
    NVIC_MPU_BASE_R = 0x40000000;      // peripheral base
    NVIC_MPU_ATTR_R = (1)
                    | (28 << 1)        // 512 MB
                    | (0b11 << 24)     // r/w
                    | (1 << 28);       // never exec
}

void setupSramAccess(void)
{
    // all regions are 8KiB
    // region 0: 0x20000000 - 0x20001FFF
    NVIC_MPU_NUMBER_R = 0;
    NVIC_MPU_BASE_R = 0x20000000;
    NVIC_MPU_ATTR_R = (1)                // enable region
                    | (12 << 1)          // 8KB region (2^(12+1) = 8192)
                    | (0b11 << 24)       // full R/W access
                    | (0xFF << 8);       // disable all 8 subregions

    // region 1: 0x20002000 - 0x20003FFF
    NVIC_MPU_NUMBER_R = 1;
    NVIC_MPU_BASE_R = 0x20002000;
    NVIC_MPU_ATTR_R = (1) | (12 << 1) | (0b11 << 24) | (0xFF << 8);

    // region 2: 0x20004000 - 0x20005FFF
    NVIC_MPU_NUMBER_R = 2;
    NVIC_MPU_BASE_R = 0x20004000;
    NVIC_MPU_ATTR_R = (1) | (12 << 1) | (0b11 << 24) | (0xFF << 8);

    // region 3: 0x20006000 - 0x20007FFF
    NVIC_MPU_NUMBER_R = 3;
    NVIC_MPU_BASE_R = 0x20006000;
    NVIC_MPU_ATTR_R = (1) | (12 << 1) | (0b11 << 24) | (0xFF << 8);
}

// add code to initialize the memory manager
void initMemoryManager(void)
{
    allowFlashAccess();
    allowPeripheralAccess();
    setupSramAccess();
}

// returns mask that disables all regions (32 bits)
uint32_t createNoAccessMask(void)
{
    return 0xFFFFFFFF;  // all subregions disabled
}

// apply mask to 1KB regions
// bit = 1 = disabled, bit = 0 = enabled
void applySramAccessMask(uint32_t srdBitMask)
{
    int region;
    for (region = 0; region < 4; region++)
    {
        NVIC_MPU_NUMBER_R = region;
        NVIC_MPU_ATTR_R &= ~(0xFF << 8);    // clear SRD bits
        NVIC_MPU_ATTR_R |= ((srdBitMask >> (region*8)) & 0xFF) << 8;
    }
}

// enable access to a contiguous 1KB aligned SRAM window
void addSramAccessWindow(uint32_t* srdMask, uint32_t baseAddress, uint32_t size)
{
    uint32_t offset = baseAddress - 0x20000000;
    uint32_t index = offset / 1024;  // each subregion = 1KB

    while (size > 0 && index < 32)
    {
        *srdMask &= ~(1U << index);  // clear bit to enable access
        index++;
        size -= 1024;
    }
}

// initialize MPU here
void initMpu(void)
{
    // turn on MPU
    NVIC_MPU_CTRL_R = NVIC_MPU_CTRL_ENABLE | NVIC_MPU_CTRL_PRIVDEFEN;
}

