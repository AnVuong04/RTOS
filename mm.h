// Memory manager functions
// J Losh

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target uC:       TM4C123GH6PM
// System Clock:    40 MHz

#ifndef MM_H_
#define MM_H_

typedef struct
{
    uint32_t* start;
    uint32_t* end;
    uint16_t  length;
    uint8_t   pid;
} allocation;

#define NUM_SRAM_REGIONS 5
#define MAX_ALLOCATIONS 15

extern uint64_t subregions;

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

void * mallocHeap(uint32_t size_in_bytes);
void freeHeap(void *address_from_malloc);
void initMemoryManager(void);
void initMpu(void);
void allowFlashAccess(void);
void allowPeripheralAccess(void);
void setupSramAccess(void);
uint32_t createNoAccessMask(void);
void applySramAccessMask(uint32_t srdBitMask);
void addSramAccessWindow(uint32_t* srdMask, uint32_t baseAddress, uint32_t size);

#endif
