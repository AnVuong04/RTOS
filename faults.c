// Shell functions
// J Losh
// AnMinh Vuong
// 10/23/2025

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
#include "faults.h"
#include "gpio.h"
#include "uart0.h"
#include "kernel.h"
#include "tasks.h"
#include "pointer_asm.h"

#define SCB_ICSR_R   (*((volatile uint32_t *)0xE000ED04U)) // Interrupt control/state
#define SCB_CFSR_R   (*((volatile uint32_t *)0xE000ED28U)) // Fault stat
#define SCB_HFSR_R   (*((volatile uint32_t *)0xE000ED2CU)) // HardFault stat
#define SCB_MMFAR_R  (*((volatile uint32_t *)0xE000ED34U)) // MemFault addr
#define SCB_BFAR_R   (*((volatile uint32_t *)0xE000ED38U)) // BusFault addr
#define SCB_SHCSR_R (*((volatile uint32_t *)0xE000ED24))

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

// If these were written in assembly
//           omit this file and add a faults.s file

// code this function
void mpuFaultIsr(void)
{

    putsUart0("Fault taskCurrent=");
    putHex32(taskCurrent);
    putsUart0(" name=");
    putsUart0(tcb[taskCurrent].name);
    putsUart0(" pid=");
    putHex32((uint32_t)tcb[taskCurrent].pid);
    putsUart0("\n");

    uint32_t pid = (uint32_t)tcb[taskCurrent].pid;
    char buf[12];
    uintToStr(pid, buf);
    putsUart0("MPU fault in process ");
    putsUart0(buf);
    putsUart0("\n");

    uint32_t using_msp = getStackUsed();
    putsUart0(using_msp ? "Stacked with MSP\n" : "Stacked with PSP\n");

    int32_t *stack = getPSP();

    // PSP and MSP
    uint32_t *psp = (uint32_t *)getPSP();
    uint32_t *msp = (uint32_t *)getMSP();
    putsUart0("PSP: ");
    putHex32((uint32_t)psp);
    putsUart0("\n");
    putsUart0("MSP: ");
    putHex32((uint32_t)msp);
    putsUart0("\n");

    // fault flags
    uint32_t cfsr = SCB_CFSR_R;
    putsUart0("CFSR: ");
    putHex32(cfsr);
    putsUart0("\n");

    // offending instruction @ PC
    uint32_t pc = stack[6];
    uint32_t inst_addr = pc & ~1U;
    uint32_t instr = *((volatile uint32_t *)inst_addr);
    putsUart0("Offending instruction: ");
    putHex32(instr);
    putsUart0(" @ ");
    putHex32(inst_addr);
    putsUart0("\n");

    // data addresses
    if (cfsr & (1 << 7))
    {
        putsUart0("MMFAR: ");
        putHex32(SCB_MMFAR_R);
        putsUart0("\n");
    }
    if (cfsr & (1 << 15))
    {
        putsUart0("BFAR: ");
        putHex32(SCB_BFAR_R);
        putsUart0("\n");
    }

    // process stack dump
    putsUart0("xPSR: ");
    putHex32(stack[7]);
    putsUart0("\n");
    putsUart0("PC: ");
    putHex32(stack[6]);
    putsUart0("\n");
    putsUart0("LR: ");
    putHex32(stack[5]);
    putsUart0("\n");
    putsUart0("R0: ");
    putHex32(stack[0]);
    putsUart0("\n");
    putsUart0("R1: ");
    putHex32(stack[1]);
    putsUart0("\n");
    putsUart0("R2: ");
    putHex32(stack[2]);
    putsUart0("\n");
    putsUart0("R3: ");
    putHex32(stack[3]);
    putsUart0("\n");
    putsUart0("R12: ");
    putHex32(stack[4]);
    putsUart0("\n");


    uint32_t mem_bits = cfsr & 0xFFU;
    if (mem_bits)
    {
        SCB_CFSR_R = mem_bits; // write-1-to-clear
    }

    uint32_t bus_bits = cfsr & 0xFF00U;
    if (bus_bits)
    {
        SCB_CFSR_R = bus_bits; // clear for BusFault bits
    }

    NVIC_MPU_CTRL_R &= ~NVIC_MPU_CTRL_ENABLE;

    __asm("    dsb");
    __asm("    isb");

    // trigger PendSV
    SCB_ICSR_R |= (1 << 28);
}

// code this function
void hardFaultIsr(void)
{
    uint32_t pid = (uint32_t)tcb[taskCurrent].pid;
    char buf[12];
        uintToStr(pid, buf);
        putsUart0("Hard fault in process ");
        putsUart0(buf);
        putsUart0("\n");

        uint32_t using_msp = getStackUsed();
        putsUart0(using_msp ? "Stacked with MSP\n" : "Stacked with PSP\n");

        //uint32_t *stack = stacked_frame_from_lr();

        uint32_t *stack = getPSP();

        // PSP and MSP values
        uint32_t *psp = (uint32_t *)getPSP();
        uint32_t *msp = (uint32_t *)getMSP();
        putsUart0("PSP: ");
        putHex32((uint32_t)psp);
        putsUart0("\n");
        putsUart0("MSP: ");
        putHex32((uint32_t)msp);
        putsUart0("\n");

        // mfault flag printing
        uint32_t cfsr = SCB_CFSR_R;
        putsUart0("CFSR (mfault flags): ");
        putHex32(cfsr);
        putsUart0("\n");

        // offending instruction @ PC
        // need this for issue with some weird interrupt
        uint32_t pc = stack[6];
        if (cfsr & (1U << 0)) // IACCVIOL set (instruction access violation)
        {
            putsUart0("Offending instruction cannot be read \n");
            putsUart0("IACCVIOL Safety Net \n");
            putsUart0("\n");
            // checks if MMFAR is valid
            if (cfsr & (1U << 7)) {
                putsUart0("MMFAR: ");
                putHex32(SCB_MMFAR_R);
                putsUart0("\n");
            }
        }
        else
        {
            // safe
            uint32_t inst_addr = pc;
            putsUart0("svCallIsr: pc=");
            putHex32(pc);
            putsUart0(" inst_addr=");
            putHex32(inst_addr);
            putsUart0("\n");
            putsUart0("MMFAR: ");
            putHex32(SCB_MMFAR_R);
            putsUart0("\n");
            putsUart0("BFAR: ");
            putHex32(SCB_BFAR_R);
            putsUart0("\n");
            uint16_t instr = *((volatile uint16_t *)inst_addr);
            putsUart0("Offending instruction: ");
            putHex32(instr);
            putsUart0(" @ ");
            putHex32(inst_addr);
            putsUart0("\n");
        }

        // process stack dump
        // xPSR, PC, LR, R0-R3, R12
        putsUart0("Process stack dump:\n");
        putsUart0("xPSR: ");
        putHex32(stack[7]);
        putsUart0("\n");
        putsUart0("PC: ");
        putHex32(stack[6]);
        putsUart0("\n");
        putsUart0("LR: ");
        putHex32(stack[5]);
        putsUart0("\n");
        putsUart0("R0: ");
        putHex32(stack[0]);
        putsUart0("\n");
        putsUart0("R1: ");
        putHex32(stack[1]);
        putsUart0("\n");
        putsUart0("R2: ");
        putHex32(stack[2]);
        putsUart0("\n");
        putsUart0("R3: ");
        putHex32(stack[3]);
        putsUart0("\n");
        putsUart0("R12: ");
        putHex32(stack[4]);
        putsUart0("\n");

        NVIC_MPU_CTRL_R &= ~NVIC_MPU_CTRL_ENABLE;

        while (1)
        {
            __asm(" nop");
        }
}

// REQUIRED: code this function
void busFaultIsr(void)
{
    uint32_t pid = (uint32_t)tcb[taskCurrent].pid;
    char str[12];
        uintToStr(pid, str);
        putsUart0("Bus fault in process ");
        putsUart0(str);
        putsUart0("\n");
        while (1);
}

// REQUIRED: code this function
void usageFaultIsr(void)
{
    uint32_t pid = (uint32_t)tcb[taskCurrent].pid;
    char str[12];
    uintToStr(pid, str);
    putsUart0("Usage fault in process ");
    putsUart0(str);
    putsUart0("\n");
    while (1);
}

