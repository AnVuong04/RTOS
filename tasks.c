// Tasks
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
#include "gpio.h"
#include "wait.h"
#include "kernel.h"
#include "tasks.h"
#include "uart0.h"
#include "pointer_asm.h"

#define BLUE_LED   PORTF,2 // on-board blue LED
#define RED_LED    PORTE,0 // off-board red LED
#define ORANGE_LED PORTA,2 // off-board orange LED
#define YELLOW_LED PORTA,3 // off-board yellow LED
#define GREEN_LED  PORTA,4 // off-board green LED

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

// Initialize Hardware
void initHw(void)
{
    // Setup LEDs and pushbuttons

    // Initialize system clock to 40 MHz
    initSystemClockTo40Mhz();

    // Enable clocks
    SYSCTL_RCGCGPIO_R |= (SYSCTL_RCGCGPIO_R0 | SYSCTL_RCGCGPIO_R1 | SYSCTL_RCGCGPIO_R4 | SYSCTL_RCGCGPIO_R5);
    _delay_cycles(3);

    // Configure LED pins
    enablePort(PORTF);
    selectPinPushPullOutput(PORTF, 2);   // Blue LED
    enablePort(PORTE);
    selectPinPushPullOutput(PORTE, 0);   // Red LED
    enablePort(PORTA);
    selectPinPushPullOutput(PORTA, 2);   // Orange LED
    enablePort(PORTA);
    selectPinPushPullOutput(PORTA, 3);   // Yellow LED
    enablePort(PORTA);
    selectPinPushPullOutput(PORTA, 4);   // Green LED

    // Configure button pins
    // PB0
    enablePort(PORTB);
    selectPinDigitalInput(PORTB, 0);
    enablePinPullup(PORTB, 0);

    // PB1
    enablePort(PORTB);
    selectPinDigitalInput(PORTB, 1);
    enablePinPullup(PORTB, 1);

    // PE4
    enablePort(PORTE);
    selectPinDigitalInput(PORTE, 4);
    enablePinPullup(PORTE, 4);

    // PE5
    enablePort(PORTE);
    selectPinDigitalInput(PORTE, 5);
    enablePinPullup(PORTE, 5);

    // main project buttons

    // PB4
    enablePort(PORTB);
    selectPinDigitalInput(PORTB, 4);
    enablePinPullup(PORTB, 4);
    // PA5
    enablePort(PORTA);
    selectPinDigitalInput(PORTA, 5);
    enablePinPullup(PORTA, 5);

    // Power-up flash
    setPinValue(GREEN_LED, 1);
    waitMicrosecond(250000);
    setPinValue(GREEN_LED, 0);
    waitMicrosecond(250000);
}

// add code to return a value from 0-63 indicating which of 6 PBs are pressed
uint8_t readPbs(void)
{
    uint8_t value = 0;

    if (!getPinValue(PORTB, 0))    // button pressed (active low)
    {
        //putsUart0("PB0 button pressed\n");
        value = 0b00000001;
    }
    if (!getPinValue(PORTB, 1))
    {
        //putsUart0("PB1 button pressed\n");
        value = 0b00000010;
    }
    if (!getPinValue(PORTE, 4))
    {
        //putsUart0("PE4 button pressed\n");
        value = 0b00000100;
    }
    if (!getPinValue(PORTE, 5))
    {
        //putsUart0("PE5 button pressed\n");
        value = 0b00001000;
    }
    if (!getPinValue(PORTB, 4))
    {
        //putsUart0("PB4 button pressed\n");
        value = 0b00010000;
    }
    if (!getPinValue(PORTA, 5))
    {
        //putsUart0("PA5 button pressed\n");
        value = 0b00100000;
    }

    return value;

}

// one task must be ready at all times or the scheduler will fail
// the idle task is implemented for this purpose
void idle(void)
{
    while(true)
    {
        setPinValue(ORANGE_LED, 1);
        waitMicrosecond(1000);
        setPinValue(ORANGE_LED, 0);
        yield();
    }
}

void flash4Hz(void)
{
    while(true)
    {
        setPinValue(GREEN_LED, !getPinValue(GREEN_LED));
        sleep(125);
    }
}

void oneshot(void)
{
    while(true)
    {
        wait(flashReq);
        setPinValue(YELLOW_LED, 1);
        sleep(1000);
        setPinValue(YELLOW_LED, 0);
    }
}

void partOfLengthyFn(void)
{
    // represent some lengthy operation
    waitMicrosecond(990);
    // give another process a chance to run
    yield();
}

void lengthyFn(void)
{
    uint16_t i;
    while(true)
    {
        lock(resource);
        for (i = 0; i < 5000; i++)
        {
            partOfLengthyFn();
        }
        setPinValue(RED_LED, !getPinValue(RED_LED));
        unlock(resource);
    }
}

void readKeys(void)
{
    uint8_t buttons;
    while(true)
    {
        wait(keyReleased);
        buttons = 0;
        while (buttons == 0)
        {
            buttons = readPbs();
            yield();
        }
        post(keyPressed);
        if ((buttons & 1) != 0)
        {
            setPinValue(YELLOW_LED, !getPinValue(YELLOW_LED));
            setPinValue(RED_LED, 1);
        }
        if ((buttons & 2) != 0)
        {
            post(flashReq);
            setPinValue(RED_LED, 0);
        }
        if ((buttons & 4) != 0)
        {
            restartThread(flash4Hz);
        }
        if ((buttons & 8) != 0)
        {
            killThread(flash4Hz);
        }
        if ((buttons & 16) != 0)
        {
            setThreadPriority(lengthyFn, 4);
        }
        yield();
    }
}

void debounce(void)
{
    uint8_t count;
    while(true)
    {
        wait(keyPressed);
        count = 10;
        while (count != 0)
        {
            sleep(10);
            if (readPbs() == 0)
                count--;
            else
                count = 10;
        }
        post(keyReleased);
    }
}

void uncooperative(void)
{
    while(true)
    {
        while (readPbs() == 8)
        {
        }
        yield();
    }
}

void errant(void)
{
    volatile uint32_t* p = (volatile uint32_t*)0x20000000;
    while(true)
    {
        while (readPbs() == 32)
        {
            char b[12];
            uintToStringHex(b, getCONTROL());
            putsUart0("CONTROL=");
            putsUart0(b);
            putsUart0("\n");
            *p = 0;
        }
        yield();
    }
}

void important(void)
{
    putsUart0("CONTROL @ important ="); putHex32(getCONTROL()); putsUart0("\n");
    while(true)
    {
        lock(resource);
        setPinValue(BLUE_LED, 1);
        sleep(1000);
        setPinValue(BLUE_LED, 0);
        unlock(resource);
    }
}
