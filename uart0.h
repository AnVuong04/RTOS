// UART0 Library
// Jason Losh

//-----------------------------------------------------------------------------
// Hardware Target
//-----------------------------------------------------------------------------

// Target Platform: EK-TM4C123GXL
// Target uC:       TM4C123GH6PM
// System Clock:    -

// Hardware configuration:
// UART Interface:
//   U0TX (PA1) and U0RX (PA0) are connected to the 2nd controller
//   The USB on the 2nd controller enumerates to an ICDI interface and a virtual COM port

//-----------------------------------------------------------------------------
// Device includes, defines, and assembler directives
//-----------------------------------------------------------------------------

#ifndef UART0_H_
#define UART0_H_

#include <stdint.h>
#include <stdbool.h>

#define MAX_CHARS 80
#define MAX_FIELDS 5
#define NULL ((void*) 0)

typedef struct _USER_DATA
{
    char buffer[MAX_CHARS + 1];
    uint8_t fieldCount;
    uint8_t fieldPosition[MAX_FIELDS];
    char fieldType[MAX_FIELDS];
} USER_DATA;

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

void initUart0();
void setUart0BaudRate(uint32_t baudRate, uint32_t fcyc);
void putcUart0(char c);
void putsUart0(char* str);
char getcUart0();
bool kbhitUart0();
void parseFields(USER_DATA* data);
char* getFieldString(USER_DATA* data, uint8_t fieldNumber);
int32_t getFieldInteger(USER_DATA* data, uint8_t fieldNumber);
uint32_t getFieldUnsignedInteger(USER_DATA* data, uint8_t fieldNumber);
void stringToLower(char* string);
bool stringCompare(const char* string1, const char* string2, bool matchCase);
bool isCommand(USER_DATA* data, const char strCommand[], uint8_t minArguments);
void uintToString(char* buffer, uint32_t number);
uint8_t nibbleToHex (uint8_t nibble);
void uintToStringHex(char* buffer, uint32_t number);
uint32_t hexStrToUint(char* hexStr);
bool isProcess(USER_DATA* data, const char* proc_name);
void stringCopy(char *dest, const char *src, uint32_t maxChars);
static void putHexDigit(uint8_t digit);
void putHex32(uint32_t value);
void uintToStr(uint32_t value, char *str);
static char lowerChar(char c);
//static bool strComp(char *strA, char *strB);
void getsUart0(USER_DATA *data);

#endif
