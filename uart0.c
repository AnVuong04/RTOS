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

#include <stdint.h>
#include <stdbool.h>
#include "tm4c123gh6pm.h"
#include "uart0.h"

// PortA masks
#define UART_TX_MASK 2
#define UART_RX_MASK 1

//-----------------------------------------------------------------------------
// Global variables
//-----------------------------------------------------------------------------

#define CASE_INSENSITIVE

//-----------------------------------------------------------------------------
// Subroutines
//-----------------------------------------------------------------------------

// Initialize UART0
void initUart0()
{
    // Enable clocks
    SYSCTL_RCGCUART_R |= SYSCTL_RCGCUART_R0;
    SYSCTL_RCGCGPIO_R |= SYSCTL_RCGCGPIO_R0;
    _delay_cycles(3);

    // Configure UART0 pins
    GPIO_PORTA_DR2R_R |= UART_TX_MASK;                  // set drive strength to 2mA (not needed since default configuration -- for clarity)
    GPIO_PORTA_DEN_R |= UART_TX_MASK | UART_RX_MASK;    // enable digital on UART0 pins
    GPIO_PORTA_AFSEL_R |= UART_TX_MASK | UART_RX_MASK;  // use peripheral to drive PA0, PA1
    GPIO_PORTA_PCTL_R &= ~(GPIO_PCTL_PA1_M | GPIO_PCTL_PA0_M); // clear bits 0-7
    GPIO_PORTA_PCTL_R |= GPIO_PCTL_PA1_U0TX | GPIO_PCTL_PA0_U0RX;
                                                        // select UART0 to drive pins PA0 and PA1: default, added for clarity

    // Configure UART0 to 115200 baud, 8N1 format
    UART0_CTL_R = 0;                                    // turn-off UART0 to allow safe programming
    UART0_CC_R = UART_CC_CS_SYSCLK;                     // use system clock (40 MHz)
    UART0_IBRD_R = 21;                                  // r = 40 MHz / (Nx115.2kHz), set floor(r)=21, where N=16
    UART0_FBRD_R = 45;                                  // round(fract(r)*64)=45
    UART0_LCRH_R = UART_LCRH_WLEN_8 | UART_LCRH_FEN;    // configure for 8N1 w/ 16-level FIFO
    UART0_CTL_R = UART_CTL_TXE | UART_CTL_RXE | UART_CTL_UARTEN;
                                                        // enable TX, RX, and module
}

// Set baud rate as function of instruction cycle frequency
void setUart0BaudRate(uint32_t baudRate, uint32_t fcyc)
{
    uint32_t divisorTimes128 = (fcyc * 8) / baudRate;   // calculate divisor (r) in units of 1/128,
                                                        // where r = fcyc / 16 * baudRate
    divisorTimes128 += 1;                               // add 1/128 to allow rounding
    UART0_CTL_R = 0;                                    // turn-off UART0 to allow safe programming
    UART0_IBRD_R = divisorTimes128 >> 7;                // set integer value to floor(r)
    UART0_FBRD_R = ((divisorTimes128) >> 1) & 63;       // set fractional value to round(fract(r)*64)
    UART0_LCRH_R = UART_LCRH_WLEN_8 | UART_LCRH_FEN;    // configure for 8N1 w/ 16-level FIFO
    UART0_CTL_R = UART_CTL_TXE | UART_CTL_RXE | UART_CTL_UARTEN;
                                                        // turn-on UART0
}

// Blocking function that writes a serial character when the UART buffer is not full
void putcUart0(char c)
{
    while (UART0_FR_R & UART_FR_TXFF);               // wait if uart0 tx fifo full
    UART0_DR_R = c;                                  // write character to fifo
}

// Blocking function that writes a string when the UART buffer is not full
void putsUart0(char* str)
{
    uint8_t i = 0;
    while (str[i] != '\0')
        putcUart0(str[i++]);
}

// Blocking function that returns with serial data once the buffer is not empty
char getcUart0()
{
    while (UART0_FR_R & UART_FR_RXFE);               // wait if uart0 rx fifo empty
    return UART0_DR_R & 0xFF;                        // get character from fifo
}

// Returns the status of the receive buffer
bool kbhitUart0()
{
    return !(UART0_FR_R & UART_FR_RXFE);
}

void parseFields(USER_DATA* data)
{
    char prevType = 'd';
    char currType;
    char c;

    data->fieldCount = 0;       // ensure field count is zeroed

    uint8_t i;                  // parsing index
    for (i = 0; i < MAX_CHARS + 1; i++) {
        c = data->buffer[i];

        if (c == 0)
            break;

        if ((c > 47 && c < 58) || c == '-' || c == '.') // number
            currType = 'n';

        else if (c > 64 && c < 91) { // uppercase
            currType = 'a';

            #ifdef CASE_INSENSITIVE
                data->buffer[i] = c + 32;
            #endif
        }
        else if (c > 96 && c < 123) // lowercase
            currType = 'a';

        else if (c == '_')
            currType = 'a';

        else { // delimit
            currType = 'd';
            data->buffer[i] = 0;
        }

        if (prevType == 'd' && currType != 'd') {
            if (data->fieldCount == MAX_FIELDS)
                break;

            data->fieldType[data->fieldCount] = currType;
            data->fieldPosition[data->fieldCount] = i;
            data->fieldCount++;
        }

        prevType = currType;
    }
}

char* getFieldString(USER_DATA* data, uint8_t fieldNumber)
{
    if (fieldNumber > data->fieldCount - 1)
        return NULL;
    return &data->buffer[data->fieldPosition[fieldNumber]];
}

int32_t getFieldInteger(USER_DATA* data, uint8_t fieldNumber)
{
    if (fieldNumber > data->fieldCount - 1 || data->fieldType[fieldNumber] != 'n')
        return 0;

    int32_t number = 0;
    bool isNegative = false;
    bool valid = false;
    char c;

    uint8_t i = data->fieldPosition[fieldNumber];
    if (data->buffer[i] == '-') {
        isNegative = true;
        i++;
    }

    for (; i < MAX_CHARS; i++) {
        c = data->buffer[i];

        if (c == 0) {
            valid = true;
            break;
        }

        c -= 48;

        if (c > 9)
            return 0;

        number = number * 10 + (int32_t) c;
    }

    if (!valid)
        return 0;

    if (isNegative)
        number = ~number + 1;

    return number;
}

uint32_t getFieldUnsignedInteger(USER_DATA* data, uint8_t fieldNumber)
{
    if (fieldNumber > data->fieldCount - 1 || data->fieldType[fieldNumber] != 'n')
        return 0;

    uint32_t number = 0;
    bool valid = false;
    char c;

    uint8_t i = data->fieldPosition[fieldNumber];
    if (data->buffer[i] == '-') {
        return number;
    }

    for (; i < MAX_CHARS; i++) {
        c = data->buffer[i];

        if (c == 0) {
            valid = true;
            break;
        }

        c -= 48;

        if (c > 9)
            return 0;

        number = number * 10 + (uint32_t) c;
    }

    if (!valid)
        return 0;

    return number;
}


void stringToLower(char* string)
{
    uint8_t i = 0;
    while (string[i]) {
        if (string[i] > 64 && string[i] < 91)
            string[i] += 32;
        i++;
    }
}


bool stringCompare(const char* string1, const char* string2, bool matchCase)
{
    if (!matchCase) {
        char string1_lower[MAX_CHARS + 1];
        char string2_lower[MAX_CHARS + 1];
        stringCopy(string1_lower, string1, MAX_CHARS);
        stringCopy(string2_lower, string2, MAX_CHARS);
        stringToLower(string1_lower);
        stringToLower(string2_lower);
        string1 = string1_lower;
        string2 = string2_lower;
    }

    uint8_t i = 0;
    for (; i < MAX_CHARS; i++) {
        if (string1[i] != string2[i])
            return false;
        if (string2[i] == 0)
            return true;
    }
    return false;
}


bool isCommand(USER_DATA* data, const char strCommand[], uint8_t minArguments)
{
    if (data->fieldCount - 1 < minArguments)
        return false;

    return stringCompare(&data->buffer[data->fieldPosition[0]], strCommand, false);
}

// Convert Unsigned Integer to Decimal String.
void uintToString(char* buffer, uint32_t number)
{
    if (!number) {          // if zero, write "0" with null terminator to buffer
        buffer[0] = '0';
        buffer[1] = '\0';
        return;
    }

    uint8_t i = 0;
    while (number) {        // store integer as string in reverse order
        buffer[i++] = (number % 10) + '0';      // ASCII  '0': 48
        number /= 10;
    }
    buffer[i] = '\0';          // NULL terminate the string

    uint8_t j = i - 1;      // end index        // reverse the string
    uint8_t m = i >> 1;     // middle index
    char temp;
    for (i = 0; i < m; i++) {
        temp = buffer[i];
        buffer[i] = buffer[j];
        buffer[j--] = temp;
    }
}

// Hex from nibble
uint8_t nibbleToHex (uint8_t nibble)
{
    if (nibble < 10)
        return nibble + '0';
    else {
        switch (nibble) {
            case 10:
                return 'A';
            case 11:
                return 'B';
            case 12:
                return 'C';
            case 13:
                return 'D';
            case 14:
                return 'E';
            case 15:
                return 'F';
            default:
                return '?';
        }
    }
}

// uint to hex string
void uintToStringHex(char* buffer, uint32_t number)
{
    buffer[0] = '0';
    buffer[1] = 'x';

    uint8_t i;
    uint8_t shift;
    for (i = 2, shift = 28; i < 10; ++i, shift -= 4) {
        buffer[i] = nibbleToHex((uint8_t) ((number >> shift) & 0b00001111));
    }
    buffer[i] = '\0';
}

// Hex in string to uint
uint32_t hexStrToUint(char* hexStr)
{
    uint32_t number = 0;
    char c;

    uint8_t i = 0;
    if (hexStr[0] == '0' && (hexStr[1] == 'x' || hexStr[1] == 'X')) {   // "0x" for hex
        i = 2;
    }

    while (hexStr[i] && i < 8) {
        c = hexStr[i];

        if (c > 47 && c < 58)        // number
            c -= 48;
        else if (c > 64 && c < 71)   // uppercase
            c -= 55;
        else if (c > 96 && c < 103)  // lowercase
            c -= 87;
        else
            return 0;

        number = number * 16 + (uint32_t) c;
        i++;
    }

    return number;
}

// True if proc_name is in table by comparing to proc_list
bool isProcess(USER_DATA* data, const char* proc_name)
{
    return stringCompare(&data->buffer[data->fieldPosition[0]], proc_name, false);
}

// Copies string
void stringCopy(char *dest, const char *src, uint32_t maxChars) {
    uint32_t count = 0;

    while (*src && count < maxChars) {  // copy until null found
        *dest++ = *src++;
        count++;
    }

    *dest = '\0';   // add new null to end
}

static void putHexDigit(uint8_t digit)
{
    char hex = (digit < 10) ? ('0' + digit) : ('A' + (digit - 10));
    putcUart0(hex);
}

void putHex32(uint32_t value)
{
    putcUart0('0');
    putcUart0('x');
    int i;
    for (i = 28; i >= 0; i -= 4)
    {
        putHexDigit((value >> i) & 0xF);
    }
}

void uintToStr(uint32_t value, char *str)
{
    int i = 0;
    if (value == 0)
    {
        str[i++] = '0';
    }
    else
    {
        while (value > 0)
        {
            str[i++] = (value % 10) + '0';
            value /= 10;
        }

        // reverse the string
        uint8_t j;
        for (j = 0; j < i / 2; j++)
        {
            char temp = str[j];
            str[j] = str[i - 1 - j];
            str[i - 1 - j] = temp;
        }
    }
    str[i] = '\0';
}
/*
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
*/

static char lowerChar(char c)
{
    if (c >= 'A' && c <= 'Z')
    {
        return (char)(c - 'A' + 'a');
    }
    return c;
}

// function that stores the inputed characters
void getsUart0(USER_DATA *data)
{
    uint8_t count = 0;
    while (true)
    {
        // idle yield
        while (!kbhitUart0())
        {
            //readPbs();
            yield();
        }

        char c = getcUart0();

        // handle backspace & delete
        if ((c == 8 || c == 127) && count > 0)
        {
            count--;
        }
        // handle return and lf
        else if (c == 13 || c == '\n')
        {
            break;
        }
        // store printable characters
        else if (c >= 32 && count < MAX_CHARS)
        {
            // downcase letters for case-insensitive parsing
            data->buffer[count++] = lowerChar(c);
        }

    }
    data->buffer[count] = '\0';
}
