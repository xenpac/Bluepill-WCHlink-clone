// target demo to test the printf over SWIO to minichlink -T


#include "ch32v003fun.h"
#include <stdio.h>

#define FUNCONF_USE_DEBUGPRINTF 1
#define FUNCONF_USE_UARTPRINTF  0

int main()
{
    SystemInit();

    // Optional: Wait for debugger to attach before printing
    while(!DebugPrintfBufferFree());

    int count = 0;
    while(1)
    {
        printf("Hello over SWIO! Count: %d\n", count++);
        Delay_Ms(500);
    }
}
