#include "hal_comm.h"
#include "bsp_uart.h"

#include <stdarg.h>
#include <stdio.h>

void HalComm_Init(void)
{
    BspUart_Init();
}

void HalComm_SendString(const char *s)
{
    if (s != 0)
    {
        BspUart_Puts(s);
    }
}

void HalComm_Printf(const char *fmt, ...)
{
    char buf[128];
    va_list ap;

    if (fmt == 0)
    {
        return;
    }

    va_start(ap, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    BspUart_Puts(buf);
}
