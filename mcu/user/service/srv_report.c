#include "srv_report.h"
#include "hal_comm.h"

static const char *const s_state_name[] =
{
    "INIT",
    "IDLE",
    "CALIB",
    "ALIGN",
    "OPEN_LOOP",
    "CLOSED_LOOP",
    "FAULT"
};

void SrvReport_Boot(void)
{
    HalComm_SendString("\r\nPMSM current loop: P0/P1 skeleton ready\r\n");
}

void SrvReport_State(uint8_t state)
{
    if (state < (uint8_t)(sizeof(s_state_name) / sizeof(s_state_name[0])))
    {
        HalComm_Printf("state=%s\r\n", s_state_name[state]);
    }
    else
    {
        HalComm_Printf("state=%u\r\n", (unsigned int)state);
    }
}
