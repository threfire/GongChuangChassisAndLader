#include "Emm_V5.h"
#include "bsp_fdcan.h"

static void emm_send(const uint8_t *cmd, uint16_t length)
{
    USER_can_SendCmd(&hfdcan1, (uint8_t *)cmd, length);
}

void Emm_V5_En_Control(uint8_t addr, bool state, bool snF)
{
    uint8_t cmd[6] = {addr, 0xF3U, 0xABU, state ? 0x01U : 0x00U,
                      snF ? 0x01U : 0x00U, 0x6BU};
    emm_send(cmd, sizeof(cmd));
}

void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF)
{
    uint8_t cmd[8] = {
        addr, 0xF6U, dir, (uint8_t)(vel >> 8), (uint8_t)vel, acc,
        snF ? 0x01U : 0x00U, 0x6BU
    };
    emm_send(cmd, sizeof(cmd));
}
