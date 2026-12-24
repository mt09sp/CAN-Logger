#include "modeconfig.h"
#include "canlog.h"
#include "tim.h"

/*
 * All three DIPs share the same convention: pull-up on the pin, so switch ON
 * reads RESET and means "selected".
 *
 * DIP_1 is the hard silent/active switchover. Silent is the OFF position on
 * purpose — in silent mode the peripheral cannot even ACK, so it physically
 * cannot disturb the bus. Active makes the logger a participant, where a
 * firmware bug stops being a logging problem and becomes the bike's problem.
 * That should never be the state you get by forgetting to set something.
 */
void ModeConfig_Read(SystemMode_t *mode)
{
    bool dip1 = (HAL_GPIO_ReadPin(DIP_1_GPIO_Port, DIP_1_Pin) == GPIO_PIN_RESET);
    bool dip2 = (HAL_GPIO_ReadPin(DIP_2_GPIO_Port, DIP_2_Pin) == GPIO_PIN_RESET);
    bool dip3 = (HAL_GPIO_ReadPin(DIP_3_GPIO_Port, DIP_3_Pin) == GPIO_PIN_RESET);

    /*
     * DIP_3 is read against DIP_1, not on its own.
     *
     *   DIP_1  DIP_3   mode
     *   off    off     silent logging          (the default)
     *   on     off     active poll, live on the bus
     *    x     on      USB drive
     *
     * DIP_3 ALONE SELECTS USB, and DIP_1 is not consulted. USB is one flip in
     * and one flip out, with DIP_1 left wherever it was, so there is nothing
     * to forget to restore — needing both switches moved each way invites
     * extra power cycles when one half is forgotten.
     *
     * Safe because USB mode never brings the CAN peripheral up at all —
     * USB_MODE_MAIN_LOOP() is entered in main.c before CANLog_Init() and does
     * not return. DIP_1 being on while DIP_3 is on cannot put a frame on the
     * bus; there is no controller initialised to put it there.
     */
    mode->can_active         = dip1;
    mode->kline_mode         = dip2;
    mode->usb_drive_mode     = dip3;
}
