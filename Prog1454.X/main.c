#include <xc.h>
#include "board.h"
#include "usb/hid_transport.h"
#include "icsp/icsp.h"

void main(void)
{
    board_initialize();
    USBDeviceInit();
    m3_initialize();
    /* USB remains polled. M3 clock bursts are bounded; Timer2 stays active. */
    for (;;) {
        USBDeviceTasks();
        m3_tasks(USBGetDeviceState() == CONFIGURED_STATE && !USBIsDeviceSuspended());
        hid_transport_tasks();
        LATCbits.LATC4 = (USBGetDeviceState() == CONFIGURED_STATE && !USBIsDeviceSuspended());
    }
}
