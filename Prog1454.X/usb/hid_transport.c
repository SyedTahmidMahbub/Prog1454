/* Polled HID transport. M2 command mode is the default; M1 echo is optional. */
#include <string.h>
#include "hid_transport.h"
#include "../protocol/pk2_commands.h"
#include "../icsp/icsp.h"
extern volatile CTRL_TRF_SETUP SetupPkt CTRL_TRF_SETUP_ADDR_TAG;
static uint8_t rx[HID_REPORT_SIZE] __at(0x2080);
static uint8_t tx[HID_REPORT_SIZE] __at(0x20C0);
static uint8_t control_report[HID_REPORT_SIZE];
static USB_HANDLE rx_handle;
static USB_HANDLE tx_handle;
static bool control_pending;
static bool tx_valid;
static uint8_t idle_rate;
static uint32_t last_sent;

static void control_received(void)
{
    /* The stack can also call this on an early status/timeout. Only accept
     * reports whose entire data stage actually arrived.
     */
    if (outPipes[0].wCount.Val == 0u) control_pending = true;
}

static bool prepare_reply(const uint8_t *request)
{
#if PK2_M1_ECHO
    memcpy(tx, request, HID_REPORT_SIZE);
    return true;
#else
    if (m3_is_packet(request)) {
        m3_process_report(request, tx);
        return true;
    }
    /* Cancel bench operations, but retain a recognized script read session
     * across its entry/read reports. The independent deadline still runs. */
    if (!m3_pk2_active()) m3_stop(M3_RESULT_PK2_TRAFFIC);
    return pk2_process_report(request, tx);
#endif
}

static void class_request(void)
{
    if (SetupPkt.wIndex != 0) return;
    if (SetupPkt.bmRequestType == 0x81 && SetupPkt.bRequest == 6) {
        if (SetupPkt.wValue == 0x2200) {
            USBEP0SendROMPtr(hid_report_descriptor, HID_REPORT_DESCRIPTOR_SIZE, USB_EP0_INCLUDE_ZERO);
        } else if (SetupPkt.wValue == 0x2100) {
            USBEP0SendROMPtr(&configDescriptor1[18], 9, USB_EP0_INCLUDE_ZERO);
        }
    } else if (SetupPkt.bmRequestType == 0xA1) {
        if (SetupPkt.bRequest == 1 && SetupPkt.wValue == 0x0100) { /* GET_REPORT input */
            /* Read TX directly. Tasks below freeze TX until EP0 has copied all
             * remaining bytes into CtrlTrfData, saving a 64-byte snapshot.
             */
            USBEP0SendRAMPtr(tx, HID_REPORT_SIZE, USB_EP0_INCLUDE_ZERO);
        } else if (SetupPkt.bRequest == 2 && SetupPkt.wValue == 0 && SetupPkt.wLength == 1) {
            USBEP0SendRAMPtr(&idle_rate, 1, USB_EP0_INCLUDE_ZERO);
        }
    } else if (SetupPkt.bmRequestType == 0x21) {
        if (SetupPkt.bRequest == 0x0A && SetupPkt.W_Value.byte.LB == 0 && SetupPkt.wLength == 0) {
            idle_rate = SetupPkt.W_Value.byte.HB;
            last_sent = USBGet1msTickCount();
            USBEP0Transmit(USB_EP0_NO_DATA);
        } else if (SetupPkt.bRequest == 9 && SetupPkt.wValue == 0x0200 &&
                   SetupPkt.wLength == HID_REPORT_SIZE && !control_pending) {
            USBEP0Receive(control_report, HID_REPORT_SIZE, control_received);
        }
    }
    /* Other class requests (including boot protocol) remain stalled. */
}

bool USER_USB_CALLBACK_EVENT_HANDLER(USB_EVENT event, void *data, uint16_t size)
{
    (void)data;
    (void)size;
    if ((int)event == EVENT_CONFIGURED) {
        m3_stop(M3_RESULT_USB_LOST);
        memset(tx, 0, HID_REPORT_SIZE);
        tx_handle = 0;
        control_pending = false;
        tx_valid = false;
        pk2_commands_initialize();
        idle_rate = 0;
        last_sent = USBGet1msTickCount();
        USBEnableEndpoint(1, USB_IN_ENABLED | USB_OUT_ENABLED | USB_HANDSHAKE_ENABLED | USB_DISALLOW_SETUP);
        rx_handle = USBTransferOnePacket(1, OUT_FROM_HOST, rx, HID_REPORT_SIZE);
    } else if ((int)event == EVENT_EP0_REQUEST) {
        class_request();
    }
    return true;
}

void hid_transport_tasks(void)
{
    if (USBGetDeviceState() != CONFIGURED_STATE || USBIsDeviceSuspended()) return;
    if (USBHandleBusy(tx_handle)) return;
    /* busy alone is insufficient: this stack leaves it set after a read.
     * wCount tracks bytes still referencing the source RAM. Once zero, even
     * the final packet has been copied into the stack's own EP0 buffer.
     */
    if (inPipes[0].info.bits.busy && inPipes[0].wCount.Val != 0u) return;
    if (control_pending) {
        control_pending = false;
        if (!prepare_reply(control_report)) return;
    } else if (!USBHandleBusy(rx_handle)) {
        if (USBHandleGetLength(rx_handle) != HID_REPORT_SIZE) {
            rx_handle = USBTransferOnePacket(1, OUT_FROM_HOST, rx, HID_REPORT_SIZE);
            return; /* Reject short packets without echoing stale bytes. */
        }
        bool reply_ready = prepare_reply(rx);
        rx_handle = USBTransferOnePacket(1, OUT_FROM_HOST, rx, HID_REPORT_SIZE);
        if (!reply_ready) return;
    } else if (!tx_valid || !idle_rate || (USBGet1msTickCount() - last_sent) < ((uint16_t)idle_rate * 4u)) {
        return;
    }
    tx_handle = USBTransferOnePacket(1, IN_TO_HOST, tx, HID_REPORT_SIZE);
    tx_valid = true;
    last_sent = USBGet1msTickCount();
}
