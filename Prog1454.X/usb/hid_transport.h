#ifndef HID_TRANSPORT_H
#define HID_TRANSPORT_H
#include "usb.h"
#define HID_REPORT_SIZE 64
#define HID_REPORT_DESCRIPTOR_SIZE 29
/* Default: M2 queries. Set to 1 only to rebuild the old M1 echo diagnostic. */
#ifndef PK2_M1_ECHO
#define PK2_M1_ECHO 0
#endif
extern const uint8_t hid_report_descriptor[HID_REPORT_DESCRIPTOR_SIZE];
extern const uint8_t configDescriptor1[41];
void hid_transport_tasks(void);
#endif
