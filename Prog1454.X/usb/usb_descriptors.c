/* Original application descriptors. Identity for private compatibility testing. */
#include "hid_transport.h"
const USB_DEVICE_DESCRIPTOR device_dsc = {
    18, USB_DESCRIPTOR_DEVICE, 0x0200, 0, 0, 0, USB_EP0_BUFF_SIZE,
    0x04D8, 0x0033, 0x0001, 1, 2, 3, 1
};
/* One non-boot HID interface; unnumbered 64-byte input/output reports. */
const uint8_t hid_report_descriptor[HID_REPORT_DESCRIPTOR_SIZE] = {
    0x06,0x00,0xFF, 0x09,0x01, 0xA1,0x01,
    0x19,0x01, 0x29,0x40, 0x15,0x00, 0x26,0xFF,0x00,
    0x75,0x08, 0x95,0x40, 0x81,0x02,
    0x19,0x01, 0x29,0x40, 0x91,0x02, 0xC0
};
const uint8_t configDescriptor1[41] = {
    9,2,41,0,1,1,0,0x80,50, /* Bus powered, 100 mA declared. */
    9,4,0,0,2,3,0,0,0,
    9,0x21,0x11,0x01,0,1,0x22,HID_REPORT_DESCRIPTOR_SIZE,0,
    7,5,0x81,3,64,0,1,
    7,5,0x01,3,64,0,1
};
const struct { uint8_t length, type; uint16_t text[1]; } language = {4,3,{0x0409}};
const struct { uint8_t length, type; uint16_t text[21]; } manufacturer =
    {44,3,{'t','a','h','m','i','d','m','c','.','b','l','o','g','s','p','o','t','.','c','o','m'}};
const struct { uint8_t length, type; uint16_t text[13]; } product =
    {28,3,{'p','k','2','_','s','i','m','p','l','e','1','6','f'}};
/* Provision a different ASCII serial for every board; this is not a silicon UID. */
const struct { uint8_t length, type; uint16_t text[12]; } serial =
    {26,3,{'P','K','S','-','0','0','0','0','0','0','0','1'}};
const uint8_t *const USB_CD_Ptr[] = {configDescriptor1};
const uint8_t *const USB_SD_Ptr[USB_NUM_STRING_DESCRIPTORS] = {
    (const uint8_t *)&language, (const uint8_t *)&manufacturer,
    (const uint8_t *)&product, (const uint8_t *)&serial
};
