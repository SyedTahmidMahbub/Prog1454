# USB library provenance

The following files were copied from
`deprecated/72master2020fw.X/mcc_generated_files/usb/` in this workspace:
`usb_device.c`, `usb_device.h`, `usb_device_local.h`, `usb_common.h`,
`usb_ch9.h`, `usb_hal.h`, `usb_hal_pic16f1.h`, `fixed_address_memory.h`, `usb.h`.
They identify Microchip USB Library 2.13.0 and carry Microchip's Apache 2.0
license headers. Those headers are retained; see LICENSE-2.0.txt.
No original PICkit 2 firmware has been imported.

Local changes: usb.h no longer includes the unused CDC class header;
usb_device.c explicitly casts two bounded 16-bit counts to 8-bit counts for
XC8 3.10. usb_device_config.h, usb_descriptors.c and hid_transport.* are new
application files, not copies of the old CDC implementation.
