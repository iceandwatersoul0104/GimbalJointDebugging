"""Walk pyOCD's own CMSIS-DAP v2 match predicates against the live device.

``Probe not found`` from the open path while the listing path still shows the
probe means one of these predicates returns False. Testing them one by one
turns that into a named step instead of a guess.
"""

import usb.core
import usb.util
from libusb_package import find as usb_find

from pyocd.probe.pydapaccess.interface.common import filter_device_by_class
from pyocd.probe.pydapaccess.interface.pyusb_v2_backend import (
    HasCmsisDapv2Interface,
    _match_cmsis_dap_v2_interface,
)

SERIAL = 'b6e84c58'


def main():
    dev = usb_find(idVendor=0xFAED, idProduct=0x4874)
    if dev is None:
        print('device absent')
        return
    print('device     : bus=%s addr=%s bDeviceClass=0x%02X serial=%r'
          % (dev.bus, dev.address, dev.bDeviceClass, dev.serial_number))

    print('filter_device_by_class -> %s (True means excluded)'
          % filter_device_by_class(dev.idVendor, dev.idProduct, dev.bDeviceClass))

    try:
        cfg = dev.get_active_configuration()
        print('get_active_configuration -> ok')
    except Exception as exc:
        print('get_active_configuration -> FAILED %r' % exc)
        return

    intf = usb.util.find_descriptor(cfg, custom_match=_match_cmsis_dap_v2_interface)
    print('_match_cmsis_dap_v2_interface -> %s' % (
        'interface %d' % intf.bInterfaceNumber if intf is not None else 'None'))

    print('HasCmsisDapv2Interface(serial) -> %s' % HasCmsisDapv2Interface(SERIAL)(dev))
    print('HasCmsisDapv2Interface()       -> %s' % HasCmsisDapv2Interface()(dev))

    found = usb_find(custom_match=HasCmsisDapv2Interface(SERIAL))
    print('usb_find(custom_match, serial) -> %s' % found)

    # Enumerate rather than single-find: the probe-listing path uses this shape.
    all_match = list(usb_find(find_all=True, custom_match=HasCmsisDapv2Interface(SERIAL)))
    print('usb_find(find_all, custom_match) -> %d device(s)' % len(all_match))

    # Same enumeration narrowed by VID/PID, which skips every unrelated device
    # on the bus and therefore any exception they raise inside the predicate.
    vid_pid = list(usb_find(find_all=True, idVendor=0xFAED, idProduct=0x4874,
                            custom_match=HasCmsisDapv2Interface(SERIAL)))
    print('usb_find(find_all, VID/PID, custom_match) -> %d device(s)' % len(vid_pid))

    print('HasCmsisDapv2Interface(uppercase serial) -> %s'
          % HasCmsisDapv2Interface(SERIAL.upper())(dev))


if __name__ == '__main__':
    main()
