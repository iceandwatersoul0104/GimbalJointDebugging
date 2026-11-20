"""Diagnose why pyOCD cannot open the CMSIS-DAP v2 (bulk) interface.

pyOCD prefers libusb_package's bundled libusb over the system one, so this uses
the same importer; a bare ``usb.core.find`` can miss the device purely because
no libusb DLL was found on PATH, which would look like a probe fault.
"""

VID = 0xFAED
PIDS = (0x4873, 0x4874)

try:
    from libusb_package import find as usb_find
    print('using libusb_package.find')
except ImportError as exc:
    print('libusb_package missing (%s), falling back to usb.core.find' % exc)
    from usb.core import find as usb_find

import usb.core


def main():
    for pid in PIDS:
        try:
            devs = list(usb_find(find_all=True, idVendor=VID, idProduct=pid))
        except Exception as exc:
            print('pid=0x%04X find FAILED: %r' % (pid, exc))
            continue
        print('pid=0x%04X devices=%d' % (pid, len(devs)))
        for d in devs:
            print('  bus=%s addr=%s product=%r serial=%r'
                  % (d.bus, d.address, d.product, d.serial_number))
            try:
                cfg = d.get_active_configuration()
            except Exception as exc:
                print('    get_active_configuration FAILED: %r' % exc)
                continue
            try:
                for intf in cfg:
                    print('    interface %d class=0x%02X subclass=0x%02X proto=0x%02X ep=%d'
                          % (intf.bInterfaceNumber, intf.bInterfaceClass,
                             intf.bInterfaceSubClass, intf.bInterfaceProtocol,
                             intf.bNumEndpoints))
            except Exception as exc:
                print('    interface walk FAILED: %r' % exc)


if __name__ == '__main__':
    main()
