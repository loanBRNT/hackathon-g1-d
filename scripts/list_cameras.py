"""List the RealSense cameras connected to this machine (serial number, USB port, USB type).

    python scripts/list_cameras.py

Put the serial (or a unique part of the USB port) in config/real.yaml, or pass it on the command line.
"""

from g1d_control.camera.realsense import list_devices


def main() -> None:
    """Print the connected RealSense cameras."""
    devices = list_devices()
    if not devices:
        print("No RealSense found (USB cable? `lsusb | grep -i intel`, udev rules of librealsense?)")
    for d in devices:
        print(f"{d.name}  serial={d.serial}  usb={d.usb_type}  firmware={d.firmware}\n  port={d.usb_port}")


if __name__ == "__main__":
    main()
