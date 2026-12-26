"""Check the installed Ubuntu udev policy against synthetic USB serial ports."""

import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory


def check_port(folder: Path, vendor: str, product: str, expected: bool):
    device = folder / "port.umockdev"
    device.write_text(
        f"""P: /devices/usb1/1-1
E: SUBSYSTEM=usb
E: DEVTYPE=usb_device
A: idVendor={vendor}\\n
A: idProduct={product}\\n

P: /devices/usb1/1-1/1-1:1.0
E: SUBSYSTEM=usb
E: DEVTYPE=usb_interface
A: bInterfaceNumber=00\\n

P: /devices/usb1/1-1/1-1:1.0/tty/ttyACM0
N: ttyACM0
E: DEVNAME=/dev/ttyACM0
E: SUBSYSTEM=tty
E: MAJOR=166
E: MINOR=0
A: dev=166:0\\n
""",
        encoding="ascii",
    )
    result = subprocess.run(
        ["umockdev-run", "-d", device, "--", "udevadm", "test", "--action=add",
         "/sys/class/tty/ttyACM0"],
        check=True, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
    )
    # The seat rule runs after a device is tagged. A tag set too late has no effect.
    if ("run: 'uaccess'" in result.stdout.splitlines()) != expected:
        raise RuntimeError(f"Unexpected access for {vendor}:{product}\n{result.stdout}")


if __name__ == "__main__":
    subprocess.run(["udevadm", "verify", "/usr/lib/udev/rules.d/70-ozton-v5.rules"], check=True)
    with TemporaryDirectory() as directory:
        folder = Path(directory)
        check_port(folder, "2888", "0501", True)   # V5 Brain
        check_port(folder, "2888", "0503", True)   # V5 Controller
        check_port(folder, "2888", "ffff", False)
        check_port(folder, "abcd", "0501", False)
