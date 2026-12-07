#!/usr/bin/env python3
"""Match the camera overlays in config.txt to the sensors actually plugged in.

Run by camera-detect.service early at boot, before mediamtx and dexi. For each
CSI port whose sensor driver did not bind, power the port, read the sensor's
chip ID over I2C, and rewrite that port's dtoverlay line. If any line changed,
reboot once; the next boot binds the right drivers and changes nothing, so it
cannot loop. An empty port keeps its line.

Ports whose power is switched lose it when the wrong driver fails, and the
regulator keeps the GPIO, so power is driven around it:
  cm5      cam0: RP1 GPIO 34 via pinctrl     cam1: always on
  ark_cm4  cam0: always on                   cam1: firmware GPIO 133 via vcmailbox

    camera_detect.py [--dry-run] [--no-reboot]
"""
import ctypes
import fcntl
import glob
import os
import re
import shutil
import struct
import subprocess
import sys
import time

# Port -> (I2C bus of_node suffix, power on, power off). None = always powered.
PLATFORMS = {
    'cm5': {
        0: ('/rp1/i2c@88000', ['pinctrl', 'set', '34', 'op', 'dh'], ['pinctrl', 'set', '34', 'op', 'dl']),
        1: ('/rp1/i2c@70000', None, None),
    },
    'ark_cm4': {
        0: ('/i2c0mux/i2c@0', None, None),
        1: ('/i2c0mux/i2c@1', ['vcmailbox', '0x00038041', '8', '8', '133', '1'],
            ['vcmailbox', '0x00038041', '8', '8', '133', '0']),
    },
}

# (I2C address, 16-bit chip ID register, expected ID, sensor). First match wins.
SENSORS = [
    (0x1a, 0x0016, 0x0708, 'imx708'),
    (0x1a, 0x0016, 0x0477, 'imx477'),
    (0x10, 0x0000, 0x0219, 'imx219'),
    (0x60, 0x300a, 0x9281, 'ov9281'),
    (0x36, 0x300a, 0x5647, 'ov5647'),
]
# Kernel driver names; the ov9281 overlay binds the ov9282 driver.
DRIVERS = {'imx219', 'imx477', 'imx708', 'ov5647', 'ov9282'}
OVERLAY = re.compile(r'^dtoverlay=(imx219|imx477|imx708|ov5647|ov9281),cam(\d)\b.*$', re.M)
I2C_RDWR, I2C_M_RD = 0x0707, 0x0001


def log(msg):
    print(f'camera_detect: {msg}', flush=True)


class Msg(ctypes.Structure):
    _fields_ = [('addr', ctypes.c_uint16), ('flags', ctypes.c_uint16),
                ('len', ctypes.c_uint16), ('buf', ctypes.c_char_p)]


class RdWr(ctypes.Structure):
    _fields_ = [('msgs', ctypes.POINTER(Msg)), ('nmsgs', ctypes.c_uint32)]


def read_id(bus, addr, reg):
    """Read a 16-bit big-endian register, or None if nothing answers."""
    out = ctypes.create_string_buffer(2)
    msgs = (Msg * 2)(Msg(addr, 0, 2, struct.pack('>H', reg)), Msg(addr, I2C_M_RD, 2, ctypes.cast(out, ctypes.c_char_p)))
    try:
        with open(f'/dev/i2c-{bus}', 'rb+', buffering=0) as f:
            fcntl.ioctl(f, I2C_RDWR, RdWr(msgs, 2))
    except OSError:
        return None
    return struct.unpack('>H', out.raw)[0]


def present(bus, addr):
    """True if anything acknowledges a one-byte read. Reads only: never writes to the device."""
    out = ctypes.create_string_buffer(1)
    msgs = (Msg * 1)(Msg(addr, I2C_M_RD, 1, ctypes.cast(out, ctypes.c_char_p)))
    try:
        with open(f'/dev/i2c-{bus}', 'rb+', buffering=0) as f:
            fcntl.ioctl(f, I2C_RDWR, RdWr(msgs, 1))
        return True
    except OSError:
        return False


def bus_for(suffix):
    for d in glob.glob('/sys/bus/i2c/devices/i2c-*'):
        of = os.path.realpath(os.path.join(d, 'of_node'))
        if of.endswith(suffix):
            return int(d.rsplit('-', 1)[1])
    return None


def bound(bus):
    """True if a camera sensor driver is bound on this bus."""
    for dev in glob.glob(f'/sys/bus/i2c/devices/{bus}-00*'):
        drv = os.path.realpath(os.path.join(dev, 'driver'))
        if os.path.basename(drv) in DRIVERS:
            return True
    return False


def detect(bus, on, off):
    if on:
        subprocess.run(on, check=True, capture_output=True)
        time.sleep(0.3)
    try:
        for addr, reg, want, name in SENSORS:
            got = read_id(bus, addr, reg)
            if got == want:
                # A genuine Pi Camera 3 has its focus motor at 0x0c; the Arducam fixed-focus one does not.
                if name == 'imx708' and not present(bus, 0x0c):
                    return 'imx708', ',vcm=0,rotation=0'
                return name, ''
        return None, ''
    finally:
        if off:
            subprocess.run(off, capture_output=True)


def main():
    dry, reboot = '--dry-run' in sys.argv, '--no-reboot' not in sys.argv and '--dry-run' not in sys.argv
    platform = open('/etc/dexi-platform').read().strip() if os.path.exists('/etc/dexi-platform') else ''
    ports = PLATFORMS.get(platform)
    if not ports:
        log(f'no port map for platform "{platform}", nothing to do')
        return
    cfg_path = '/boot/firmware/config.txt' if os.path.exists('/boot/firmware/config.txt') else '/boot/config.txt'
    cfg = open(cfg_path).read()
    lines = {int(m.group(2)): m for m in OVERLAY.finditer(cfg)}

    new = cfg
    for port, (suffix, on, off) in sorted(ports.items()):
        bus = bus_for(suffix)
        if bus is None:
            log(f'cam{port}: no I2C bus ({suffix}); config.txt needs a camera line for this port')
            continue
        if bound(bus):
            log(f'cam{port}: driver bound, ok')
            continue
        sensor, params = detect(bus, on, off)
        if not sensor:
            log(f'cam{port}: empty')
            continue
        line = f'dtoverlay={sensor},cam{port}{params}'
        old = lines.get(port)
        if old and old.group(1) == sensor:
            log(f'cam{port}: {sensor} found and already configured; its driver did not bind, not rebooting')
            continue
        log(f'cam{port}: {sensor} found, config had {old.group(0) if old else "no line"}; writing {line}')
        new = new.replace(old.group(0), line) if old else new.rstrip('\n') + f'\n{line}\n'

    if new == cfg:
        return
    if dry:
        log('dry run, config.txt not changed')
        return
    shutil.copy2(cfg_path, cfg_path + '.camera-detect.bak')
    with open(cfg_path + '.tmp', 'w') as f:
        f.write(new)
    os.replace(cfg_path + '.tmp', cfg_path)
    os.sync()
    if reboot:
        log('rebooting to load the new camera overlays')
        subprocess.run(['systemctl', 'reboot'])


if __name__ == '__main__':
    main()
