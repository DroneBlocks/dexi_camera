#!/usr/bin/env python3
"""Write the MediaMTX config for the CSI cameras this board has.

Run by mediamtx.service before MediaMTX starts. Cameras are found the same way
dexi_bringup_cm5.launch.py finds them (probed sensor subdevices, cam0 port first),
so libcamera index 0 is /cam0 and index 1 is /cam1.

  cam         first camera, H.264 (hardware on CM4, software on CM5/Pi 5)
  cam_vision  first camera, 10 fps MJPEG for mediamtx_bridge.py (AprilTag, YOLO)
  cam1        second camera, H.264 only
"""
import glob
import os
import sys

# Sensor -> (width, height, sensor mode). The mode keeps the field of view the
# calibration files in config/ were made with; None lets libcamera choose.
PROFILES = {
    'imx219': (640, 480, '1640:1232'),
    'imx708': (768, 432, '2304:1296'),
    'imx708_wide': (768, 432, '2304:1296'),
    'ov9281': (640, 400, None),
}
DEFAULT = (640, 480, None)
SKIP = ('csi2', 'pisp-fe', 'dw9807', 'dw9714', 'ak7375')


def sensors():
    out = []
    for d in glob.glob('/sys/class/video4linux/v4l-subdev*'):
        try:
            name = open(os.path.join(d, 'name')).read().split()[0]
            of = os.path.realpath(os.path.join(d, 'device', 'of_node'))
        except OSError:
            continue
        if name in SKIP or '/devicetree/base/' not in of:
            continue
        port = 0 if '/i2c@88000/' in of else 1  # RP1: i2c@88000 = cam0 port
        out.append((port, of, name))
    return [n for _, _, n in sorted(out)]


def path(cam_id, sensor, bitrate, secondary=False):
    w, h, mode = PROFILES.get(sensor, DEFAULT)
    lines = ['    source: rpiCamera', f'    rpiCameraCamID: {cam_id}',
             f'    rpiCameraWidth: {w}', f'    rpiCameraHeight: {h}']
    if secondary:
        lines += ['    rpiCameraSecondary: true', '    rpiCameraFPS: 10', '    rpiCameraMJPEGQuality: 60']
    else:
        lines += ['    rpiCameraFPS: 30', f'    rpiCameraBitrate: {bitrate}', '    rpiCameraIDRPeriod: 30']
        if mode:
            lines.append(f'    rpiCameraMode: "{mode}"')
    return '\n'.join(lines)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/etc/mediamtx/mediamtx.yml'
    found = sensors()
    cfg = ['# Written by dexi_camera mediamtx_config.py at boot; edits are overwritten.',
           f'# Sensors found: {found or "none"}',
           'logLevel: warn', 'api: no', 'rtmp: no', 'hls: no', 'srt: no',
           'rtsp: yes', 'rtspAddress: :8554', 'rtspTransports: [tcp]',
           'webrtc: yes', 'webrtcAddress: :8889', 'webrtcLocalUDPAddress: :8189',
           'paths:']
    if found:
        cfg += ['  cam:', path(0, found[0], 1500000),
                '  cam_vision:', path(0, found[0], 0, secondary=True)]
    if len(found) > 1:
        cfg += ['  cam1:', path(1, found[1], 1000000)]
    if not found:
        cfg += ['  all_others:']
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        f.write('\n'.join(cfg) + '\n')
    print(f'mediamtx_config: {found or "no cameras"} -> {out}')


if __name__ == '__main__':
    main()
