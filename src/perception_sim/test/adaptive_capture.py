"""Capture the visible portions of owned X11 windows in an isolated process."""
import argparse
import ctypes
import os
from pathlib import Path
import re
import subprocess
import time

from PIL import ImageGrab

from phase5_capture import owned_windows


def capture(root, suffix):
    lib = ctypes.CDLL('libX11.so.6')
    lib.XOpenDisplay.restype = ctypes.c_void_p
    lib.XRaiseWindow.argtypes = (ctypes.c_void_p, ctypes.c_ulong)
    lib.XSync.argtypes = (ctypes.c_void_p, ctypes.c_int)
    lib.XCloseDisplay.argtypes = (ctypes.c_void_p,)
    display = lib.XOpenDisplay(None)
    if not display:
        return False
    saved = False
    try:
        for label, window in owned_windows(os.environ['GZ_PARTITION']):
            lib.XRaiseWindow(display, window)
            lib.XSync(display, 0)
            time.sleep(.15)
            data = subprocess.check_output(['xwininfo', '-id', hex(window)], text=True)
            x, y, width, height = [
                int(re.search(pattern, data)[1]) for pattern in (
                    r'Absolute upper-left X:\s*(-?\d+)', r'Absolute upper-left Y:\s*(-?\d+)',
                    r'Width:\s*(\d+)', r'Height:\s*(\d+)')
            ]
            image = ImageGrab.grab(xdisplay=os.environ.get('DISPLAY', ':0'))
            left, top, right, bottom = max(0, x), max(0, y), min(image.width, x+width), min(image.height, y+height)
            if left < right and top < bottom:
                image.crop((left, top, right, bottom)).save(root/f'{label}{suffix}.jpg', quality=90)
                saved = True
    finally:
        lib.XCloseDisplay(display)
    return saved


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--suffix', default='')
    args = parser.parse_args()
    raise SystemExit(0 if capture(args.root, args.suffix) else 1)
