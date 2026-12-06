"""Capture owned X11 windows for WSLg verification."""
import ctypes as xlib
import os
from pathlib import Path
import re
import subprocess
import time


class XImage(xlib.Structure):
    _fields_ = [(key, xlib.c_int) for key in ('width', 'height', 'offset', 'format')] + [
        ('data', xlib.c_void_p)] + [(key, xlib.c_int) for key in (
            'byte_order', 'bitmap_unit', 'bitmap_bit_order', 'bitmap_pad',
            'depth', 'bytes_per_line', 'bits_per_pixel')]


def owned_windows(partition):
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True)
    candidates = re.findall(r'^\s*(0x\w+) "([^"]+)"', tree, flags=re.M)
    for token, title in candidates:
        name = ('rviz' if '- RViz' in title else 'gazebo' if title == 'Gazebo Sim'
                else 'dashboard' if title == 'Residential Object Search · Operator' else '')
        if not name:
            continue
        properties = subprocess.check_output(['xprop', '-id', token, '_NET_WM_PID'], text=True)
        match = re.search(r'= (\d+)', properties)
        if match:
            pid = int(match[1])
            try:
                env = Path(f'/proc/{pid}/environ').read_bytes().split(b'\0')
            except OSError:
                continue
            if (f'GZ_PARTITION={partition}'.encode() in env
                    or (name == 'dashboard' and pid == os.getpid())):
                yield name, int(token, 16)


def capture(directory, partition, suffix='', *, dashboard_window=None):
    from PIL import Image

    lib = xlib.CDLL('libX11.so.6')
    lib.XOpenDisplay.restype = xlib.c_void_p
    lib.XGetImage.argtypes = [xlib.c_void_p, xlib.c_ulong, xlib.c_int, xlib.c_int,
                              xlib.c_uint, xlib.c_uint, xlib.c_ulong, xlib.c_int]
    lib.XGetImage.restype = xlib.POINTER(XImage)
    lib.XDestroyImage.argtypes = [xlib.POINTER(XImage)]
    display = lib.XOpenDisplay(None)
    if not display:
        return []
    saved = []
    try:
        windows = ([('dashboard', dashboard_window)] if dashboard_window is not None
                   else owned_windows(partition))
        for name, window in windows:
            raw = subprocess.check_output(['xwininfo', '-id', hex(window)], text=True)
            width = int(re.search(r'Width:\s*(\d+)', raw)[1])
            height = int(re.search(r'Height:\s*(\d+)', raw)[1])
            lib.XRaiseWindow(xlib.c_void_p(display), xlib.c_ulong(window))
            lib.XSync(xlib.c_void_p(display), 0)
            time.sleep(.18)
            pointer = lib.XGetImage(display, window, 0, 0, width, height, ~0, 2)
            if not pointer:
                continue
            try:
                data = pointer.contents
                if data.bits_per_pixel == 32:
                    pixels = xlib.string_at(data.data, data.bytes_per_line * height)
                    picture = Image.frombytes('RGB', (width, height), pixels,
                                              'raw', 'BGRX', data.bytes_per_line)
                    picture.save(directory / f'{name}{suffix}.jpg', quality=90)
                    saved.append(name)
            finally:
                lib.XDestroyImage(pointer)
    finally:
        lib.XCloseDisplay(xlib.c_void_p(display))
    return saved
