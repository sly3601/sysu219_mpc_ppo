"""Select a working GLX renderer before starting Gazebo Classic."""

import ctypes
import os
import re
import subprocess
import sys
from pathlib import Path


MESA = {'__GLX_VENDOR_LIBRARY_NAME': 'mesa'}
SOFTWARE = {**MESA, 'LIBGL_ALWAYS_SOFTWARE': '1'}
SOFTWARE_RENDERERS = ('llvmpipe', 'softpipe', 'swrast', 'software rasterizer')


def cached_nvidia_path():
    try:
        version = Path('/proc/driver/nvidia/version').read_text()
    except OSError:
        return None
    match = re.search(r'Kernel Module\s+(\d+(?:\.\d+)+)', version)
    if not match:
        return None
    cache = Path(os.environ.get('XDG_CACHE_HOME') or Path.home() / '.cache')
    library_dir = cache / 'sysu219' / 'nvidia-glx' / match[1]
    return library_dir if (library_dir / 'libGLX_nvidia.so.0').is_file() else None


def select_renderer(mode, plugin_libraries=''):
    if mode == 'true':
        return SOFTWARE, 'Gazebo 使用显式指定的 Mesa 软件渲染。'
    if mode == 'false' or not os.environ.get('DISPLAY'):
        return {}, 'Gazebo 使用系统渲染设置。'

    candidates = [({}, '系统 GLX')]
    matching_nvidia = cached_nvidia_path()
    if matching_nvidia:
        libraries = os.pathsep.join(filter(None, (str(matching_nvidia), plugin_libraries)))
        candidates.append(({'LD_LIBRARY_PATH': libraries, '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'},
                           '匹配当前内核的 NVIDIA 图形库'))
    candidates.extend(((MESA, 'Mesa GLX'), (SOFTWARE, 'Mesa 软件渲染')))
    fallback = None
    for variables, label in candidates:
        if variables is SOFTWARE and fallback:
            break
        try:
            probe = subprocess.run(
                [sys.executable, str(Path(__file__).resolve())],
                env={**os.environ, **variables}, capture_output=True, text=True, timeout=2,
            )
        except (OSError, subprocess.TimeoutExpired):
            continue
        renderer = probe.stdout.strip()
        if probe.returncode == 0 and renderer:
            selection = variables, f'Gazebo 使用{label}：{renderer}。'
            if not any(name in renderer.lower() for name in SOFTWARE_RENDERERS):
                return selection
            if fallback is None:
                fallback = selection
    if fallback:
        return fallback
    return {}, 'Gazebo 渲染预检未通过，沿用系统设置。请检查桌面和显卡驱动。'


def glx_renderer():
    # Run in a short-lived child: an X error can abort context creation.
    x11 = ctypes.CDLL('libX11.so.6')
    gl = ctypes.CDLL('libGL.so.1')
    ptr, integer, xid = ctypes.c_void_p, ctypes.c_int, ctypes.c_ulong
    ints = ctypes.POINTER(integer)

    class VisualInfo(ctypes.Structure):
        _fields_ = [('visual', ptr), ('visual_id', xid), ('screen', integer), ('depth', integer)]

    class WindowAttributes(ctypes.Structure):
        _fields_ = [
            ('background_pixmap', xid), ('background_pixel', xid),
            ('border_pixmap', xid), ('border_pixel', xid),
            ('bit_gravity', integer), ('window_gravity', integer), ('backing_store', integer),
            ('backing_planes', xid), ('backing_pixel', xid), ('save_under', integer),
            ('event_mask', ctypes.c_long), ('do_not_propagate_mask', ctypes.c_long),
            ('override_redirect', integer), ('colormap', xid), ('cursor', xid),
        ]

    def api(library, name, result, *arguments):
        call = getattr(library, name)
        call.restype = result
        call.argtypes = arguments
        return call

    display = api(x11, 'XOpenDisplay', ptr, ctypes.c_char_p)(None)
    if not display:
        return None
    screen = api(x11, 'XDefaultScreen', integer, ptr)(display)
    visual_attributes = (integer * 5)(4, 5, 12, 24, 0)  # RGBA, DOUBLEBUFFER, DEPTH_SIZE
    visual_info = api(gl, 'glXChooseVisual', ctypes.POINTER(VisualInfo), ptr, integer, ints)(
        display, screen, visual_attributes)
    if not visual_info:
        return None
    context = api(gl, 'glXCreateContext', ptr, ptr, ptr, ptr, integer)(display, visual_info, None, 1)
    if not context:
        return None

    # A hidden window tests the same drawable kind used by Gazebo and RViz.
    root = api(x11, 'XRootWindow', xid, ptr, integer)(display, screen)
    visual = visual_info.contents.visual
    attributes = WindowAttributes()
    attributes.colormap = api(x11, 'XCreateColormap', xid, ptr, xid, ptr, integer)(display, root, visual, 0)
    unsigned = ctypes.c_uint
    window = api(x11, 'XCreateWindow', xid, ptr, xid, integer, integer, unsigned, unsigned,
                 unsigned, integer, unsigned, ptr, xid, ctypes.POINTER(WindowAttributes))(
        display, root, 0, 0, 1, 1, 0, visual_info.contents.depth, 1, visual,
        (1 << 3) | (1 << 13), ctypes.byref(attributes))  # CWBorderPixel | CWColormap
    if not window or not api(gl, 'glXMakeCurrent', integer, ptr, xid, ptr)(display, window, context):
        return None
    return api(gl, 'glGetString', ctypes.c_char_p, ctypes.c_uint)(0x1F01)  # GL_RENDERER


if __name__ == '__main__':
    renderer = glx_renderer()
    if renderer:
        print(renderer.decode(errors='replace'))
    sys.exit(0 if renderer else 1)
