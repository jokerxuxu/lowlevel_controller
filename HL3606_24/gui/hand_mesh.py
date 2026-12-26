"""Off-screen rendering for the Tk hand selector. One context serves both panels."""

import atexit
import ctypes
from functools import cache
from pathlib import Path
import sys

import glfw
import numpy as np
from OpenGL import GL


# Hand assembly part numbers, proximal to distal. Parts 18–37 are ligaments.
PHALANGES = {
    "thumb": (9, 10, 11), "index": (16, 15, 17), "middle": (4, 3, 5),
    "ring": (13, 12, 14), "little": (7, 6, 8),
}


class HandMesh:
    def __init__(self):
        with np.load(Path(__file__).with_name("right_hand.npz")) as data:
            self.vertices = data["xyz"].astype("f") / 100  # hundredths of a millimetre
            self.normals = data["normal"].astype("f") / 127
            self.light = 0.54 + 0.46 * data["visibility"].astype("f") / 255
            self.faces = data["faces"]
            self.parts = data["part"]
        # GLFW otherwise changes the process DPI mode after Tk has measured its fonts.
        if sys.platform == "win32":
            user32 = ctypes.WinDLL("user32")
            if hasattr(user32, "SetProcessDpiAwarenessContext"):
                user32.GetThreadDpiAwarenessContext.restype = ctypes.c_void_p
                user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(user32.GetThreadDpiAwarenessContext()))
        if not glfw.init():
            raise RuntimeError("无法初始化 GLFW")
        atexit.register(glfw.terminate)
        glfw.window_hint(glfw.VISIBLE, glfw.FALSE)
        glfw.window_hint(glfw.SAMPLES, 0)
        self.window = glfw.create_window(640, 512, "Hand", None, None)
        if not self.window:
            raise RuntimeError("无法创建 OpenGL 上下文")
        glfw.make_context_current(self.window)
        GL.glEnable(GL.GL_DEPTH_TEST)
        GL.glEnableClientState(GL.GL_VERTEX_ARRAY)
        GL.glEnableClientState(GL.GL_COLOR_ARRAY)
        GL.glPixelStorei(GL.GL_PACK_ALIGNMENT, 1)
        GL.glClearColor(242 / 255, 247 / 255, 251 / 255, 1)

        self.fbo = GL.glGenFramebuffers(1)
        self.color, self.depth = GL.glGenRenderbuffers(2)
        self.size = None

    def bind_target(self, width, height):
        # Never read the default buffer of a hidden or asynchronously resized window.
        glfw.make_context_current(self.window)
        GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self.fbo)
        if self.size != (width, height):
            self.size = None
            for buf, fmt, attachment in (
                (self.color, GL.GL_RGBA8, GL.GL_COLOR_ATTACHMENT0),
                (self.depth, GL.GL_DEPTH_COMPONENT24, GL.GL_DEPTH_ATTACHMENT),
            ):
                GL.glBindRenderbuffer(GL.GL_RENDERBUFFER, buf)
                GL.glRenderbufferStorage(GL.GL_RENDERBUFFER, fmt, width, height)
                GL.glFramebufferRenderbuffer(GL.GL_FRAMEBUFFER, attachment, GL.GL_RENDERBUFFER, buf)
            if GL.glCheckFramebufferStatus(GL.GL_FRAMEBUFFER) != GL.GL_FRAMEBUFFER_COMPLETE:
                raise RuntimeError("离屏帧缓冲不可用")
            self.size = width, height
        GL.glDrawBuffer(GL.GL_COLOR_ATTACHMENT0)
        GL.glReadBuffer(GL.GL_COLOR_ATTACHMENT0)

    def render(self, width, height, origin, rotation, center, scale, selected, geometry=None):
        self.bind_target(width, height)
        cx, cy = center
        GL.glViewport(0, 0, width, height)
        GL.glClear(GL.GL_COLOR_BUFFER_BIT | GL.GL_DEPTH_BUFFER_BIT)
        GL.glLoadIdentity()
        # The first row read back from the framebuffer is the top row in Tk.
        GL.glOrtho(-cx / scale, (width - cx) / scale, cy / scale, (cy - height) / scale, -160, 160)
        view = np.asarray(rotation, dtype="f").T
        if geometry is None:
            vertices, normals, parts, faces, light = (self.vertices, self.normals,
                                                      self.parts, self.faces, self.light)
        else:
            vertices, normals, parts, faces = geometry
            light = 1.0
        xyz = (vertices - np.asarray(origin, dtype="f")) @ view
        x, y, z = (normals @ view).T
        key = np.maximum(0, -0.46 * x + 0.62 * y + 0.63 * z)
        rim = np.maximum(0, 0.88 * x + 0.36 * y - 0.31 * z)
        shade = light * (0.47 + 0.57 * key + 0.32 * rim)
        palette = np.empty((38, 3), dtype="f")
        palette[:18] = (0.76, 0.85, 0.93)
        palette[18:] = (0.34, 0.52, 0.67)
        for joint in selected:
            finger, kind = joint.split("_", 1)
            if finger == "wrist":
                part = 1
            else:
                keys = ("cmc", "mcp", "ip") if finger == "thumb" else ("mcp", "pip", "dip")
                part = PHALANGES[finger][0 if kind.startswith("side") else keys.index(kind)]
            palette[part] = (0.26, 0.72, 0.94)
        colors = palette[parts] * shade[:, None]
        GL.glVertexPointer(3, GL.GL_FLOAT, 0, xyz)
        GL.glColorPointer(3, GL.GL_FLOAT, 0, colors)
        GL.glDrawElements(GL.GL_TRIANGLES, faces.size, GL.GL_UNSIGNED_SHORT, faces)
        pixels = bytes(GL.glReadPixels(0, 0, width, height, GL.GL_RGB, GL.GL_UNSIGNED_BYTE))
        if len(pixels) != width*height*3 or not np.frombuffer(pixels, np.uint8).any():
            raise RuntimeError("OpenGL 返回空白帧")
        return pixels


@cache
def hand_mesh():
    return HandMesh()
