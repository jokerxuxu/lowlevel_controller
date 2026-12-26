"""Run with PYOPENGL_PLATFORM=egl MUJOCO_GL=egl python -m unittest test_render_egl."""
import os
import unittest
from unittest.mock import patch


@unittest.skipUnless(os.environ.get('PYOPENGL_PLATFORM') == 'egl', 'requires EGL')
class OffscreenTest(unittest.TestCase):
    def test_resize(self):
        from mujoco.egl import GLContext
        import hand_mesh
        import numpy as np
        from hand_pose import Hand
        from hand_diagram import ORIGIN, camera
        context = GLContext(64, 64)
        context.make_current()
        self.addCleanup(context.free)
        with patch.object(hand_mesh, 'glfw') as glfw:
            mesh = hand_mesh.HandMesh()
            model = Hand()
            for w, h in [(753,443), (340,320), (1080,680), (753,443)]:
                renders = []
                for pose in [(0,0,0,0), (8,50,60,30)]:
                    data = mesh.render(w,h,ORIGIN,camera(36,-9),(w/2,h/2),
                                       (h-32)/210, {'index_mcp'},model.pose({'I':pose}))
                    image = np.frombuffer(data,np.uint8).reshape(h,w,3)
                    np.testing.assert_allclose(image[0,0], [242,247,251], atol=1)
                    self.assertGreater((image[:,:,0] < 200).sum(), 1500)
                    renders.append(image)
                self.assertGreater(np.count_nonzero(renders[0]!=renders[1]), 1000)
            glfw.set_window_size.assert_not_called()
