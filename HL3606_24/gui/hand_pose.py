"""Hand target kinematics in assembly millimetres, independent of actuator feedback."""
from pathlib import Path
import numpy as np
from hand_diagram import FINGERS

# Proximal to distal. Each ligament group joins the preceding and current part.
CHAINS = {
    "I": ("index", (16, 15, 17), (36, 37, 35)),
    "M": ("middle", (4, 3, 5), (25, 26, 24)),
    "R": ("ring", (13, 12, 14), (33, 34, 32)),
    "L": ("little", (7, 6, 8), (28, 29, 27)),
    "T": ("thumb", (9, 10, 11), (18, 31, 30)),
}


def rotation(axis, degrees):
    x, y, z = axis / np.linalg.norm(axis)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    a = np.deg2rad(degrees)
    return np.eye(3) + np.sin(a)*k + (1-np.cos(a))*(k@k)


class Hand:
    def __init__(self):
        with np.load(Path(__file__).with_name('hand.npz')) as data:
            self.xyz, self.normals, self.parts, self.faces = (
                data[k] for k in ('xyz', 'normal', 'part', 'faces'))
        self.indices = {i: np.flatnonzero(self.parts == i) for i in range(1, 38)}

    def pose(self, targets):
        xyz, normals = self.xyz.copy(), self.normals.copy()
        for code, values in targets.items():
            name, bones, bands = CHAINS[code]
            points = np.asarray(FINGERS[name][1:])
            sway, mcp, pip, dip = values
            bends = (0, mcp, pip) if code == 'T' else (mcp, pip, dip)
            r, t = np.eye(3), np.zeros(3)
            for j, (bone, band, angle) in enumerate(zip(bones, bands, bends)):
                pivot = points[j]
                along = points[j+1] - pivot
                along /= np.linalg.norm(along)
                palm = np.array([0., 1., 0.])
                flex = np.cross(along, palm)
                local = rotation(flex, angle)
                if j == (1 if code == 'T' else 0):
                    local = rotation(np.cross(along, flex), sway) @ local
                old_r, old_t = r, t
                r = old_r @ local
                t = old_t + (old_r-r) @ pivot
                idx = self.indices[bone]
                xyz[idx] = self.xyz[idx] @ r.T + t
                normals[idx] = self.normals[idx] @ r.T
                # Blend the two rigid transforms over the ligament, for display only.
                idx = self.indices[band]
                v, n = self.xyz[idx], self.normals[idx]
                w = np.clip(((v-pivot) @ along)/10 + .5, 0, 1)[:, None]
                xyz[idx] = (1-w)*(v @ old_r.T + old_t) + w*(v @ r.T + t)
                blend = (1-w)*(n @ old_r.T) + w*(n @ r.T)
                normals[idx] = blend / np.maximum(1e-8, np.linalg.norm(blend, axis=1)[:, None])
        return xyz, normals, self.parts, self.faces


def software_frame(geometry, code, width, height, origin, rotation_matrix, center, scale):
    """Painter's algorithm fallback for unavailable desktop GL contexts."""
    from PIL import Image, ImageDraw
    vertices, normals, parts, faces = geometry
    view = np.asarray(rotation_matrix, dtype='f').T
    points = (vertices - np.asarray(origin, dtype='f')) @ view
    points[:, :2] *= (scale, -scale)
    points[:, :2] += center
    # Keep front-facing facets, then paint from far to near.
    tri = points[faces]
    u, v = tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]
    keep = (u[:, 0]*v[:, 1] < u[:, 1]*v[:, 0])
    tri = tri[keep]
    visible = faces[keep]
    order = np.argsort(tri[:, :, 2].mean(axis=1))
    palette = np.empty((38, 3), dtype='f')
    palette[:18] = (194, 217, 237)
    palette[18:] = (87, 133, 171)
    palette[list(CHAINS[code][1])] = (66, 184, 240)
    lighting = np.maximum(0, normals @ (view @ np.array([-.46,.62,.63])))
    shade = .5 + .6 * lighting[visible].mean(axis=1)
    colors = (palette[parts[visible[:,0]]] * shade[:,None]).clip(0,255).astype('uint8')
    image = Image.new('RGB', (width,height), (242,247,251))
    draw = ImageDraw.Draw(image)
    polygons = tri[order,:,:2].reshape(-1,6).round().astype(int).tolist()
    for polygon, color in zip(polygons, colors[order].tolist()):
        draw.polygon(polygon, fill=tuple(color))
    return image.tobytes()
