"""Printable parts for Project 3 (recycling sort). Units: mm. Z = 0 is the floor.

recycle_bin.stl : sorting bin, inner floor 240 x 190, back/side walls 160 high,
                  front lip 25 high, tag recess (61 x 61 x 1) on the inner back wall
                  centred 100 mm above the floor. Fits a 256 x 256 mm bed (Bambu A1).
item_stand.stl  : item stand 205 x 205 x 70 (same as the Project 2 start box),
                  hollow with a cross rib, tag recess on the front face centred 35 mm
                  above the floor. Print it upside down (top plate on the bed).
"""
from pathlib import Path
import numpy as np
from manifold3d import Manifold

OUT = Path(__file__).resolve().parent.parent / "stl"


def box(x0, y0, z0, x1, y1, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def write_stl(path, solid, title):
    assert solid.status().name == 'NoError' and solid.volume() > 0
    mesh = solid.to_mesh()
    v = mesh.vert_properties[mesh.tri_verts, :3].astype(float)
    n = np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None]
    rec = np.zeros(len(v), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['v'], rec['n'] = v, n
    path.write_bytes(title.encode().ljust(80, b'\0') + len(v).to_bytes(4, 'little') + rec.tobytes())
    return v


# ---- sorting bin: x = width (left-right), y = depth (front y=0 -> back), z = up
T, FLOOR = 3.0, 3.0
IW, ID = 240.0, 190.0
W, D = IW + 2 * T, ID + 2 * T          # 246 x 196 outside
H_BACK, H_FRONT = 160.0, 25.0
TAG, TAG_DEPTH, TAG_Z = 61.0, 1.0, 100.0

bin_solid = box(0, 0, 0, W, D, H_BACK)
bin_solid -= box(T, T, FLOOR, W - T, D - T, H_BACK + 1)            # hollow
bin_solid -= box(T, -1, H_FRONT, W - T, T + 0.01, H_BACK + 1)      # low front lip
bin_solid -= box(W / 2 - TAG / 2, D - T - 0.01, TAG_Z - TAG / 2,
                 W / 2 + TAG / 2, D - T + TAG_DEPTH, TAG_Z + TAG / 2)  # tag recess

# ---- item stand
S, SH, TOP, WALL, RIB = 205.0, 70.0, 4.0, 3.0, 2.0
STAG_Z = 35.0
stand = box(0, 0, 0, S, S, SH)
stand -= box(WALL, WALL, -1, S - WALL, S - WALL, SH - TOP)         # open bottom
stand += box(S / 2 - RIB / 2, WALL, 0, S / 2 + RIB / 2, S - WALL, SH - TOP)
stand += box(WALL, S / 2 - RIB / 2, 0, S - WALL, S / 2 + RIB / 2, SH - TOP)
stand -= box(S / 2 - TAG / 2, -1, STAG_Z - TAG / 2,
             S / 2 + TAG / 2, TAG_DEPTH, STAG_Z + TAG / 2)            # tag recess, front face y=0

parts = {
    'recycle_bin': (bin_solid, 'Project3 recycle bin mm'),
    'item_stand': (stand, 'Project3 item stand mm'),
}

if __name__ == '__main__':
    for name, (solid, title) in parts.items():
        write_stl(OUT / f'{name}.stl', solid, title)
        bb = solid.bounding_box()
        vol = solid.volume() / 1000.0
        print(f'{name}: bbox {[round(b, 1) for b in bb]} mm, volume {vol:.0f} cm3, '
              f'~{vol * 1.24:.0f} g PLA if solid')
