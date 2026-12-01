"""Render tag36h11 images from the official AprilRobotics code table (tag36h11.c).
10 x 10 cells: 1 white quiet-zone cell, 1 black border cell, 6 x 6 data. 48 mm black square -> 6 mm per cell."""
from pathlib import Path
import numpy as np
from PIL import Image

OUT = Path(__file__).resolve().parent.parent / 'textures'
# codedata[] from https://github.com/AprilRobotics/apriltag/blob/master/tag36h11.c (indices used here)
CODES = {21: 0x000000086cc4a5c5, 22: 0x00000008b64df90f, 23: 0x00000009c577b611,
         30: 0x0000000e2cfda160, 31: 0x00000002ff497c63, 32: 0x000000047240671b}
BIT_X = [1,2,3,4,5,2,3,4,3,6,6,6,6,6,5,5,5,4,6,5,4,3,2,5,4,3,4,1,1,1,1,1,2,2,2,3]
BIT_Y = [1,1,1,1,1,2,2,2,3,1,2,3,4,5,2,3,4,3,6,6,6,6,6,5,5,5,4,6,5,4,3,2,5,4,3,4]
CELL_PX = 60  # 600 x 600 px texture for the 60 mm printed square


def tag_cells(code):
    g = np.full((10, 10), 255, np.uint8)
    g[1:9, 1:9] = 0
    for i in range(36):
        if code & (1 << (35 - i)):
            g[BIT_Y[i] + 1, BIT_X[i] + 1] = 255
    return g


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True)
    for tid, code in CODES.items():
        img = np.kron(tag_cells(code), np.ones((CELL_PX, CELL_PX), np.uint8))
        Image.fromarray(img).save(OUT / f'tag36h11_{tid:05d}.png')
        print('wrote', f'tag36h11_{tid:05d}.png')
