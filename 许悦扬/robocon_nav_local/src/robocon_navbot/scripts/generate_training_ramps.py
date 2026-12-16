"""Create two L1/L2 training ramps as a closed binary STL in world coordinates."""
import struct
from pathlib import Path

X_CENTER, WIDTH = .35, 1.0
L1_EDGE, L2_EDGE = 2.8, 1.5
LOW, HIGH = .6, .9
MESH = Path(__file__).resolve().parents[1] / 'models/robocon2027_field/meshes/l2_training_ramps.stl'


def faces():
    triangles = [(0, 1, 2), (3, 5, 4), (0, 3, 4), (0, 4, 1),
                 (1, 4, 5), (1, 5, 2), (2, 5, 3), (2, 3, 0)]
    for side in (-1, 1):
        left, right = X_CENTER-WIDTH/2, X_CENTER+WIDTH/2
        foot, top = side*L1_EDGE, side*L2_EDGE
        vertices=[(left,foot,LOW),(left,top,LOW),(left,top,HIGH),
                  (right,foot,LOW),(right,top,LOW),(right,top,HIGH)]
        for indices in triangles:
            if side < 0:
                indices = indices[::-1]
            yield tuple(vertices[i] for i in indices)


if __name__ == '__main__':
    triangles = list(faces())
    with MESH.open('wb') as mesh:
        mesh.write(b'Gazebo training ramps'.ljust(80, b'\0'))
        mesh.write(struct.pack('<I', len(triangles)))
        for vertices in triangles:
            mesh.write(struct.pack('<12fH', 0, 0, 0, *sum(vertices, ()), 0))
