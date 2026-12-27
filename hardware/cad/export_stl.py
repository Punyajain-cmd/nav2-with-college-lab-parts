"""Write millimetre STL files that match uno_bot.scad. No OpenSCAD required.

Frame: REP-103, origin at the centre of the base plate, +X forward, +Y left, +Z up.
Run: python export_stl.py
"""
from __future__ import annotations

import math
import struct
from pathlib import Path

OUT = Path(__file__).resolve().parent / "stl"


def _tri(a, b, c):
    ax, ay, az = a
    bx, by, bz = b
    cx, cy, cz = c
    ux, uy, uz = bx - ax, by - ay, bz - az
    vx, vy, vz = cx - ax, cy - ay, cz - az
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    norm = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
    return ((nx / norm, ny / norm, nz / norm), a, b, c)


def write_stl(path: Path, triangles: list) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        f.write(b"uno_bot millimetres REP-103".ljust(80, b"\0"))
        f.write(struct.pack("<I", len(triangles)))
        for n, a, b, c in triangles:
            f.write(struct.pack("<12fH", *n, *a, *b, *c, 0))
    print(f"{path.name:24} {len(triangles):6} tris")


def box(cx, cy, cz, sx, sy, sz):
    hx, hy, hz = sx / 2, sy / 2, sz / 2
    v = []
    for dz in (-hz, hz):
        for dy in (-hy, hy):
            for dx in (-hx, hx):
                v.append((cx + dx, cy + dy, cz + dz))
    # vertex order: 0 (-x-y-z) 1 (+x-y-z) 2 (-x+y-z) 3 (+x+y-z) 4 (-x-y+z) ...
    faces = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6),
             (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7),
             (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)]
    return [_tri(v[i], v[j], v[k]) for i, j, k in faces]


def cylinder_z(cx, cy, z0, z1, r, n=48):
    tris = []
    ring0, ring1 = [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        ring0.append((cx + r * math.cos(a), cy + r * math.sin(a), z0))
        ring1.append((cx + r * math.cos(a), cy + r * math.sin(a), z1))
    c0, c1 = (cx, cy, z0), (cx, cy, z1)
    for i in range(n):
        j = (i + 1) % n
        tris.append(_tri(ring0[i], ring1[i], ring0[j]))
        tris.append(_tri(ring0[j], ring1[i], ring1[j]))
        tris.append(_tri(c0, ring0[j], ring0[i]))
        tris.append(_tri(c1, ring1[i], ring1[j]))
    return tris


def cylinder_y(cx, cy, cz, length, r, n=48):
    """Wheel: axis along +Y, centred."""
    tris = []
    y0, y1 = cy - length / 2, cy + length / 2
    ring0, ring1 = [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        ring0.append((cx + r * math.cos(a), y0, cz + r * math.sin(a)))
        ring1.append((cx + r * math.cos(a), y1, cz + r * math.sin(a)))
    c0, c1 = (cx, y0, cz), (cx, y1, cz)
    for i in range(n):
        j = (i + 1) % n
        tris.append(_tri(ring0[i], ring0[j], ring1[i]))
        tris.append(_tri(ring0[j], ring1[j], ring1[i]))
        tris.append(_tri(c0, ring0[i], ring0[j]))
        tris.append(_tri(c1, ring1[j], ring1[i]))
    return tris


def encoder_disc():
    """20 teeth, 32 mm diameter, 1.6 mm thick, 4.4 mm bore. Slots are the gaps between teeth."""
    tris = []
    teeth, r_out, r_in, bore, h = 20, 16.0, 6.5, 2.2, 1.6
    pitch = 2 * math.pi / teeth
    tooth = pitch * 0.62
    z0, z1 = -h / 2, h / 2
    for i in range(teeth):
        a0 = i * pitch - tooth / 2
        a1 = i * pitch + tooth / 2
        p = lambda a, r, z: (r * math.cos(a), r * math.sin(a), z)
        tris += [
            _tri(p(a0, r_in, z0), p(a1, r_in, z0), p(a1, r_out, z0)),
            _tri(p(a0, r_in, z0), p(a1, r_out, z0), p(a0, r_out, z0)),
            _tri(p(a0, r_in, z1), p(a1, r_out, z1), p(a1, r_in, z1)),
            _tri(p(a0, r_in, z1), p(a0, r_out, z1), p(a1, r_out, z1)),
            _tri(p(a0, r_in, z0), p(a0, r_out, z0), p(a0, r_out, z1)),
            _tri(p(a0, r_in, z0), p(a0, r_out, z1), p(a0, r_in, z1)),
            _tri(p(a1, r_out, z0), p(a1, r_in, z0), p(a1, r_in, z1)),
            _tri(p(a1, r_out, z0), p(a1, r_in, z1), p(a1, r_out, z1)),
            _tri(p(a0, r_out, z0), p(a1, r_out, z0), p(a1, r_out, z1)),
            _tri(p(a0, r_out, z0), p(a1, r_out, z1), p(a0, r_out, z1)),
            _tri(p(a1, r_in, z0), p(a0, r_in, z0), p(a0, r_in, z1)),
            _tri(p(a1, r_in, z0), p(a0, r_in, z1), p(a1, r_in, z1)),
        ]
    # hub ring between bore and root, solid annulus via 48 segments
    n = 48
    for i in range(n):
        a0 = 2 * math.pi * i / n
        a1 = 2 * math.pi * (i + 1) / n
        p = lambda a, r, z: (r * math.cos(a), r * math.sin(a), z)
        tris += [
            _tri(p(a0, bore, z0), p(a1, bore, z0), p(a1, r_in, z0)),
            _tri(p(a0, bore, z0), p(a1, r_in, z0), p(a0, r_in, z0)),
            _tri(p(a0, bore, z1), p(a1, r_in, z1), p(a1, bore, z1)),
            _tri(p(a0, bore, z1), p(a0, r_in, z1), p(a1, r_in, z1)),
            _tri(p(a0, bore, z0), p(a0, bore, z1), p(a1, bore, z1)),
            _tri(p(a0, bore, z0), p(a1, bore, z1), p(a1, bore, z0)),
        ]
    return tris


def main():
    write_stl(OUT / "base_plate.stl", box(0, 0, 2, 200, 150, 4))
    write_stl(OUT / "sonar_plate.stl", box(0, 0, 11, 3, 46, 22))
    write_stl(OUT / "encoder_disc_20.stl", encoder_disc())
    write_stl(OUT / "wheel_reference.stl", cylinder_y(0, 0, 0, 26, 36.5))
    write_stl(OUT / "caster_reference.stl", cylinder_z(0, 0, 0, 24, 12, n=32))
    print("wrote", OUT)


if __name__ == "__main__":
    main()
