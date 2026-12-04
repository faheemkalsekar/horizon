"""Horizon enclosure with separate pockets for the components in the reference build.
Run:  python make_case.py   (needs: pip install manifold3d numpy)
Writes horizon_base.stl, horizon_lid.stl and horizon_case_print.stl (both laid out for printing).
All sizes in mm; change the numbers below to match your boards."""
import struct, numpy as np
from manifold3d import Manifold, CrossSection, set_circular_segments
set_circular_segments(48)

# Display and power bay sized from photo estimates; bare board pockets use nominal board sizes.
WALL, FLOOR, LID_T = 2.0, 1.8, 2.0
IN_L, IN_W, DEPTH = 96.0, 55.0, 33.0
R = 4.0
LIP_D, LIP_T, FIT = 4.0, 1.6, 0.25
SCREEN_WINDOW = (55.0, 40.0)
SCREEN_CENTER = (0.0, 0.0)
LCD_PCB = (70.0, 46.0)
POWER_BAY = (49.0, 45.0)
ESP_PCB = (22.6, 18.2)
MPU_PCB = (21.2, 16.2)
ESP_X, ESP_Y, MPU_Y = IN_L / 2 - ESP_PCB[0] / 2, 12.5, -12.5
ESP_RAIL = 4.5
USB_Z = FLOOR + ESP_RAIL - 1.6
GRIP_DEPTH = 3.4

def rbox(l, w, h, r):
    return CrossSection.square((l - 2 * r, w - 2 * r), center=True).offset(r, CrossSection.JoinType.Round if hasattr(CrossSection, 'JoinType') else 1).extrude(h)
def box(l, w, h, x=0, y=0, z=0):
    return Manifold.cube((l, w, h), center=False).translate((x - l / 2, y - w / 2, z))

OUT_L, OUT_W = IN_L + 2 * WALL, IN_W + 2 * WALL

def beveled_shell(l, w, h, r, bevel):
    # The part sits face-down. Keep the mating edge at its full footprint.
    bed_face = rbox(l - 2 * bevel, w - 2 * bevel, 0.02, r - bevel)
    shoulder = rbox(l, w, 0.02, r).translate((0, 0, bevel - 0.02))
    rim = (bed_face + shoulder).hull()
    return rim + rbox(l, w, h - bevel + 0.01, r).translate((0, 0, bevel - 0.01))

# ---------------- base
base = beveled_shell(OUT_L, OUT_W, DEPTH + FLOOR, R, 0.65) - rbox(IN_L, IN_W, DEPTH + 1, R - WALL).translate((0, 0, FLOOR))
# Open corner guides give each part a seat and leave paths for wires between them.
def corner_guides(model, size, x, y, z, height, clearance=0.35):
    half_l, half_w = (d / 2 + clearance for d in size)
    for sx in (-1, 1):
        for sy in (-1, 1):
            gx, gy = x + sx * half_l, y + sy * half_w
            model += box(4.8, 1.2, height, gx - sx * 1.2, gy + sy * 0.6, z)
            model += box(1.2, 4.8, height, gx + sx * 0.6, gy - sy * 1.2, z)
    return model

base = corner_guides(base, POWER_BAY, -21, 0, FLOOR, 5)
base = corner_guides(base, MPU_PCB, 31, MPU_Y, FLOOR, 3)
# SuperMini sits components-down on rails to expose BOOT from the back.
for side in (-1, 1):
    y = ESP_Y + side * (ESP_PCB[1] / 2 - 0.8)
    base += box(ESP_PCB[0] - 2, 1.6, ESP_RAIL, ESP_X + 1, y, FLOOR)
    base += box(ESP_PCB[0] - 2, 1.2, ESP_RAIL + 1.5, ESP_X + 1,
                ESP_Y + side * (ESP_PCB[1] / 2 + 0.95), FLOOR)
base += box(1.4, ESP_PCB[1] - 3, ESP_RAIL + 1.5, ESP_X - ESP_PCB[0] / 2 - 0.95, ESP_Y, FLOOR)
base -= box(WALL + 2, 12.5, 7.0, OUT_L / 2 - WALL / 2, ESP_Y, USB_Z - 3.5)
boot_x, boot_y = IN_L / 2 - 4.0, ESP_Y - 5.5
base -= Manifold.cylinder(FLOOR + 1, 2.0).translate((boot_x, boot_y, -0.2))

# Low rear pads add room for finger channels without thinning the electronics floor.
for side in (-1, 1):
    pad = beveled_shell(21, 20, GRIP_DEPTH + 0.7, 2.5, 0.8)
    base += pad.translate((side * (OUT_L / 2 - 11.5), -9.5, -GRIP_DEPTH))
    for y in (-14, -5):
        # Each channel opens at the outside edge and tapers toward its roof.
        opening = rbox(22, 8, 0.02, 2).translate((side * (OUT_L / 2 - 3.5), y, -GRIP_DEPTH - 0.02))
        roof = rbox(16, 2.4, 0.02, 1).translate((side * (OUT_L / 2 - 1.5), y, -0.6))
        base -= (opening + roof).hull()
base = base.translate((0, 0, GRIP_DEPTH))

# ---------------- lid (modelled face-down: outer face on the bed, lip pointing up)
lid = beveled_shell(OUT_L, OUT_W, LID_T, R, 0.95)
lo_l, lo_w = IN_L - 2 * FIT, IN_W - 2 * FIT
lid += rbox(lo_l, lo_w, LID_T + LIP_D, R - WALL) - rbox(lo_l - 2 * LIP_T, lo_w - 2 * LIP_T, LID_T + LIP_D + 1, 0.8).translate((0, 0, LID_T))
# Screen window: the outward chamfer ends before the display seating face.
win_l, win_w = SCREEN_WINDOW
win_x, win_y = SCREEN_CENTER
chamfer = 1.0
win = (
    box(win_l, win_w, 0.02, win_x, win_y, chamfer)
    + box(win_l + 2 * chamfer, win_w + 2 * chamfer, 0.02, win_x, win_y, -0.02)
).hull()
lid -= win + box(win_l, win_w, LID_T + 2, win_x, win_y, -1)

# Display sits behind the bezel. Open corners leave the pin header accessible.
lid = corner_guides(lid, LCD_PCB, *SCREEN_CENTER, LID_T, 3.0, 0.6)

def stl(m, path):
    mesh = m.to_mesh()
    v = np.asarray(mesh.vert_properties)[:, :3]; t = np.asarray(mesh.tri_verts)
    with open(path, 'wb') as f:
        f.write(b'Horizon case'.ljust(80, b' ')); f.write(struct.pack('<I', len(t)))
        a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
        n = np.cross(b - a, c - a); n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        rec = np.zeros(len(t), dtype=[('n', '<f4', 3), ('a', '<f4', 3), ('b', '<f4', 3), ('c', '<f4', 3), ('x', '<u2')])
        rec['n'], rec['a'], rec['b'], rec['c'] = n, a, b, c
        f.write(rec.tobytes())
    return len(t)

if __name__ == '__main__':
    import os; os.chdir(os.path.dirname(os.path.abspath(__file__)))
    for name, m in (('horizon_base.stl', base), ('horizon_lid.stl', lid),
                    ('horizon_case_print.stl', base + lid.translate((0, OUT_W + 8, 0)))):
        print(f'{name}: {stl(m, name)} triangles, volume {m.volume() / 1000:.1f} cm3, genus {m.genus()}, status {m.status()}')
    x0, y0, _, x1, y1, _ = base.bounding_box()
    print(f'outside: {x1 - x0:.1f} x {y1 - y0:.1f} x {FLOOR + DEPTH + LID_T + GRIP_DEPTH:.1f} mm closed')
