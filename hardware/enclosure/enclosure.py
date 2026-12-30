# SPDX-FileCopyrightText: 2026 Thijs Dortmann
# SPDX-License-Identifier: CERN-OHL-P-2.0
"""3D-printable enclosure for the p1p2-carrier + Olimex ESP32-PoE-ISO stack.

Coordinates are those of the board stack: origin at the carrier's
J3-end top-left corner, -Y runs towards the RJ45, carrier underside at Z = 0.

Run from this folder:  uv run --python 3.12 --with build123d python enclosure.py
Writes print-oriented STLs and an assembly STEP in stack coordinates. Fails if the
base and lid intersect each other or, when you put a STEP of the carrier with the
Olimex on it here as stack.step, if they intersect the boards.
"""
from pathlib import Path

from build123d import (
    Align, Axis, Box, Compound, Cylinder, FontStyle, Plane, Pos, RectangleRounded, Rot,
    SlotCenterToCenter, Text, chamfer, export_step, export_stl, extrude, import_step,
)

HERE = Path(__file__).parent
STACK = HERE / "stack.step"  # optional, not in the repo

TITLE, SUBTITLE = "DAIKIN P1/P2", "ESPHome room thermostat interface"

WALL, FLOOR, LID, CORNER_R = 2.0, 3.0, 2.5, 3.0
X0, X1 = -1.0, 31.0  # cavity; carrier is 0..30, Olimex parts reach 0.81..30.19
Y0, Y1 = -151.5, 1.0  # RJ45 front at -151.21; carrier J3 edge at 0
Z0, Z1 = -5.0, 30.5  # floor top (5 mm posts); lid underside (RJ45 top 29.24)
ZB = Z0 - FLOOR
OUTLINE = (X0 - WALL, X1 + WALL, Y0 - WALL, Y1 + WALL)

M3_PILOT, M3_CLEAR = 2.5, 3.4  # M3 x 8 screws tap straight into the plastic
M3_HOLES = [(4.0, -4.0), (26.0, -4.0), (4.0, -26.0), (26.0, -26.0)]  # hb-bob H1-H4
M2_HOLES = [(8.64, -140.42), (3.56, -72.475), (26.42, -72.475)]  # MH1-MH3: M2 heads under the carrier
LID_SCREW_Y, LID_SCREW_Z = (-15.0, -120.0), 27.0  # side screws into lid bosses; clear of the tall parts
VENT_Y = [-8 - 4.5 * i for i in range(7)] + [-121 - 4.5 * i for i in range(7)]


def box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=Align.MIN)


def rbox(x0, x1, y0, y1, z0, z1, r):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * extrude(RectangleRounded(x1 - x0, y1 - y0, r), z1 - z0)


def cyl(x, y, z0, z1, d):
    return Pos(x, y, z0) * Cylinder(d / 2, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN))


def cross_hole(y, z, d):
    """Hole along X through both side walls."""
    return Pos(X0 - WALL - 1, y, z) * Rot(0, 90, 0) * Cylinder(d / 2, X1 - X0 + 2 * WALL + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))


def engrave(plane, text, size):
    return extrude(plane * Text(text, size, font_style=FontStyle.BOLD), 0.6, both=True)


def make_base():
    base = rbox(*OUTLINE, ZB, Z1, CORNER_R) - rbox(X0, X1, Y0, Y1, Z0, Z1 + 1, CORNER_R - WALL)
    for x, y in M3_HOLES + M2_HOLES:
        base += cyl(x, y, Z0 - 0.5, 0, 6.5)
    # wall-mount tabs, one per end, under the cable openings
    for wall_y, out in ((Y0 - WALL, -1), (Y1 + WALL, 1)):
        base += box(8, 22, min(wall_y, wall_y + 6 * out), max(wall_y, wall_y + 6 * out), ZB, ZB + 3.5)
        base += cyl(15, wall_y + 6 * out, ZB, ZB + 3.5, 14)
        base -= cyl(15, wall_y + 6 * out, ZB - 1, ZB + 5, 4.5)
    for x, y in M3_HOLES:
        base -= cyl(x, y, ZB + 1, 1, M3_PILOT)
    for x, y in M2_HOLES:
        base -= cyl(x, y, -2.2, 1, 4.6)
    for y in LID_SCREW_Y:
        base -= cross_hole(y, LID_SCREW_Z, M3_CLEAR)
    # RJ45: shield front is x 11.84..28.26, z 13.3..27.31
    base -= box(11.3, 28.8, Y0 - WALL - 1, Y0 + 1, 12.8, 27.8)
    # P1/P2 plug (WJ15EDGK-3.81-02P, 8.5 x 11.3 mm), centred on J3 at x = 14.95
    base -= box(14.95 - 6, 14.95 + 6, Y1 - 1, Y1 + WALL + 1, -2, 15)
    base -= engrave(Plane((14.95, Y1 + WALL, 22.75), x_dir=(-1, 0, 0), z_dir=(0, 1, 0)), "P1/P2", 6)
    base -= engrave(Plane((20.05, Y0 - WALL, 4), x_dir=(1, 0, 0), z_dir=(0, -1, 0)), "PoE", 6)
    return base


def make_lid():
    lid = rbox(*OUTLINE, Z1, Z1 + LID, CORNER_R)
    lid = chamfer(lid.edges().group_by(Axis.Z)[-1], 0.8)
    for y in LID_SCREW_Y:
        for x0, x1 in ((X0 + 0.2, X0 + 6), (X1 - 6, X1 - 0.2)):
            lid += box(x0, x1, y - 3.5, y + 3.5, LID_SCREW_Z - 3.5, Z1 + 0.5)
        lid -= cross_hole(y, LID_SCREW_Z, M3_PILOT)
    for y in VENT_Y:
        lid -= Pos(15, y, Z1 - 1) * extrude(SlotCenterToCenter(14, 1.8), LID + 2)
    # text runs along the box, between the two vent grilles; letter tops face -X
    mid_y = (VENT_Y[6] + VENT_Y[7]) / 2
    lid -= engrave(Plane((11.5, mid_y, Z1 + LID), x_dir=(0, 1, 0), z_dir=(0, 0, 1)), TITLE, 8)
    lid -= engrave(Plane((21.5, mid_y, Z1 + LID), x_dir=(0, 1, 0), z_dir=(0, 0, 1)), SUBTITLE, 4.2)
    return lid


def check_fit(parts):
    if STACK.exists():
        stack = import_step(STACK)
        for name, part in parts.items():
            clash = sum((part & s).volume for s in stack.solids())
            assert clash < 1e-3, f"{name} intersects the board stack by {clash:.2f} mm3"
            print(f"{name}: clear of the board stack")
    clash = (parts["base"] & parts["lid"]).volume
    assert clash < 1e-3, f"lid intersects the base by {clash:.2f} mm3"


if __name__ == "__main__":
    base, lid = make_base(), make_lid()
    export_step(Compound([base, lid]), HERE / "p1p2-enclosure.step")
    export_stl(Pos(0, 0, -ZB) * base, HERE / "p1p2-enclosure-base.stl")
    export_stl(Pos(0, 0, Z1 + LID) * Rot(180, 0, 0) * lid, HERE / "p1p2-enclosure-lid.stl")  # top face down
    check_fit({"base": base, "lid": lid})
