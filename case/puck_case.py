"""Roof puck case: SpeedyBee F405 Mini + Matek M10Q-5883 + one Li-ion cell.

A round puck with two flats (ports on +x, vent and switch on -x), in three
prints:

- base: floor with magnet pockets underneath, battery bay, ledges for the
  tray, and a rim with an O-ring groove and four M3 heat-set inserts
- tray: sits on the ledges over the battery; carries the FC (USB-C at the +x
  flat), the TP4056 charger board (USB-C at the -x flat); the step-up lies in
  the battery bay beside the cell
- lid: GPS in a cradle right under a thin, flat top skin; four M3 socket head
  screws from the top into the base inserts, outside the seal ring

Frame: z up from the bottom of the base, x toward the FC's USB-C port, the
puck's axis at x = y = 0. Every outline is the same "circle with two flats"
shape, offset in or out (``profile(d)``), so walls, rim and groove stay
parallel.

Values marked MEASURE are from datasheets or listings, not callipers; check
them before printing. ``check()`` fails if any component's keep-out box hits
a printed part or another component.
"""

import math
import sys
from functools import cached_property
from pathlib import Path

from build123d import *
from build123d import Shape

from cadlib.fasteners import ClearanceHole, InsertHole, insert, screw
from cadlib.project import CheckFailed, Project, Render

HERE = Path(__file__).resolve().parent

# --- Shape -------------------------------------------------------------------
R0 = 40.0  # inner wall radius (round part)
F0 = 34.0  # inner wall flats at x = +-F0
WALL = 2.4
CHAMFER_BOTTOM = 1.0

# --- Rim: O-ring cord now, a TPU gasket later --------------------------------
RIM_IN = 2.2  # rim ledge inward from the inner wall (overhang printed at 45°)
RIM_H = 3.0  # straight part of the rim, above its 45° underside
GROOVE_D0 = -1.0  # groove from d = -1.0 ...
GROOVE_D1 = 1.2  # ... to d = +1.2: 2.2 mm wide, for 2 mm cord
GROOVE_DEPTH = 1.5  # 2 mm cord squeezed ~25%

# --- Screws: M3 socket head from the lid into heat-set inserts ------------------
SCREW_ANGLES = (45, 135, 225, 315)
BOSS_R = 4.0  # ~1.8 mm of plastic around a 5 mm insert
BOSS_D = -1.4 - BOSS_R  # boss centre as an offset of the inner wall: overlaps the rim, 0.4 mm inside the groove
SCREW_MODE = "insert"  # "insert": M3 heat-set inserts (lid opened often: FC USB is inside); "tap": M3 cut into PETG
INSERT_BRAND = "AE-SamZhihui"  # owner's AliExpress set, sold as "M3*6*5"
INSERT = "M3-0.5-H6-D5"  # M3, 6 mm long, 5 mm outside
INSERT_LEN = 6.0
MIN_ENGAGEMENT = 4.0  # screw thread inside the insert
TAP_PILOT = 2.5  # M3 self-tapping pilot in PETG
TAP_DEPTH = 7.0
BOSS_DEPTH = 8.0  # straight part of the base boss below the rim
SCREW_LEN = 12
SCREW_HEAD_H = 3.0  # ISO 4762 M3

# --- Components (MEASURE all of these) -----------------------------------------
# SpeedyBee F405 Mini (manual: 30 x 32 board, 7.8 mm with parts, M2 on 20 x 20)
FC_X, FC_Y = 30.0, 32.0  # x across (USB-C edge is a 32 mm edge), y along it
FC_BOARD_T = 1.6
FC_HEIGHT = 8.5  # owner, measured: total with the yellow grommets fitted; rests on the standoffs
FC_BELOW = 2.0  # grommet lip / parts under the PCB, inside FC_HEIGHT
FC_HOLE_PITCH = 20.0
FC_EDGE_GAP = 0.5  # USB-C edge to the rim's inner edge
FC_USB_Y = 0.0  # MEASURE: receptacle centre along the edge, from the board centre
FC_USB_Z = 1.6  # receptacle centre above the board's top face (on top: 3.2 / 2)
FC_USB_OVERHANG = 2.0  # receptacle sticks out past the board edge (owner's photo, ~2 mm)
FC_USB = (8.94, 3.2)  # receptacle width, height

# Matek M10Q-5883 (listing: 20 x 20 x 12.4 mm)
GPS = (20.0, 20.0, 12.4)  # incl. its connector (owner); cable may leave any side
GPS_CLEAR = 0.3  # per side in the cradle
GPS_OVER_FC = 1.0  # gap between the GPS and the FC's top parts

# HW-373 v1.2.1 (TP4056 + protection: 2.5 V cutoff, 3 A; pads IN, BAT, OUT; USB-C on a short end)
CHG = (26.0, 17.0, 1.0)  # board L (x), W (y) from the listing; 1.0 mm PCB (owner, measured)
CHG_PARTS = 3.2  # height above the PCB, incl. the USB-C receptacle (owner: 4.2 total with the 1.0 PCB)
CHG_USB_Z = 1.6  # receptacle centre above the PCB: top-mounted (sits on the PCB, no board cutout), 3.2 / 2
CHG_USB_Y = 0.0  # receptacle centred on the short edge (owner's photo, +-0.2 mm)
CHG_USB_OVERHANG = 2.0  # receptacle sticks out past the PCB edge (photo)
CHG_USB = (8.94, 3.2)  # USB-C receptacle width, height

# Battery: one 18650 with welded tabs, lying diagonally on the floor
CELL_D = 19.0  # standard 18650 (18.0-18.6) with heatshrink, plus margin
CELL_L = 66.5  # standard 18650 (65.0-65.5) with thin welded tabs, plus margin
CELL_END = 3.0  # each end, for the tab-to-wire bends
CELL_ANGLE = 45.0  # axis direction in plan
CELL_OFFSET = 1.5  # axis shifted this far toward +y-x, away from the DC-DC
BAY_GAP = 0.8  # between things lying in the bay
BAY_MARGIN = 4.0  # free height over the tallest thing in the bay (wires, XT30 leads, tape)

# 5 V DC-DC step-up (owner: 25 x 18 mm, 1.5 mm PCB), beside the cell
STEPUP_PCB = 1.5
STEPUP_PARTS = 4.5  # inductor/chip height above the PCB (owner: 6 mm total)
STEPUP = (25.0, 18.0, STEPUP_PCB + STEPUP_PARTS)  # along the cell, across, height

# XT30 pair between the cell and the BMS, in the other triangle beside the cell
XT30 = (16.0, 10.0, 5.2)  # mated pair: along the cell, across, height (MEASURE)

# Magnets: block magnets (owner, measured), the 17 x 7 face down, long side
# tangential. Pockets open from inside with a thin skin underneath: the roof
# pulls each magnet onto the skin, so the skin holds the case down (no glue
# to fail). Crush ribs keep them from rattling, insensitive to hole tolerance.
MAGNET = (17.0, 7.0, 5.0)  # length, width, height
MAGNET_R = 27.0  # pocket centres from the axis
MAGNET_ANGLES = (45, 135, 225, 315)
MAGNET_SKIN = 0.8  # floor under each magnet: holding force drops with distance
MAGNET_CLEAR = 0.4  # pocket oversize on length and width; the ribs take it up
MAGNET_RIB = 0.38  # rib height: squeeze = rib - clear / 2 = 0.18 mm per side, 0.03..0.33 over +-0.15 mm hole error
MAGNET_RIB_W = 1.0

# Openings: the BMS's USB-C (charging) is the only port through the wall; the
# FC's USB stays inside behind the lid (set FC_PORT to open it too)
FC_PORT = False
USB_PLUG = (13.0, 7.2)  # cable overmold + clearance, fits a silicone USB-C dust plug
USB_PLUG_R = 3.0
# Slide switch with ears (owner, measured), screwed to the inside of the -x
# flat, knob sliding along y through a slot. A pad thickens the wall under the
# whole switch so the M2 ear screws get thread without raising the knob.
SWITCH_BODY = (10.5, 5.8)  # along y, z
SWITCH_EARS = 20.0  # overall length with both ears; ear holes 2.85 mm (M2.5 clearance): M2 socket heads, self-tapping
SWITCH_WINDOW = 6.26  # knob travel window, along y
SWITCH_KNOB = (3.0, 5.0)  # knob width (along y), height (out of the body)
SWITCH_DEPTH = 8.0  # MEASURE: body + solder lugs, inward from the wall
SWITCH_CLEAR = 0.2  # per side, around the knob's window
SWITCH_PAD = 1.0  # extra wall under the switch
SWITCH_Y = 10.0
VENT = False  # membrane vent plug: not for now (the baro then reads the air inside)
VENT_D = 6.2  # vent thread clearance (M6), if VENT
VENT_Y = -16.0

# --- Stack (heights) ----------------------------------------------------------
# TPU parts (printed separately, TPU 95A)
TPU_GASKET_CLEAR = 0.1  # per side in the groove
TPU_GASKET_H = 2.0  # in the 1.5 mm groove: ~25% squeeze
TPU_PLUG_SQUEEZE = 0.15  # per side, press fit into the port opening
TPU_PLUG_DEPTH = 2.0  # into the 2.4 mm wall
TPU_PLUG_FLANGE = 1.5  # flange outside, beyond the opening on each side
TPU_PLUG_FLANGE_T = 1.2
TPU_PAD_T = 0.6  # roof pad under the base

# Fit test: the base's top band (rim, groove, insert bosses, port), printed with
# the real lid before committing to the whole base
FIT_TEST_H = 18.0

TRAY_T = 2.0
STANDOFF = 1.5  # seats for the M2 screws; the grommets lift the board off them
LEDGE_DEPTH = 6.0
LEDGE_ANGLES = (0, 90, 180, 270)  # the step-up now lies in the diagonal, not under +x
LEDGE_W = 16.0
# Locating pegs on the +x/-x ledges, in notches in the tray edge: the tray is
# 2.6 mm smaller than the wall all round (it passes the rim), so without them
# it could slide off its ledges. Both print without supports.
PEG_ANGLES = (0, 180)
PEG_D = 2.5
PEG_H = 2.0
PEG_IN = 4.5  # peg centre from the wall
# The ledges reach LEDGE_DEPTH - 2 in from the wall; under a peg that has to
# cover the whole peg (a 4 mm ledge left 1.75 mm of it in the air, and the
# printed pegs broke off)
PEG_LEDGE_DEPTH = PEG_IN + PEG_D / 2 + 2 + 0.75
PEG_CLEAR = 0.25
TRAY_SCREW_ANGLES = (90, 270)  # M2 into pilots in these ledges
TRAY_CLEAR = 0.4  # tray outline inside the rim opening
M2_PILOT = 1.6  # M2 cuts its thread in PETG (as in the cad repo's saleae case)
M2_CLEAR = 2.4
TOP_SKIN = 1.6  # over the GPS patch: thin and flat, nothing metal above
LID_FILLET = 5.0
SKIRT_H = 2.0  # lid alignment skirt into the rim opening
SKIRT_T = 1.6
SKIRT_CLEAR = 0.3


def profile(d: float) -> Sketch:
    """The puck outline offset by d from the inner wall (d > 0 outward)."""
    r, f = R0 + d, F0 + d
    return Circle(r) & Rectangle(2 * f, 3 * r)


def band(d0: float, d1: float) -> Sketch:
    return profile(d1) - profile(d0)


def polar(r: float, angle: float, z: float = 0) -> Pos:
    a = math.radians(angle)
    return Pos(r * math.cos(a), r * math.sin(a), z)


def boss_outline(angle: float, grow: float = 0.0) -> Sketch:
    """Boss circle plus a web out to the wall (a D shape), for one screw."""
    r_s = R0 + BOSS_D
    web = Pos((r_s + R0 + 1) / 2, 0) * Rectangle(R0 + 1 - r_s, 2 * (BOSS_R + grow))
    return Rot(0, 0, angle) * (Pos(r_s, 0) * Circle(BOSS_R + grow) + web)


def box(x0, x1, y0, y1, z0, z1) -> Part:
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


class Stack:
    """All heights and component positions, derived from the parameters."""

    floor = MAGNET_SKIN + MAGNET[2]
    bay_h = max(CELL_D, STEPUP[2], XT30[2]) + BAY_MARGIN
    z_tray = floor + bay_h  # tray underside, ledge tops
    z_tray_top = z_tray + TRAY_T
    z_fc_base = z_tray_top + STANDOFF  # grommets rest here
    z_fc_bottom = z_fc_base + FC_BELOW  # PCB underside
    z_fc_top_face = z_fc_bottom + FC_BOARD_T
    z_fc_top = z_fc_base + FC_HEIGHT
    z_gps_bottom = z_fc_top + GPS_OVER_FC
    z_lid_inner = z_gps_bottom + GPS[2]
    z_top = z_lid_inner + TOP_SKIN
    # Rim: its 45° underside starts above the FC; split at its top
    z_rim_slope = z_fc_top + 0.5
    z_rim = z_rim_slope + RIM_IN
    z_split = z_rim + RIM_H

    fc_x1 = F0 - RIM_IN - FC_EDGE_GAP - FC_USB_OVERHANG  # board edge; the receptacle reaches the rim's inner edge
    fc_x0 = fc_x1 - FC_X
    fc_cx = (fc_x0 + fc_x1) / 2

    @classmethod
    def boss_r(cls) -> float:
        return R0 + BOSS_D


S = Stack


class PuckCase(Project):
    """Roof puck case: base (main part), tray and lid."""

    @property
    def name(self) -> str:
        return "puck_case"

    @property
    def build_dir(self) -> Path:
        return HERE / "build"

    # --- base -------------------------------------------------------------

    def build(self) -> Part:
        return self.base

    @cached_property
    def base(self) -> Part:
        outer = extrude(profile(WALL), S.z_split)
        outer = chamfer(outer.edges().group_by(Axis.Z)[0], CHAMFER_BOTTOM)

        # Cavity: straight bay, 45° under the rim, then the rim opening
        lower = Pos(0, 0, S.floor) * extrude(profile(0), S.z_rim_slope - S.floor)
        slope = loft([Pos(0, 0, S.z_rim_slope) * profile(0), Pos(0, 0, S.z_rim) * profile(-RIM_IN)])
        upper = Pos(0, 0, S.z_rim) * extrude(profile(-RIM_IN), S.z_split - S.z_rim + 1)
        part = outer - lower - slope - upper

        # Insert bosses with a web to the wall; the underside rises at 45°
        # from the wall inward, so they print without supports
        r_in = R0 + BOSS_D - BOSS_R
        z_wall = S.z_split - BOSS_DEPTH - (R0 - r_in)
        below = Pos(0, 0, z_wall - 10) * Cone(R0 + 10, 0, R0 + 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for a in SCREW_ANGLES:
            boss = Pos(0, 0, z_wall) * extrude(boss_outline(a), S.z_split - z_wall)
            part += (boss - below) & extrude(profile(0.1), S.z_split)

        # Ledges for the tray, 45° underneath; pegs locate the tray on two of them
        for a in LEDGE_ANGLES:
            part += self._ledge(a, PEG_LEDGE_DEPTH if a in PEG_ANGLES else LEDGE_DEPTH)
        for a in PEG_ANGLES:
            r_wall = F0 if abs(math.cos(math.radians(a))) > 0.99 else R0
            part += polar(r_wall - PEG_IN, a, S.z_tray) * Cylinder(
                PEG_D / 2, PEG_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

        # O-ring groove in the rim's top face
        part -= Pos(0, 0, S.z_split - GROOVE_DEPTH) * extrude(band(GROOVE_D0, GROOVE_D1), GROOVE_DEPTH + 1)

        # Magnet pockets from inside, crush ribs on the walls
        for a in MAGNET_ANGLES:
            part -= polar(MAGNET_R, a, MAGNET_SKIN) * Rot(0, 0, a + 90) * self._magnet_pocket()

        # Ports: BMS USB-C at -x; FC USB-C at +x only if FC_PORT
        part -= self._port(-1, CHG_USB_Y, S.z_tray_top + CHG[2] + CHG_USB_Z)
        if FC_PORT:
            part -= self._port(+1, FC_USB_Y, S.z_fc_top_face + FC_USB_Z)

        # Switch and baro vent at -x, in the bay
        z_mid = S.floor + S.bay_h / 2
        wall_x = -(F0 + WALL / 2)
        pad_w = SWITCH_EARS + 2
        part += Pos(-F0 + SWITCH_PAD / 2, SWITCH_Y, z_mid) * Box(SWITCH_PAD, pad_w, SWITCH_BODY[1] + 2)
        slot = (SWITCH_WINDOW + 2 * SWITCH_CLEAR, SWITCH_KNOB[0] + 2 * SWITCH_CLEAR)
        part -= Pos(-F0 - WALL / 2 + SWITCH_PAD / 2, SWITCH_Y, z_mid) * Box(WALL + SWITCH_PAD + 2, *slot)
        if VENT:
            part -= Pos(wall_x, VENT_Y, z_mid) * Rot(0, 90, 0) * Cylinder(VENT_D / 2, WALL + 2)

        with BuildPart() as bp:
            add(part)  # noqa: build123d 0.13 add()
            for a in SCREW_ANGLES:
                with Locations(polar(S.boss_r(), a, S.z_split)):
                    if SCREW_MODE == "insert":
                        InsertHole(insert(INSERT, INSERT_BRAND))
                    else:
                        Hole(TAP_PILOT / 2, TAP_DEPTH)
            for a in TRAY_SCREW_ANGLES:
                with Locations(polar(self._tray_screw_r, a, S.z_tray)):
                    Hole(M2_PILOT / 2, 4.0)
            pitch = (SWITCH_BODY[0] + SWITCH_EARS) / 2  # hole centres, mid-ear
            for side in (-1, 1):
                at = Plane(origin=(-F0 + SWITCH_PAD, SWITCH_Y + side * pitch / 2, S.floor + S.bay_h / 2),
                           x_dir=(0, 1, 0), z_dir=(1, 0, 0))
                with Locations(at):
                    Hole(M2_PILOT / 2, WALL + SWITCH_PAD - 0.4)
        return bp.part

    def _magnet_pocket(self) -> Part:
        """Oversize pocket minus crush ribs: two on each long side, one on
        each short side, full depth, 45° lead-in at the top."""
        length, width, height = MAGNET[0] + MAGNET_CLEAR, MAGNET[1] + MAGNET_CLEAR, MAGNET[2] + 0.2
        pocket = Box(length, width, height + 1, align=(Align.CENTER, Align.CENTER, Align.MIN))
        ribs = []
        for x in (-length / 4, length / 4):
            for side in (-1, 1):
                ribs.append(Pos(x, side * (width / 2 - MAGNET_RIB / 2), 0) * Box(MAGNET_RIB_W, MAGNET_RIB, height - MAGNET_RIB, align=(Align.CENTER, Align.CENTER, Align.MIN)))
        for side in (-1, 1):
            ribs.append(Pos(side * (length / 2 - MAGNET_RIB / 2), 0, 0) * Box(MAGNET_RIB, MAGNET_RIB_W, height - MAGNET_RIB, align=(Align.CENTER, Align.CENTER, Align.MIN)))
        for r in ribs:
            pocket -= r
        return pocket

    @property
    def _tray_screw_r(self) -> float:
        return R0 - LEDGE_DEPTH / 2 - 0.5

    def _ledge(self, angle: float, d: float = LEDGE_DEPTH) -> Part:
        """Gusset against the wall: flat top at the tray's underside, 2 mm
        straight, then a 45° underside back to the wall (no supports)."""
        width = LEDGE_W
        section = Polygon((0, 0), (-d, 0), (-d, -2), (0, -2 - d), align=None)  # x inward, y = z
        block = extrude(Plane.XZ * section, width / 2, both=True)
        r_wall = F0 if abs(math.cos(math.radians(angle))) > 0.99 else R0
        placed = polar(r_wall + 1, angle, S.z_tray) * Rot(0, 0, angle) * Pos(1, 0, 0) * block
        return placed & extrude(profile(0.5), S.z_split)

    def _port(self, side: int, y: float, z: float) -> Part:
        w, h = USB_PLUG
        plane = Plane(origin=(side * (F0 - 3), y, z), x_dir=(0, 1, 0), z_dir=(side, 0, 0))
        return extrude(plane * RectangleRounded(w, h, USB_PLUG_R), WALL + 6)

    # --- tray -------------------------------------------------------------

    @cached_property
    def tray(self) -> Part:
        """In the assembled position; printed as is (flat, standoffs up)."""
        outline = profile(-RIM_IN - TRAY_CLEAR)
        for a in SCREW_ANGLES:
            outline -= boss_outline(a, TRAY_CLEAR)
        part = Pos(0, 0, S.z_tray) * extrude(outline, TRAY_T)

        # FC standoffs with M2 pilots
        for dx in (-FC_HOLE_PITCH / 2, FC_HOLE_PITCH / 2):
            for dy in (-FC_HOLE_PITCH / 2, FC_HOLE_PITCH / 2):
                at = Pos(S.fc_cx + dx, dy, S.z_tray_top)
                part += at * Cylinder(2.5, STANDOFF, align=(Align.CENTER, Align.CENTER, Align.MIN))
                part -= at * Pos(0, 0, -TRAY_T + 0.6) * Cylinder(
                    M2_PILOT / 2, STANDOFF + TRAY_T, align=(Align.CENTER, Align.CENTER, Align.MIN)
                )

        # Charger: rails along its long sides and a stop at its inner end
        cx0, cx1 = self._chg_x
        rail_h = CHG[2] + 0.8
        for side in (-1, 1):
            y = side * (CHG[1] / 2 + 0.3 + 0.6)
            part += box(cx0 + 2, cx1, y - 0.6, y + 0.6, S.z_tray_top, S.z_tray_top + rail_h)
        part += box(cx1 + 0.3, cx1 + 1.5, -CHG[1] / 2, CHG[1] / 2, S.z_tray_top, S.z_tray_top + rail_h)

        # Wire passes: battery to charger, step-up to FC
        part -= box(cx1 + 2.5, cx1 + 8.5, -6, 6, S.z_tray - 1, S.z_tray_top + 1)
        part -= box(S.fc_x0 + 6, S.fc_x0 + 18, FC_Y / 2 + 1.5, FC_Y / 2 + 5.5, S.z_tray - 1, S.z_tray_top + 1)

        # Notches for the locating pegs, open toward the wall
        for a in PEG_ANGLES:
            r_wall = F0 if abs(math.cos(math.radians(a))) > 0.99 else R0
            w = PEG_D + 2 * PEG_CLEAR
            inner = r_wall - PEG_IN - w / 2  # notch ends just past the peg's inner side
            notch = Pos(inner, -w / 2, S.z_tray - 1) * Box(10, w, TRAY_T + 2,
                                                              align=(Align.MIN, Align.MIN, Align.MIN))
            part -= Rot(0, 0, a) * notch

        # M2 clearance into the ledges
        for a in TRAY_SCREW_ANGLES:
            part -= polar(self._tray_screw_r, a, S.z_tray - 1) * Cylinder(
                M2_CLEAR / 2, TRAY_T + 2, align=(Align.CENTER, Align.CENTER, Align.MIN)
            )
        return part

    @property
    def _chg_x(self) -> tuple[float, float]:
        # Receptacle mouth at the rim's inner edge, like the FC, so the tray
        # still goes in past the rim; the board starts behind its overhang
        x0 = -(F0 - RIM_IN - FC_EDGE_GAP) + CHG_USB_OVERHANG
        return x0, x0 + CHG[0]

    # --- lid --------------------------------------------------------------

    @cached_property
    def lid(self) -> Part:
        """In the assembled position (exported upside down for printing)."""
        height = S.z_top - S.z_split
        part = Pos(0, 0, S.z_split) * extrude(profile(WALL), height)
        part = fillet(part.edges().group_by(Axis.Z)[-1], LID_FILLET)
        part -= Pos(0, 0, S.z_split - 1) * extrude(profile(-RIM_IN), S.z_lid_inner - S.z_split + 1)

        # Screw bosses down to the split
        for a in SCREW_ANGLES:
            part += polar(S.boss_r(), a, S.z_split) * Cylinder(
                BOSS_R, S.z_lid_inner - S.z_split, align=(Align.CENTER, Align.CENTER, Align.MIN)
            ) & extrude(profile(0), S.z_top)

        # Alignment skirt into the rim opening, notched at the bosses
        d_out = -RIM_IN - SKIRT_CLEAR
        joint = 1.5  # above the split, the skirt widens out to the lid wall
        skirt = Pos(0, 0, S.z_split - SKIRT_H) * extrude(band(d_out - SKIRT_T, d_out), SKIRT_H + joint)
        skirt += Pos(0, 0, S.z_split) * extrude(band(d_out - SKIRT_T, -RIM_IN + 0.5), joint)
        for a in SCREW_ANGLES:
            skirt -= Pos(0, 0, S.z_split - SKIRT_H - 1) * extrude(boss_outline(a, 0.5), SKIRT_H + 1)
        part += skirt

        # GPS cradle: four L-shaped corner posts hanging from the top skin,
        # so the cable can leave from any side
        gx, gy = GPS[0] + 2 * GPS_CLEAR, GPS[1] + 2 * GPS_CLEAR
        depth = GPS[2] * 0.5
        wall, leg = 1.6, 5.0
        frame = Rectangle(gx + 2 * wall, gy + 2 * wall) - Rectangle(gx, gy)
        corners = None
        for sx in (-1, 1):
            for sy in (-1, 1):
                c = Pos(sx * (gx / 2 + wall - leg / 2), sy * (gy / 2 + wall - leg / 2)) * Rectangle(leg, leg)
                corners = c if corners is None else corners + c
        cradle = Pos(0, 0, S.z_lid_inner - depth) * extrude(frame & corners, depth)
        part += cradle

        with BuildPart() as bp:
            add(part)  # noqa: build123d 0.13 add()
            for a in SCREW_ANGLES:
                with Locations(polar(S.boss_r(), a, S.z_top)):
                    ClearanceHole(screw("M3", SCREW_LEN))
        return bp.part

    # --- components (keep-outs) -----------------------------------------

    @cached_property
    def components(self) -> dict[str, Part]:
        cx0, cx1 = self._chg_x
        return {
            "cell": self._beside_cell(0, Rot(0, 90, 0) * Cylinder(CELL_D / 2, CELL_L + 2 * CELL_END)
                                      , S.floor + CELL_D / 2),
            "step-up": self._beside_cell(
                -(CELL_D / 2 + BAY_GAP + STEPUP[1] / 2),
                Box(STEPUP[0], STEPUP[1], STEPUP[2], align=(Align.CENTER, Align.CENTER, Align.MIN)), S.floor),
            "switch": box(-F0 + SWITCH_PAD, -F0 + SWITCH_PAD + SWITCH_DEPTH,
                          SWITCH_Y - SWITCH_EARS / 2, SWITCH_Y + SWITCH_EARS / 2,
                          S.floor + S.bay_h / 2 - SWITCH_BODY[1] / 2, S.floor + S.bay_h / 2 + SWITCH_BODY[1] / 2),
            "XT30": self._beside_cell(
                CELL_D / 2 + BAY_GAP + XT30[1] / 2,
                Box(XT30[0], XT30[1], XT30[2], align=(Align.CENTER, Align.CENTER, Align.MIN)), S.floor),
            "FC": box(S.fc_x0, S.fc_x1, -FC_Y / 2, FC_Y / 2, S.z_fc_base + 0.01, S.z_fc_top)
            + box(S.fc_x1 - 7.0, S.fc_x1 + FC_USB_OVERHANG, FC_USB_Y - FC_USB[0] / 2, FC_USB_Y + FC_USB[0] / 2,
                  S.z_fc_top_face, S.z_fc_top_face + FC_USB[1]),
            "charger": box(cx0, cx1, -CHG[1] / 2, CHG[1] / 2, S.z_tray_top, S.z_tray_top + CHG[2] + CHG_PARTS)
            + box(cx0 - CHG_USB_OVERHANG, cx0 + 7.0, CHG_USB_Y - CHG_USB[0] / 2, CHG_USB_Y + CHG_USB[0] / 2,
                  S.z_tray_top + CHG[2], S.z_tray_top + CHG[2] + CHG_USB[1]),
            "GPS": box(-GPS[0] / 2, GPS[0] / 2, -GPS[1] / 2, GPS[1] / 2, S.z_gps_bottom, S.z_lid_inner),
        }

    def _beside_cell(self, across: float, shape: Part, z: float) -> Part:
        """Place shape (built along x) parallel to the cell, `across` mm from
        the cell's axis toward +y-x (negative: toward the DC-DC side)."""
        a = math.radians(CELL_ANGLE)
        normal = (-math.sin(a), math.cos(a))  # +y-x for 45°
        offset = CELL_OFFSET + across
        return Pos(normal[0] * offset, normal[1] * offset, z) * Rot(0, 0, CELL_ANGLE) * shape

    # --- project ----------------------------------------------------------

    def extra_parts(self) -> list[tuple[str, Part, int]]:
        lid_print = Rot(180, 0, 0) * self.lid
        lid_print = Pos(0, 0, -lid_print.bounding_box().min.Z) * lid_print
        tray_print = Pos(0, 0, -S.z_tray) * self.tray
        return [
            ("lid", lid_print, 1),
            ("tray", tray_print, 1),
            ("fittest_rim", self.fit_test_rim, 1),
            ("tpu_gasket", self.tpu_gasket, 1),
            ("tpu_usb_plug", self.tpu_usb_plug, 1),
            ("tpu_pad", self.tpu_pad, 1),
        ]

    @cached_property
    def tpu_gasket(self) -> Part:
        """Lid gasket for the rim groove, printed flat."""
        ring = band(GROOVE_D0 + TPU_GASKET_CLEAR, GROOVE_D1 - TPU_GASKET_CLEAR)
        return extrude(ring, TPU_GASKET_H)

    @cached_property
    def tpu_usb_plug(self) -> Part:
        """Stopper for the charging port: plug + flange + pull tab with a
        lanyard hole. Printed flange down."""
        w, h = USB_PLUG
        flange = extrude(RectangleRounded(w + 2 * TPU_PLUG_FLANGE, h + 2 * TPU_PLUG_FLANGE,
                                          USB_PLUG_R + TPU_PLUG_FLANGE), TPU_PLUG_FLANGE_T)
        plug = Pos(0, 0, TPU_PLUG_FLANGE_T) * extrude(
            RectangleRounded(w + 2 * TPU_PLUG_SQUEEZE, h + 2 * TPU_PLUG_SQUEEZE, USB_PLUG_R + TPU_PLUG_SQUEEZE),
            TPU_PLUG_DEPTH)
        tab_l, tab_w = 10.0, 6.0
        x0 = (w + 2 * TPU_PLUG_FLANGE) / 2 - 1
        tab = Pos(x0 + tab_l / 2, 0, 0) * extrude(RectangleRounded(tab_l, tab_w, 2.5), TPU_PLUG_FLANGE_T)
        tab -= Pos(x0 + tab_l - 3, 0, -1) * Cylinder(1.2, TPU_PLUG_FLANGE_T + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
        return flange + plug + tab

    @cached_property
    def tpu_pad(self) -> Part:
        """Roof pad: the base's bottom face (inside its chamfer), taped on."""
        return extrude(profile(WALL - CHAMFER_BOTTOM - 0.5), TPU_PAD_T)

    @cached_property
    def fit_test_rim(self) -> Part:
        """The base above S.z_split - FIT_TEST_H, standing on the cut."""
        z0 = S.z_split - FIT_TEST_H
        keep = Pos(0, 0, z0) * Box(300, 300, FIT_TEST_H + 1, align=(Align.CENTER, Align.CENTER, Align.MIN))
        return Pos(0, 0, -z0) * (self.base & keep)

    def check(self) -> None:
        problems = []
        # The lid screw has to bite into the insert without bottoming out
        under_head = (S.z_top - S.z_split) - (SCREW_HEAD_H + 0.2)
        engagement = SCREW_LEN - under_head
        if not MIN_ENGAGEMENT <= engagement <= INSERT_LEN + 0.5:
            problems.append(f"M3 x {SCREW_LEN}: {engagement:.1f} mm into the insert (want {MIN_ENGAGEMENT}..{INSERT_LEN + 0.5})")
        squeeze = MAGNET_RIB - MAGNET_CLEAR / 2  # per side, nominal
        for hole_error in (-0.15, 0.0, 0.15):  # printed pocket too small / right / too big, per side
            s = squeeze - hole_error
            if not 0.0 < s < 0.35:
                problems.append(f"magnet crush ribs squeeze {s:.2f} mm/side with {hole_error:+.2f} mm hole error (want 0..0.35)")
        prints = {"base": self.base, "tray": self.tray, "lid": self.lid}
        comps = self.components
        for cname, comp in comps.items():
            for pname, part in prints.items():
                v = (comp & part).volume
                if v > 0.01:
                    problems.append(f"{cname} hits the {pname} ({v:.2f} mm³)")
        names = list(comps)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                v = (comps[a] & comps[b]).volume
                if v > 0.01:
                    problems.append(f"{a} and {b} overlap ({v:.2f} mm³)")
        for a, b in (("base", "tray"), ("base", "lid"), ("tray", "lid")):
            v = (prints[a] & prints[b]).volume
            if v > 0.01:
                problems.append(f"{a} and {b} overlap ({v:.2f} mm³)")
        # The tray goes in from the top with the FC and charger on it: their
        # footprints must clear the rim and bosses all the way up
        for name in ("FC", "charger"):
            bb = comps[name].bounding_box()
            column = box(bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, S.z_split + 1)
            v = (column & self.base).volume
            if v > 0.01:
                problems.append(f"{name} can't be lowered in past the rim or bosses ({v:.2f} mm³)")
        # Pegs stand on the ledge over their whole footprint, nothing in the air
        for a in PEG_ANGLES:
            r_wall = F0 if abs(math.cos(math.radians(a))) > 0.99 else R0
            foot = polar(r_wall - PEG_IN, a, S.z_tray - 0.5) * Cylinder(
                PEG_D / 2, 0.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
            if (foot & self.base).volume < foot.volume * 0.99:
                problems.append(f"peg at {a}° overhangs its ledge")
        if problems:
            raise CheckFailed("; ".join(problems))
        bb = self.base.bounding_box()
        print(f"  M3 x {SCREW_LEN}: {engagement:.1f} mm into the insert")
        print(f"  puck: {bb.size.X:.1f} x {bb.size.Y:.1f} mm, {S.z_top:.1f} mm tall "
              f"(split at {S.z_split:.1f}, tray at {S.z_tray:.1f})")

    def preview(self) -> list[tuple[str, Shape, float]]:
        return [("base", self.base, 1.0), ("tray", self.tray, 1.0), ("lid", self.lid, 0.4)] + [
            (n, c, 0.6) for n, c in self.components.items()
        ]

    def renders(self) -> list[Render]:
        cut = Pos(0, -100, 0) * Box(300, 200, 200)
        section = [s - cut for s in (self.base, self.tray, self.lid)] + [c - cut for c in self.components.values()]
        return [
            Render("render.svg", [self.base, self.tray, self.lid]),
            Render("render_section.svg", section, direction=(0, -1, 0.35)),
            Render("render_open.svg", [self.base, self.tray] + list(self.components.values())),
        ]


if __name__ == "__main__":
    sys.exit(PuckCase.main())
