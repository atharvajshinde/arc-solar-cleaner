"""
ARC — ARC carrier PCB v5 (real board) for the digital twin
=====================================================================
Geometry is taken from hardware/pcb/kicad/arc_carrier.kicad_pcb: the COMPONENTS and THT_ROWS
blocks below are the layout's courtyards. If the board changes, update them. Coordinates are KiCad millimetres (x right, y DOWN).
Heights are the BOM parts' datasheet heights (JST-XH: mated plug; U8_UFL: the mated antenna plug).

v4 is v3 plus 12 mm on +ky (95 x 56): two drive bridges, encoder / end-stop plugs, every
plug on a long edge with fingertip room. v5 adds a 37 x 22.5 tab on the low-ky edge
(datums.PCB_TAB_K) carrying the LoRaWAN radio (RAK3172, U.FL at datums.PCB_UFL_K) and seven
M3 holes (MH5/MH6 at the bottom corners, MH7 on the tab). The DevKit position and the pin-free
cooling band (ky 90..110) are unchanged.

Placement (datums.PCB_OX / PCB_OY): rotated 90° so the underside band between the DevKit
socket rows runs toward the rear-wall heatsink:  tray X = PCB_OX - ky,  tray Y = PCB_OY - kx.
"""

from __future__ import annotations

from . import datums as D
from .primitives import box, cyl_z

# <v5-generated> copied out of the KiCad layout
# (ref, kx0, ky0, kx1, ky1, height above the board top) - courtyard rectangles
COMPONENTS = [
    ("C1", 72.31, 100.06, 81.69, 107.14, 7.7),
    ("C2", 74.50, 108.06, 83.89, 115.14, 7.7),
    ("C3", 59.26, 108.50, 61.55, 113.09, 1.8),
    ("C4", 72.88, 111.53, 74.33, 114.47, 0.5),
    ("C5", 80.86, 116.00, 83.14, 120.59, 1.8),
    ("C6", 72.41, 96.25, 77.00, 98.55, 1.8),
    ("C7", 77.31, 96.25, 81.89, 98.55, 1.8),
    ("C8", 83.88, 112.92, 85.33, 115.88, 0.5),
    ("C9", 68.83, 88.17, 71.78, 89.62, 0.5),
    ("C10", 87.12, 87.88, 90.08, 89.33, 0.5),
    ("C11", 123.06, 99.11, 125.34, 103.69, 1.8),
    ("C12", 125.78, 103.42, 127.22, 106.38, 0.5),
    ("C13", 129.53, 104.17, 132.47, 105.62, 0.5),
    ("C14", 123.92, 92.67, 126.88, 94.12, 0.5),
    ("C15", 143.46, 98.81, 145.75, 103.39, 1.8),
    ("C16", 143.46, 93.91, 145.75, 98.50, 1.8),
    ("C17", 108.72, 107.83, 110.17, 110.78, 0.5),
    ("C18", 111.25, 107.83, 112.70, 110.78, 0.5),
    ("C19", 103.64, 107.83, 105.08, 110.78, 0.5),
    ("C20", 106.17, 107.83, 107.62, 110.78, 0.5),
    ("C21", 113.80, 107.83, 115.25, 110.78, 0.5),
    ("C22", 116.33, 107.83, 117.78, 110.78, 0.5),
    ("C23", 124.25, 73.11, 126.55, 77.69, 1.8),
    ("C24", 114.00, 74.75, 118.59, 77.05, 1.8),
    ("C25", 112.17, 74.42, 113.62, 77.38, 0.5),
    ("C26", 108.17, 74.42, 109.62, 77.38, 0.5),
    ("D1", 58.58, 122.70, 62.42, 126.09, 1.1),
    ("D2", 73.66, 118.11, 77.14, 125.09, 2.4),
    ("D3", 135.50, 96.86, 142.50, 100.34, 2.4),
    ("D4", 142.96, 103.70, 146.44, 110.69, 2.4),
    ("F1", 62.26, 113.86, 66.14, 119.75, 1.0),
    ("H1", 97.52, 110.94, 146.76, 114.47, 8.5),
    ("H2", 97.52, 85.53, 146.76, 89.06, 8.5),
    ("J1", 61.26, 126.85, 69.64, 133.59, 9.8),
    ("J2", 83.25, 126.85, 101.64, 133.59, 9.8),
    ("J3", 61.40, 78.36, 79.79, 85.09, 9.8),
    ("J4", 80.56, 78.35, 88.94, 85.09, 9.8),
    ("J5", 72.25, 126.85, 80.64, 133.59, 9.8),
    ("J6", 104.25, 126.85, 112.64, 133.59, 9.8),
    ("J7", 115.25, 126.85, 123.64, 133.59, 9.8),
    ("J8", 126.25, 126.85, 139.64, 133.59, 9.8),
    ("L1", 135.66, 101.56, 142.34, 108.05, 4.5),
    ("Q1", 62.51, 121.47, 65.89, 125.33, 1.1),
    ("Q2", 69.91, 121.28, 73.30, 125.12, 1.1),
    ("R1", 59.73, 120.67, 62.67, 122.12, 0.5),
    ("R2", 133.12, 94.47, 136.07, 95.92, 0.5),
    ("R3", 129.53, 94.47, 132.47, 95.92, 0.5),
    ("R4", 131.53, 106.88, 134.47, 108.33, 0.5),
    ("R5", 127.12, 92.67, 130.07, 94.12, 0.5),
    ("R6", 125.78, 95.53, 127.22, 98.47, 0.5),
    ("R7", 126.50, 81.53, 127.94, 84.47, 0.5),
    ("R8", 123.95, 81.53, 125.41, 84.47, 0.5),
    ("R9", 118.88, 81.53, 120.33, 84.47, 0.5),
    ("R10", 116.33, 81.53, 117.78, 84.47, 0.5),
    ("R11", 118.88, 114.92, 120.33, 117.88, 0.5),
    ("R12", 82.58, 102.53, 84.03, 105.47, 0.5),
    ("R13", 68.97, 96.42, 70.42, 99.38, 0.5),
    ("R14", 86.42, 98.17, 89.38, 99.62, 0.5),
    ("R15", 111.25, 81.53, 112.70, 84.47, 0.5),
    ("R16", 67.88, 120.12, 69.33, 123.08, 0.5),
    ("R17", 103.64, 81.53, 105.08, 84.47, 0.5),
    ("R18", 101.09, 81.53, 102.55, 84.47, 0.5),
    ("R19", 95.28, 120.33, 96.72, 123.28, 0.5),
    ("R20", 97.78, 120.33, 99.22, 123.28, 0.5),
    ("R21", 72.47, 87.12, 73.92, 90.08, 0.5),
    ("R22", 74.67, 87.12, 76.12, 90.08, 0.5),
    ("R23", 108.72, 114.92, 110.17, 117.88, 0.5),
    ("R24", 111.25, 114.92, 112.70, 117.88, 0.5),
    ("R25", 103.64, 114.92, 105.08, 117.88, 0.5),
    ("R26", 106.17, 114.92, 107.62, 117.88, 0.5),
    ("R27", 106.47, 120.72, 107.92, 123.67, 0.5),
    ("R28", 117.47, 120.72, 118.92, 123.67, 0.5),
    ("R29", 113.80, 114.92, 115.25, 117.88, 0.5),
    ("R30", 116.33, 114.92, 117.78, 117.88, 0.5),
    ("R31", 110.17, 74.42, 111.62, 77.38, 0.5),
    ("R32", 106.17, 74.42, 107.62, 77.38, 0.5),
    ("R33", 117.53, 56.67, 120.47, 58.12, 0.5),
    ("R34", 117.53, 58.88, 120.47, 60.33, 0.5),
    ("R35", 118.08, 65.53, 119.53, 68.47, 0.5),
    ("RS1", 62.27, 104.47, 66.12, 112.12, 0.65),
    ("U1", 127.31, 97.91, 134.69, 103.30, 1.75),
    ("U2", 66.81, 110.91, 72.19, 118.30, 1.75),
    ("U3", 84.16, 104.41, 89.55, 112.39, 1.7),
    ("U4", 63.30, 90.00, 68.69, 98.00, 1.7),
    ("U5", 82.67, 90.00, 88.06, 98.00, 1.7),
    ("U6", 100.36, 120.91, 104.44, 124.30, 1.45),
    ("U7", 78.86, 85.91, 82.94, 89.30, 1.45),
    ("U8", 99.20, 56.45, 116.28, 73.53, 2.6),
    ("U8_UFL", 100.70, 58.20, 103.70, 61.20, 3.5),
    ("U9", 118.86, 73.91, 122.94, 77.30, 1.45),
]

# Through-hole pin rows (KiCad pad centres): they protrude below the board
THT_ROWS = [  # (label, kx0, kx1, ky)
    ("H1 socket pins", 99.28, 145.00, 112.7),
    ("H2 socket pins", 99.28, 145.00, 87.3),
    ("J1 pins", 64.20, 66.70, 129.7),
    ("J2 pins", 86.20, 98.70, 129.7),
    ("J3 pins", 64.35, 76.85, 81.2),
    ("J4 pins", 83.50, 86.00, 82.245),
    ("J5 pins", 75.20, 77.70, 129.7),
    ("J6 pins", 107.20, 109.70, 129.7),
    ("J7 pins", 118.20, 120.70, 129.7),
    ("J8 pins", 129.20, 136.70, 129.7),
]
# </v5-generated>
PIN_PROTRUSION = 2.5        # trimmed lead length below the board (ASSUMED)

RADIO_REFS = ("U8", "U8_UFL")   # the RAK3172 and its mated antenna plug: a separate part (radio kit)
SOCKET_ROWS = {"H1": 112.7, "H2": 87.3}   # female-socket pin rows (KiCad y)

# ESP32-DevKitC V4 on the H1/H2 sockets (Espressif: 54.4 x 27.9 mm, 25.4 mm row pitch)
SOCKET_H = 8.5              # 2.54 mm female header
MALE_HDR_H = 2.5            # DevKit male-header plastic resting on the socket
DEVKIT = (93.9, 86.05, 148.3, 113.95)       # board outline (antenna end at kx 93.9, USB end flush +1)
DEVKIT_T = 1.6
WROOM = (93.9, 91.0, 119.4, 109.0, 3.1)     # module incl. shield can
USB = (144.0, 96.0, 149.3, 104.0, 2.9)      # micro-USB


def k2t(kx: float, ky: float) -> tuple[float, float]:
    """KiCad (x, y) -> tray (X, Y)."""
    return D.PCB_OX - ky, D.PCB_OY - kx


def _kbox(kx0, ky0, kx1, ky1, z0, z1):
    xa, ya = k2t(kx0, ky0)
    xb, yb = k2t(kx1, ky1)
    return box(min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb), z0, z1)


def holes_tray():
    return [k2t(kx, ky) for kx, ky in D.PCB_HOLES_K]


def board_blank(z0: float):
    """The bare FR-4: the v4 rectangle + the v5 radio tab (corner radii not modelled)."""
    z1 = z0 + D.PCB_T
    b = _kbox(D.PCB_KX0, D.PCB_KY0, D.PCB_KX1, D.PCB_KY1, z0, z1)
    tx0, ty0, tx1, ty1 = D.PCB_TAB_K
    return b + _kbox(tx0, ty0, tx1, ty1 + 0.5, z0, z1)       # 0.5 mm overlap: one solid


def ufl_tray() -> tuple[float, float]:
    """Tray (X, Y) of the radio's U.FL socket: where the antenna pigtail starts."""
    return k2t(*D.PCB_UFL_K)


def carrier_pcb(z0: float):
    """Board + every footprint envelope + under-side pin stubs + the DevKit stack (one solid)."""
    z1 = z0 + D.PCB_T
    b = board_blank(z0)
    for ref, a, c, e, f, h in COMPONENTS:
        if ref in RADIO_REFS:
            continue
        if ref in SOCKET_ROWS:                                 # real 2.54 mm body, not the 0.25-wide courtyard
            ky = SOCKET_ROWS[ref]
            c, f = ky - 1.27, ky + 1.27
        b += _kbox(a, c, e, f, z1, z1 + h)
    for _lbl, a, e, ky in THT_ROWS:
        b += _kbox(a - 0.6, ky - 0.6, e + 0.6, ky + 0.6, z0 - PIN_PROTRUSION, z0)
    zd0 = z1 + SOCKET_H
    for ky in (87.3, 112.7):                                   # male headers on the sockets
        b += _kbox(99.28 - 1.27, ky - 1.27, 145.0 + 1.27, ky + 1.27, zd0, zd0 + MALE_HDR_H)
    zd1 = zd0 + MALE_HDR_H
    b += _kbox(*DEVKIT, zd1, zd1 + DEVKIT_T)
    a, c, e, f, h = WROOM
    b += _kbox(a, c, e, f, zd1 + DEVKIT_T, zd1 + DEVKIT_T + h)
    a, c, e, f, h = USB
    b += _kbox(a, c, e, f, zd1 + DEVKIT_T, zd1 + DEVKIT_T + h)
    for x, y in holes_tray():
        b -= cyl_z(D.PCB_HOLE_D, z0 - 3.0, z1 + 0.01, x, y)
    return b


def radio_module(z0: float):
    """RAK3172 module envelope + the antenna plug on its U.FL, soldered onto the radio tab."""
    z1 = z0 + D.PCB_T
    boxes = [_kbox(a, c, e, f, z1, z1 + h) for ref, a, c, e, f, h in COMPONENTS if ref in RADIO_REFS]
    return boxes[0] + boxes[1]


def devkit_top_z(z0: float) -> float:
    return z0 + D.PCB_T + SOCKET_H + MALE_HDR_H + DEVKIT_T + WROOM[4]
