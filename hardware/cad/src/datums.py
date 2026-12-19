"""
ARC — Clean-Sheet CAD (Phase 2) — MASTER DATUMS
===========================================================
Single source of truth for every Cartesian coordinate, COTS dimension,
fit clearance and material density used by the clean-sheet digital twin.

GLOBAL FRAME (right-handed, millimetres)
    X : across the panel (along the crossbeam / roller axis). X = 0 is the
        panel centreline. +X = right side (25GA roller-motor side).
    Y : direction of travel. Y = 0 is the roller/glass contact line.
        -Y = FRONT (crossbeam, N20 driven wheels), +Y = REAR (air-knife).
    Z : normal to the glass. Z = 0 is the glass surface, +Z away from glass.

Nothing in the other modules may hard-code a coordinate that is not derived
from a name in this file.
"""

from __future__ import annotations

import math

# =============================================================================
# 0. MODELLING CONVENTIONS
# =============================================================================
EPS = 0.01                 # Boolean overshoot for through-cuts (mm)
FIT = 0.05                 # Diametral model clearance on slip/clearance fits (mm)
PRESS = 0.02               # Diametral model clearance on press/transition fits (mm)
COLLISION_TOL_MM3 = 1e-4   # Interference volumes below this are reported as 0.0000
CLEARANCE_MIN_AIRKNIFE = 6.0  # Required radial clearance cowl -> free-loft sleeve (mm)

# =============================================================================
# 1. CHASSIS SPINE — 2020 V-SLOT CROSSBEAM
# =============================================================================
BEAM_LEN = 350.0
BEAM_W = 20.0
BEAM_Y = -35.0             # Beam centre Y
BEAM_Z = 45.0              # Beam centre Z
BEAM_TOP_Z = BEAM_Z + BEAM_W / 2          # 55.0 — tray floor datum
BEAM_CORE_BORE_D = 4.2
BEAM_END_TAP_D = 5.0       # M5 end tap (thread major, modelled)
BEAM_END_TAP_DEPTH = 12.0
# 2020 V-slot section (OpenBuilds; from the CC BY-SA 4.0 OpenSCAD port of their official models,
# github.com/matthew-yates/openbuildsParts vSlots.scad). The same section is used for the crossbeam and the rails.
# Each face: 45° V-groove 9.16 wide at the face, closing to the 6.25 lip opening at 1.455 deep.
BEAM_V_FACE_W = 9.16       # V-groove width at the outer face
BEAM_V_DEPTH = 1.455       # depth of the 45° chamfers
BEAM_SLOT_OPEN = 6.25      # Slot opening width through the lip (below the V)
BEAM_LIP_T = 1.8           # Lip thickness
BEAM_SLOT_DEPTH = 5.9      # Face to cavity floor
BEAM_CAV_W_OUTER = 11.0    # Cavity width just under the lip
BEAM_CAV_W_INNER = 5.6     # Cavity width at the floor
BEAM_CORNER_R = 0.5        # External corner radius (OpenBuilds section; clones: measure)

# =============================================================================
# 2. LOCOMOTION — RAILS, BOGIES, V-WHEELS
# =============================================================================
RAIL_X = 158.60            # Guide-rail centrelines at X = ±RAIL_X (v4: wheels 1 mm further in, see VWHEEL_SPACER_LEN)
RAIL_W = 20.0
RAIL_LEN = 600.0           # modelled test-bed length (Y = ±300)
VWHEEL_OD = 15.23          # OpenBuilds Mini V (Delrin listed 15.23–15.4: measure)
VWHEEL_W = 8.8
VWHEEL_BORE = 5.0
# Tread: flat crown + 45° flanks that seat on the V-slot chamfers (90° included V).
VWHEEL_CROWN_W = 5.9       # ASSUMED (OpenBuilds V-wheel tread crown); checks out against the published
                           # Mini V axle spacing of 11.9 mm + rail section (32.03 here vs 31.9 published: eccentric preload)
VWHEEL_V_DEPTH = (VWHEEL_W - VWHEEL_CROWN_W) / 2  # 1.45 radial flank drop to the wheel faces
VWHEEL_SPACER_OD = 8.0
VWHEEL_SPACER_LEN = 7.0     # v4: 6 mm spacer + 1 mm M5 shim: endplate 1.4 mm clear of the rail (was 0.4)
# Seating: the flanks touch the groove chamfers when the crown is this far below the rail face.
VWHEEL_SEAT_DEPTH = (BEAM_V_FACE_W - VWHEEL_CROWN_W) / 2          # 1.63
VWHEEL_SEAT_CLR = 0.02     # nominal flank clearance (modelled); the eccentric adds the real preload
WHEEL_AXLE_TO_FACE = VWHEEL_OD / 2 - VWHEEL_SEAT_DEPTH + VWHEEL_SEAT_CLR * math.sqrt(2)   # 6.01
WHEEL_TOP_Y = 55.0         # Top wheels at Y = ±55 (front = -55 driven)
WHEEL_TOP_Z = -7.615
WHEEL_BOT_Y = 0.0
RAIL_TOP_Z = WHEEL_TOP_Z - WHEEL_AXLE_TO_FACE     # -13.62
RAIL_BOT_Z = RAIL_TOP_Z - RAIL_W                  # -33.62
RAIL_Z = (RAIL_TOP_Z + RAIL_BOT_Z) / 2
WHEEL_BOT_Z = RAIL_BOT_Z - WHEEL_AXLE_TO_FACE     # -39.64 (was -42.845 with a flat-tangent rail: 3.2 mm loose)

ECC_BOSS_D = 7.15          # Eccentric boss (in the plate)
ECC_THROW = 0.79           # Cam throw; boss axis sits at neutral (+Y offset)
ECC_HEX_AF = 10.0          # (v3 eccentric hex, under the rail: replaced by the v5 eccentric axle below)
# v5 eccentric AXLE, adjusted from OUTSIDE the plate (the v3 hex sat under the rail: no spanner fitted).
# Inside: Ø5 stub through the wheel bearings + Ø7 shoulder (wheel axis), Ø9.6 flange on the plate's inner
# face (boss axis). Outside: M6 thread with a thin lock nut + a 3 mm hex socket in the end face.
# Loosen the nut, turn the socket, tighten the nut: the wheel screw inside is never touched.
ECC_FLANGE_D = 9.6         # 1.2 mm under the rail (the v3 hex was 0.6)
ECC_SHOULDER_D, ECC_SHOULDER_T = 7.0, 1.0   # bears on the inner race only
# The boss is shorter than the plate and the M6 thread ends in a relief INSIDE the plate (drawing ARC-M-01):
# a die can't cut full threads up to a shoulder, and a boss as long as the plate lets the nut land on the
# axle's own step (no clamp) whenever the printed plate is a little thin.
ECC_BOSS_L = 3.0           # Ø7.15 boss from the plate's inner face (takes the wheel load in the plate hole)
ECC_RELIEF_D = 4.4         # DIN 76 thread undercut for M6 (d - 1.6)
ECC_THREAD_D = 6.0         # M6 (modelled at thread major)
ECC_THREAD_L = 5.5         # past the plate's outer face: lock nut 3.2 + 2.3 for the socket
ECC_SOCKET_AF, ECC_SOCKET_DEPTH = 3.0, 3.5
ECC_NUT_AF, ECC_NUT_T = 10.0, 3.2          # M6 thin nut (ISO 4035)

# Bogie endplate (PA-CF)
PLATE_T = 5.0
PLATE_X_IN = 170.0         # Inner face |X|
PLATE_X_OUT = PLATE_X_IN + PLATE_T   # 175.0 — equals BEAM_LEN / 2
KEY_BOSS_T = 3.0           # Outer keyway boss (pocket floor) thickness
KEY_BOSS_W = 30.0
KEY_POCKET_W = BEAM_W + 0.2
PLATE_R_WHEEL = 14.0       # Hull radii of the endplate outline (covers Ø27 N20 cap)
PLATE_R_LOBE = 9.0         # Bottom teardrop lobe radius (spec R = 9.0)
PLATE_R_AXLE = 21.0       # covers the 25GA housing flange (Ø42)
PLATE_R_BEAM = 18.0
WHEEL_X_OUT = PLATE_X_IN - VWHEEL_SPACER_LEN      # 164.0  wheel outer face
WHEEL_X_IN = WHEEL_X_OUT - VWHEEL_W               # 155.2  wheel inner face

# N20 drive gearmotor (flats along Z)
N20_W = 12.0               # across Y
N20_H = 10.0               # across Z
N20_GEAR_L = 9.0
N20_MOTOR_L = 15.0
N20_CAP_L = 2.0
N20_SHAFT_D = 3.0
N20_SHAFT_L = 10.0
N20_SHAFT_FLAT_Z = 1.0      # D-flat: the flat sits this far above the shaft axis, on the +Z side (n20_motor)
N20_SHAFT_FLAT_GAP = 1.0    # the flat stops this far short of the gearbox face (full round shaft there)
N20_FACE_X = 182.5         # |X| of gearbox output face
# Hall encoder on the motor's back (PCB v4 and the firmware read it). Waveshare GM12-N20 EN drawing
# (2024-02-20): the board is 18.5 x 12, flush with the motor on one 12 mm side and running 8.5 mm past
# it across the 10 mm side; a 6-pin plug on that overhang points straight back; 30.5 mm overall vs
# 24.13 without. Our N20 is modelled 1.9 mm longer than that one, so the real part has more room.
# Robu drawing (SKU 1607487): gearbox 9, can 16, encoder end 5.48 = 30.48 without the shaft
# (CAD 32.3 to the plug back: 1.8 mm spare, length kept); board 19 tall, plug on the overhang about 7.6-14 above the axis.
N20_ENC_GAP = 1.0          # end bell -> board (magnet disc)
N20_ENC_PCB_T = 1.0
N20_ENC_W = 12.0           # along Y (the motor's 12 mm side)
N20_ENC_H = 19.0           # PUBLISHED (Robu drawing): along Z, from the motor's -Z flat up past its +Z flat
N20_ENC_CONN = (9.0, 6.4, 4.3)   # 6-pin plug on the board's back: along Y, along Z (Robu drawing, scaled), height (X)
N20_ENC_CONN_Z = 10.8      # plug centre above the motor axis (Robu drawing, scaled: 7.6-14.0)
N20_ENC_PLUG_L = 2.0       # mated cable plug + strain relief past the header
N20_ENC_LEAD_D = 4.5       # grommet bore: 6-wire lead Ø3.94 + 0.4 push, rounded up
# The magnet disc sits on the motor's rear shaft BEHIND the board, not between board and end bell (our
# photo of the bought Robu motor, 9 Dec 2026; the maker drawing shows nothing behind the board). Size is an
# ESTIMATE from that photo (a bit narrower than the 12 mm board); not measured yet.
N20_ENC_MAG_D = 9.6        # ESTIMATE from the photo (kept under the 10 mm motor height so it is not tangent to the board edge)
N20_ENC_MAG_L = 3.0        # ESTIMATE: how far the disc stands proud of the board's back
# Two black Hall sensors (silk O1 / O2, the A and B outputs) sit on the board's back beside the disc, between it
# and the plug (from a photo of ours). They ARE the encoder: never cut them off. Sizes are ESTIMATES (photo).
N20_ENC_HALL = (3.0, 4.0, 3.0)     # ESTIMATE: along Y, along Z, proud of the board's back (X)
N20_ENC_HALL_YZ = ((-4.0, 5.5), (4.0, 5.5))   # ESTIMATE: centres from the motor axis (Y, Z)
# v7 pocket in the rear cap: the whole board width (not a Ø12 round), from the board's bottom edge up past the
# sensors, so magnet + both sensors clear. Width leaves 1.1 mm of wall to the cap-screw counterbores.
N20_CAP_ENC_POCKET_HW = 6.3        # half width along Y (board 12 wide + 0.3 a side)
N20_CAP_ENC_POCKET_ZTOP = 9.5      # top above the motor axis (sensors end ~7.5, plug chamber takes over above 6.5)
N20_CAP_MAG_POCKET_DEPTH = 8.0     # from the cap's inner (gasket) face; leaves 2.5 mm of back wall (= N20_CAP_WALL).
                                   # Generous on purpose (10 Dec 2026): the first caps (no pocket) would not close
                                   # over the real motor; 6.8 mm behind the board vs the ~3 mm estimate, sizes not measured

# =============================================================================
# 3. ROLLER SUBSYSTEM
# =============================================================================
AXLE_Y = 0.0
SLEEVE_FREE_D = 52.6
SLEEVE_NOM_D = 50.0
SLEEVE_COMPRESS = 1.0
AXLE_Z = SLEEVE_FREE_D / 2 - SLEEVE_COMPRESS       # 25.3
ROD_D = 3.992              # EN31 Ø4 h6 at least-material condition
ROD_D_NOM = 4.0
ROD_LEN = 390.0
ROD_X = ROD_LEN / 2        # rod spans X in [-195, +195] (bilateral symmetry)
DRUM_LEN = 320.0
DRUM_OD = 41.2
DRUM_ID = 36.0
SLEEVE_ID = DRUM_OD + PRESS
PLUG_INSERT = 10.0
PLUG_FLANGE_T = 3.0
PLUG_HUB_D = 14.0
PLUG_HUB_L = 4.0
BRG_OD = 9.0
BRG_ID = 4.0
BRG_W = 4.0

# ---- Bi-directional chevron (herringbone) flail sleeve ---------------------
# Two 160 mm printed TPU collars slide over the drum and meet at X = 0.
# SIGN CONVENTION for the helix angle: the angle of a blade crest seen from
# ABOVE (+Z, top of the drum), measured from +X, counter-clockwise positive.
#   left half  (-X): +30°    right half (+X): -30°   -> crests form a "V" at X = 0
# Rotation sense: +ω about +X (the contact line moves toward +Y, the rear
# side rises). With that sense both halves sweep grit INWARD toward X = 0.
CHEVRON_STARTS = 6
CHEVRON_HELIX_DEG = 30.0           # |β| at the crest radius
CHEVRON_HALF_L = DRUM_LEN / 2      # 160.0 — one collar per side
CHEVRON_ROOT_D = DRUM_OD           # 41.2 — collar bore seats on the drum
CHEVRON_HUB_D = 44.0               # collar hub wall 1.39 mm (4 perimeters @ 0.35)
CHEVRON_TIP_D = 48.4               # v5: rigid crest 1.1 mm clear of the glass (Ø50 was 0.3 mm: 8.7 % of
                                   # builds touched); the pile strip lofts to SLEEVE_FREE_D
CHEVRON_BLADE_W_ROOT = 3.2         # (v4 trapezoid blade; v5 blades are slotted heads, below)
CHEVRON_BLADE_W_TIP = 2.0
# v5 slide-in strips: each crest is a 6.6 mm head with a T-slot. The pile strip is microfiber bonded on a
# 4.8 x 0.8 mm flexible backing (pile-weatherstrip format); it slides in from the collar's outer end and
# pulls out the same way, so the strips change with the roller in place.
CHEVRON_HEAD_W = 6.6
STRIP_BACKING_W, STRIP_BACKING_T = 4.8, 0.8
SLOT_W = STRIP_BACKING_W + 0.2     # 5.0 cavity
SLOT_H = STRIP_BACKING_T + 0.2     # 1.0 cavity, sits on the hub
SLOT_OPEN_W = 2.6                  # pile comes out through this
SLOT_STOP = 3.0                    # closed end at the collar's centre end
CHEVRON_PHASE_DEG = 90.0           # blade 0 crest at the top (+Z) on the X = 0 plane
CHEVRON_LEAD = math.pi * CHEVRON_TIP_D / math.tan(math.radians(CHEVRON_HELIX_DEG))   # 272.1 mm
CHEVRON_TWIST_DEG = 360.0 * CHEVRON_HALF_L / CHEVRON_LEAD                          # 211.7° per half
# Synchronisation key: one tab + one pocket per collar, 180° apart, under blades 0 / 3
CHEVRON_KEY_L = 4.0
CHEVRON_KEY_W = 2.4
CHEVRON_KEY_R0 = 20.65             # tab inner face (0.05 clear of the drum OD)
CHEVRON_KEY_R1 = 21.5              # tab outer face (0.5 mm hub roof left over the pocket)

# ---- Stationary de-duster comb rake (rear upper quadrant, TPU 95A) ---------
# Teeth reach into the microfiber pile (r 24.2 .. 26.3) but stay clear of the
# rigid TPU crest (r 24.2): they comb the pile, never hit the blades.
COMB_TIP_R = CHEVRON_TIP_D / 2 + 1.1                 # 25.3: 1.1 clear of the crest, 1.0 into the pile
COMB_TOOTH_Y = (10.5, 15.5)        # tooth tips land at Z ≈ 48.6 .. 45.7 (rear up-stroke)
COMB_SPINE_Y = (8.5, 17.5)
COMB_SPINE_Z0 = 51.5               # spine underside; top face lands on the tray floor (TRAY_Z0)
COMB_TOOTH_T = 1.2
COMB_PITCH = 4.0
COMB_X_IN, COMB_X_OUT = 0.5, 158.0  # per half; 1 mm centre gap at the blower mouth plane

# 25GA-370 roller gearmotor (coaxial with right overhang)
GA25_D = 25.0
GA25_L = 54.0
GA25_BOSS_D = 7.0
GA25_BOSS_L = 2.0
GA25_SHAFT_D = 4.0
GA25_FACE_X = 207.0        # gearbox output face (behind 4 mm counterbored bulkhead)
GA25_SHAFT_TIP_X = ROD_X + 0.5
COUPLER_D = 12.0
COUPLER_X0 = 184.0
COUPLER_X1 = 202.5

# =============================================================================
# 4. AIR-KNIFE
# =============================================================================
SLIT_GAP = 0.65
SLIT_Y = 31.14
SLIT_Z = 12.0
JET_ANGLE = 35.0           # below horizontal, aimed back toward the roller (-Y)
JET_IMPACT_Y = SLIT_Y - SLIT_Z / math.tan(math.radians(JET_ANGLE))   # 14.00
SLIT_HALF_LEN = 125.0      # 250 mm slit -> cowl 253.2 mm fits a 256 mm bed
KNIFE_WALL = 1.6
PLENUM_GAP = 15.2
KNIFE_LAND = 3.0
KNIFE_CONV_END = 20.0
KNIFE_L = 36.0             # slit -> plenum back wall (along jet axis)
N_VANES = 4
BLOWER_W = 50.0
BLOWER_T = 15.0
BLOWER_MOUTH_W = 20.0
BLOWER_MOUTH_X = 0.0       # mouth centred on the panel centreline
BLOWER_BODY_X0 = -40.0     # scroll body extends to -X (counterbalance)

# =============================================================================
# 5. ARMORED TRAY + LID
# =============================================================================
TRAY_X = 118.0             # outer half-width
TRAY_Y0 = -52.0
TRAY_Y1 = 62.0
TRAY_WALL = 3.0
TRAY_FLOOR = 3.0
TRAY_Z0 = BEAM_TOP_Z       # floor bottom sits on the beam
TRAY_RIM_Z = 88.0          # wall top
TRAY_FLANGE_W = 8.0        # widened: carries the O-ring groove + lid screws
TRAY_FLANGE_T = 4.0
BULKHEAD_X0 = -25.0
BULKHEAD_X1 = -20.0
CLAMP_PAD_X = 60.0         # M5 pads at X = ±60, Y = BEAM_Y
CLAMP_PAD_D = 14.0
CLAMP_PAD_H = 8.0
# M5 clamp stack (v5.2): a plain DIN 125-A M5 washer (Ø10, sold everywhere) under an M5 x 12 SHCS, in a
# counterbore opened from Ø9.5 to Ø10.4 so the washer drops in. Without it the 12 mm screw reached 0.1 mm past
# the T-slot floor (bottomed out before it clamped). With it the tip stops 0.9 mm above the floor and still
# passes through the whole T-nut. 1 N·m + medium threadlocker: 3–4 N·m crushed the printed pad under the head.
CLAMP_WASHER_OD, CLAMP_WASHER_ID, CLAMP_WASHER_T = 10.0, 5.3, 1.0   # DIN 125-A M5 (published)
CLAMP_CB_D = 10.4          # counterbore (pad wall 1.8 mm = 4 perimeters)
CLAMP_SCREW_L = 12.0
CLAMP_TORQUE = "1 N·m + medium threadlocker"
LID_T = 3.0
# Tongue-and-groove seal (replaces flat sheet gasket): groove on the wall centreline
GROOVE_W = 2.4
GROOVE_D = 2.6
CORD_W, CORD_H = 2.3, 1.4    # Ø2.0 silicone cord, 30 % compressed
TONGUE_W = 1.6

BATT_L, BATT_W, BATT_H = 68.0, 56.0, 20.0
BATT_X0 = -113.0
BATT_Y0 = -22.0
# ARC carrier PCB v5 (hardware/pcb/kicad/arc_carrier.kicad_pcb), KiCad coordinates (y down).
# Placed rotated 90° (see carrier_pcb.py): tray X = PCB_OX - ky, tray Y = PCB_OY - kx.
# v4 = the v3 outline + 12 mm on +ky (toward the bulkhead). v5 = v4 + a tab on the low-ky edge (toward the
# tray's empty +X side) that carries the LoRaWAN radio; it stops 2.5 mm short of the right M5 clamp pad.
PCB_KX0, PCB_KY0, PCB_KX1, PCB_KY1 = 52.5, 78.0, 147.5, 134.0   # 95 x 56 main outline (v4)
PCB_TAB_K = (90.5, 55.5, 127.5, 78.0)                          # v5 radio tab, 37 x 22.5 (kx0, ky0, kx1, ky1)
PCB_T = 1.6
# 7x M3 x 8 into TPU isolators. MH1/MH3 as in v3; MH2/MH4 1.3 mm outward (head 1.0 mm clear of the DevKit
# sockets); MH5/MH6 hold the bottom plug row; MH7 holds the radio tab beside its U.FL.
PCB_HOLES_K = [(57.5, 83.0), (142.5, 81.7), (57.5, 117.0), (142.5, 118.3), (57.0, 130.0), (143.6, 129.6),
               (95.0, 61.5)]
PCB_HOLE_D = 3.4
# LoRaWAN radio (RAK3172) U.FL socket, KiCad (kx, ky), and the mated plug's top above the board top.
# The antenna pigtail starts here (the antenna task routes it to the outlet).
PCB_UFL_K = (102.2, 59.7)
PCB_UFL_TOP = 3.5
# Antenna (radio kit, v5.2): 868 MHz flexible-PCB antenna with a u.FL pigtail, stuck under the ASA lid over the
# radio tab (the lid and sun shield are plastic; the PA-CF tray is not RF-clear, so the antenna stays out of it).
# No hole in the enclosure. The 1.13 mm pigtail is a cable: not modelled, like every harness.
ANT_L, ANT_W, ANT_T = 79.0, 10.0, 0.3     # generic 868 MHz FPC antenna (ASSUMED: check the bought one)
ANT_X0, ANT_Y0 = 30.0, -3.0               # tray X/Y of its corner: centred over the U.FL in Y, clear of the lid ribs
MASS_ANTENNA = 1.0                        # FPC + 100 mm pigtail (ESTIMATE)
PCB_COOL_BAND_KY = (90.0, 110.0)  # under-side band between the DevKit socket pin rows (ky 87.3 / 112.7)
PCB_HOT_KX = 79.4                 # centroid of the three DRV8871s (U3/U4/U5), the main heat source
PCB_OX, PCB_OY = 131.0, 102.0     # board in tray X -3..53 (tab to 75.5), Y -46..50 (DevKit USB toward the front)
PCB_STANDOFF_H = 9.0       # v4: 1 mm lower so the JST wires can bend under the lid
BATT_CLEAT_H = 5.0         # integral battery locating cleats
BATT_CLR = 0.3             # cleat-to-pack clearance
RETAINER_X = -79.0         # battery hold-down bar centreline
RETAINER_W = 16.0
RETAINER_T = 3.0
RETAINER_BOSS_Y = (-26.5, 38.5)
RETAINER_BOSS_TOP = 66.0
GLAND_FLOOR_XY = (-35.0, 48.0)     # blower harness gland (clear of bulkhead)
GLAND_WALL_Z = 72.0
GLAND_WALL_Y = {"L": 45.0, "R": 0.0}      # v4: left gland behind the battery (it sat 1 mm from the pack)
GLAND_WALL_D = {"L": 8.0, "R": 10.0}      # wall hole; right one carries two motor cables
# PCB v4: each drive cable is 6 x 24 AWG (motor + encoder, Ø3.9 bundle). Left: J2 (Ø3.9 + 0.4 push);
# right: J3 + the roller's 2 x 22 AWG (Ø3.9 + Ø2.6 + 0.4).
GLAND_WALL_BORE = {"L": 4.6, "R": 7.2}
# End-stop switches ride on the LEFT rail wipers. Their two 2-wire leads get their own left-wall gland.
GLAND_STOP_Y, GLAND_STOP_Z = -36.0, 72.0
GLAND_STOP_D, GLAND_STOP_BORE = 8.0, 5.0    # 2 x (2 x 24 AWG, Ø2.28) + 0.4

# ---- End-stop micro-switches (roller lever, KW10 subminiature), on the left rail wipers --------------
# The end-stop is a Daier KW10-CZ4P075 (Robu; Evelta sells the same code as its 'Mini' 12.8 mm switch). PUBLISHED from the KW10
# maker sheets (KLS7-KW10, Toptek KW10): read 4 Dec 2026
SW_L, SW_H, SW_T = 12.8, 6.5, 5.8          # PUBLISHED body: along X, along Y (lever edge outward), along Z
SW_HOLE_D, SW_HOLE_PITCH, SW_HOLE_FROM_TERM = 2.0, 6.5, 1.5   # PUBLISHED (Ø2.0 holes 6.5 apart, axis 1.5 from terminal face)
SW_TERM_L = 3.6            # PUBLISHED solder terminals out of the back edge
SW_TERM_PITCH = 5.08       # PUBLISHED (3 terminals)
SW_FP = 11.5               # PUBLISHED max (KW10 roller: FP 16.5 max from the hole axis, which is 5.0 in from the lever edge)
SW_OT = 3.5                # PUBLISHED nominal (OP 13 +-1.5 from the hole axis: FP - OP)
SW_ROLLER_D, SW_ROLLER_W = 4.8, 2.8        # PUBLISHED
SW_GAP = 4.5               # body back edge -> wiper face (terminals + wires)
SW_SHELF_T = 4.0
# Each switch hangs on 2 x M2 x 14 SHCS from below (head under the switch), through Ø2.4 holes in the shelf, into an
# M2 nut on top of the shelf (thread-forming M2 into a printed shelf strips too easily).
SW_SHELF_HOLE_D = 2.4
SW_SCREW_L = 14.0          # switch 5.8 + shelf 4.0 + nut 1.6 = 11.4, 2.6 mm past the nut (M2 is a snug fit in the Ø2.0 holes)
SW_NUT_AF, SW_NUT_T = 4.0, 1.6   # M2 hex nut ISO 4032
SW_Z1 = -3.2               # switch top face (under the shelf)
SW_DX = 1.4                # switch + shelf sit 1.4 mm outboard of the rail centre: 2 mm clear of the glass edge

# ---- Desert hardening ------------------------------------------------------
SHIELD_GAP = 10.0          # ventilated air gap between lid and sun shield
SHIELD_T = 2.5
SHIELD_W, SHIELD_D = 254.0, 140.0   # fits the 256 mm bed; overhangs the lid
VENT_POS = (-60.0, 74.0)   # ePTFE M12 breather, battery-bay FRONT wall (X, Z)
VENT_THREAD_D = 12.0
# Charge port: IP67 panel-mount 5.5x2.1 DC jack, battery-bay front wall, plug from the front (-Y).
# Charged off-board with a 12.6 V 3S Li-ion adapter; wired straight to the pack (BMS P-/B+), not the PCB.
JACK_POS = (-95.0, 72.0)   # (X, Z) on the front wall
JACK_HOLE_D = 11.0         # panel hole for the DC-099 jacks sold in India (shop listing; measure yours)
JACK_THREAD_D = 10.8       # threaded body (ASSUMED for an 11 mm hole)
JACK_FLANGE_D = 14.0       # outer flange + O-ring seat (ASSUMED)
JACK_NUT_AF, JACK_NUT_T = 14.0, 2.5   # panel nut (ASSUMED)
JACK_CAP_L = 10.0          # flange + tethered rubber cap, outside the wall (ASSUMED)
JACK_BODY_L = 20.0         # thread + solder lugs behind the wall face (ASSUMED)
# v5: captive M3 nuts in hex pockets inside the rear wall (two of the four loose nuts had no spanner room)
HS_NUT_POCKET_D = 2.5      # pocket depth (nut 2.4)
HS_NUT_BOSS_D = 10.0
HS_X0, HS_X1 = 12.0, 84.0           # rear-wall heatsink (Al 6063), base on wall
HS_Z0, HS_Z1 = 56.0, 82.0          # base reaches down past the low bar window so the gasket frames it
HS_BASE_T, HS_FIN_H, HS_FIN_T, HS_FIN_PITCH = 3.0, 16.0, 1.2, 7.5
HS_N_FINS = int((HS_X1 - HS_X0 - 15.5) / HS_FIN_PITCH) + 1
HS_DROP = 1.6              # heatsink bolt holes slotted by this much (fit-up adjustment)
THERMAL_PAD_T = 1.0        # COMPRESSED thickness; buy 1.5 mm free (33 % squeeze absorbs ±0.4 mm stack)
# Under-board thermal bridge: 1 mm pad on the carrier's bottom GND plane (DRV8871 + MP1584 thermal
# vias) along the pin-free band, Al bar under it, out through a low rear-wall window to the heatsink.
BAR_X0 = PCB_OX - PCB_COOL_BAND_KY[1]              # 21.0
BAR_X1 = PCB_OX - PCB_COOL_BAND_KY[0]              # 41.0
BAR_T = 6.5                # v4: follows the 1 mm lower board; keeps 1.5 mm air over the floor
BAR_Z1 = TRAY_Z0 + TRAY_FLOOR + PCB_STANDOFF_H - THERMAL_PAD_T   # 67.0 (pad on top, board above)
BAR_Z0 = BAR_Z1 - BAR_T                            # 59.5 (1.5 mm air over the floor)
HS_WINDOW = (BAR_X0 - 0.5, BAR_X1 + 0.5, BAR_Z0 - 0.5, BAR_Z1 + 0.5)
# Rail wipers (nylon brush packs ahead of / behind the top wheels)
WIPER_Y_IN, WIPER_Y_OUT = 69.0, 76.0
WIPER_ARM_Y_IN = 63.0      # |Y| of the arm's inner edge: slides past the top wheel (|Y| <= 62.6) when taken off
# C1: every wiper body has its OWN M3, from outside the plate through an ear just past the N20 pod
WIPER_FIX_Y = 73.0         # |Y| of that screw, on the wheel-axle height (head clears the Ø27 pod by 1.6)
WIPER_EAR_R = 4.0          # radius of the endplate ear round it
WIPER_SCREW_L = 8.0
N20_TIP_CLR_D = 3.4        # blind hole in the wiper over the front cap screw's tip: no thread, no grip
N20_TIP_CLR_L = 3.0
# C2: each brush pack is held by one M3 from above, through the switch shelf and holder into the pack's back
BRUSH_SCREW_X = 157.3      # |X|: middle of the 13.4 mm brush socket
BRUSH_SCREW_Y = 72.5       # |Y|: middle of the socket
BRUSH_SCREW_L = 12.0       # 2.2 mm of thread-forming into the pack (ASSUMED: pilot-drill the strip's back)

# ---- Desert design environment (first-order thermal model inputs) ---------
T_AMB_MAX = 50.0           # °C, shade air, peak summer (Thar / Gulf)
T_GLASS_MAX = 75.0         # °C, module glass in full sun
SOLAR_W_M2 = 1100.0        # W/m², peak global irradiance
H_CONV = 8.0               # W/m²K, light breeze (conservative)
SIGMA = 5.670e-8
P_ELEC_W = 3.0             # ESP32 + 3x DRV8871 + buck losses (duty-averaged; ~1.6 W estimated for board v4)
T_BATT_MAX = 60.0          # Li-ion discharge limit (charge only < 45 °C, docked/night)
T_ELEC_MAX = 85.0          # industrial-grade component rating
T_AMB_LAB = 35.0           # °C, indoor lab air (base tier: no sun, bench surface at air temperature)
ALPHA_SMOKED_PC, ALPHA_WHITE_ASA = 0.90, 0.30
EPS_PLASTIC, EPS_ALU_TAPE = 0.90, 0.05

# =============================================================================
# 6. MATERIALS  (g / mm^3).  Printed parts use EFFECTIVE density
#    (material density x fill factor for 4 perimeters + 40 % gyroid).
# =============================================================================
RHO_AL6063 = 2.70e-3
RHO_STEEL = 7.85e-3
RHO_SS303 = 7.95e-3         # stainless 303/304 bar (machined eccentric axle)
RHO_AL6061 = 2.71e-3        # 6061-T6 bar (machined hub + coupler)
RHO_UPVC = 1.40e-3
RHO_DELRIN = 1.41e-3
RHO_PACF = 1.20e-3 * 0.80
RHO_PETG = 1.27e-3 * 0.80
RHO_PC = 1.20e-3           # smoked polycarbonate (solid sheet)
RHO_EPDM = 1.10e-3 * 0.5   # closed-cell EPDM sponge gasket
RHO_TPU = 1.21e-3
RHO_MICROFIBER = 0.38e-3   # plush pile (bulk, incl. air)
RHO_BRASS = 8.50e-3
RHO_ASA = 1.07e-3 * 0.80   # UV-stable, HDT ~95 °C (replaces PETG, HDT ~70 °C)
RHO_SILICONE = 1.15e-3
RHO_BRISTLE = 0.45e-3      # nylon 6.12 brush pack (bulk)
RHO_THERMAL_PAD = 3.10e-3

# Density -> (material, process) for BOM + manufacturability gates
MATERIALS = {
    RHO_PACF: ("PA-CF (nylon + carbon fibre)", "FDM"),
    RHO_PETG: ("PETG", "FDM"),
    RHO_TPU: ("TPU 95A", "FDM"),
    RHO_PC: ("Smoked polycarbonate 3 mm", "CNC/laser sheet"),
    RHO_EPDM: ("EPDM closed-cell sponge 1 mm", "Die-cut"),
    RHO_AL6063: ("Aluminium 6063-T5", "COTS / machined"),
    RHO_STEEL: ("Steel (A2 / 12.9)", "COTS"),
    RHO_SS303: ("Stainless steel 303 / 304 bar", "COTS / machined"),
    RHO_AL6061: ("Aluminium 6061-T6 bar", "COTS / machined"),
    RHO_UPVC: ("UPVC", "COTS / turned"),
    RHO_MICROFIBER: ("Microfiber plush", "COTS"),
    RHO_BRASS: ("Brass", "COTS"),
    RHO_ASA: ("ASA, UV-stabilised (white)", "FDM"),
    RHO_SILICONE: ("Silicone cord Ø2, 60 Shore A", "COTS"),
    RHO_BRISTLE: ("Nylon 6.12 brush pack", "COTS"),
    RHO_THERMAL_PAD: ("Thermal pad 6 W/mK, 1.5 mm free -> 1.0 mm installed", "COTS"),
}
assert len({k for k in MATERIALS}) == len(MATERIALS), "material densities must be unique keys"

# Filament / sheet cost (INR per gram, budgetary Nov-2026 Indian retail, ±30 %)
COST_PER_G = {"FDM": {RHO_PACF: 4.0, RHO_ASA: 1.6, RHO_TPU: 2.2, RHO_PETG: 1.4},
              "CNC/laser sheet": {RHO_PC: 1.5}, "Die-cut": {RHO_EPDM: 2.0}}
# COTS unit costs by BOM family (INR, budgetary ±30 %)
COST_COTS = {
    "battery_3S1P": 1200, "ga25_motor": 650, "n20_motor": 550, "blower_5015_housing": 260,
    "blower_5015_impeller": 0, "pcb_ARC_carrier_v5": 1850, "crossbeam_2020": 260, "axle_rod_EN31": 180,
    "drum_UPVC": 120, "vwheel_body": 90, "brg_MR105_2RS": 45, "brg684_2RS": 55,
    "brg688_2RS": 70, "oil_seal_8x12x3": 40, "eptfe_vent_M12": 220, "heatsink_Al": 160,
    "thermal_pad": 150, "silicone_cord": 60, "wiper_bristles": 40, "filter_media": 20,
    "hanger_insert_M3": 4, "tnut_M5": 10, "dowel_2x12": 3, "ga25_coupler": 90, "n20_drive_hub": 120,
    "end_plug": 60, "eccentric": 250, "spacer_rear": 15, "endstop_switch": 40, "thermal_bridge_Al": 150, "bristles": 40,
    "vent_nut": 0, "lora_radio": 900, "lora_antenna": 250, "n20_port_plug": 5, "ga25_port_plug": 5, "dc_jack": 90, "jack_nut": 0, "ecc_locknut": 5,
    "ecc_washer": 2,
}
# Carrier board: COST_COTS above is a volume (batch) price. One board for the first robot is a one-off
# JLCPCB assembled order: about ₹12,000–14,000 with 1–2 weeks lead (ESTIMATE). The BOM shows both.
PCB_ONE_OFF_INR = (12000, 14000)

# Non-geometric consumables (one lot per robot)
CONSUMABLES = [
    ("Aluminium foil tape 50 mm (shield underside, tray belly, 25GA sleeve wrap)", 80),
    ("Conformal coating (acrylic) for ARC-MB v1.1", 250),
    ("Medium-strength threadlocker + thread sealant (floor/through screws)", 60),
    ("Silicone grease for the lid cord", 30),
    ("Microfiber pile strips on a 4.8 x 0.8 mm flexible backing, 12 x 185 mm (slide into the crest slots)", 180),
    ("End-stop blocks for the left rail ends, 2 (printed, exports/tooling, + M5 T-nuts)", 60),
    ("Set screws, cup point, stainless (not modelled): M2.5 x 3 x4 (drive hubs, roller coupler), M3 x 4 x2 (drum end plugs)", 30),
]
COST_FASTENER = 4          # any M2.5–M5 screw / nut / washer (INR)


# COTS fixed masses (g) — datasheet / weighed values override geometry
MASS_N20 = 15.0            # with the Hall encoder (BJ-N20 encoder motor spec: 15 g)
MASS_ENDSTOP = 2.0
MASS_25GA = 98.0
MASS_BLOWER = 24.0
MASS_BATTERY = 155.0
MASS_RADIO = 3.0           # RAK3172 module, 15.5 x 15 mm (ESTIMATE: no published weight)
MASS_PCB = 47.0 - MASS_RADIO   # board v5: LDO and the 37 x 22.5 radio tab (v4: 42); the module is its own part
MASS_VWHEEL = 4.5
MASS_BRG = 1.1
MASS_BRG688 = 3.6
MASS_MR105 = 1.0
MASS_DC_JACK = 6.0

BRG688_OD, BRG688_ID, BRG688_W = 16.0, 8.0, 5.0       # 688-2RS (drive-hub support)
MR105_OD, MR105_ID, MR105_W = 10.0, 5.0, 4.0          # inside every V-wheel (2RS)
SEAL_OD, SEAL_ID, SEAL_W = 12.0, 8.0, 3.0             # TC 8x12x3 NBR lip seal
HUB_JOURNAL_D = 7.992                                 # Ø8 h6
HUB_RECESS = 0.2           # drive hub's inner end stops this far inside the wheel's inner face (no collar)
PIN_DRIVE_X = (WHEEL_X_IN + HUB_RECESS + WHEEL_X_OUT) / 2   # 158.7: Ø2 dowel mid-way along the press section

# =============================================================================
# 6b. MANUFACTURING
# =============================================================================
PRINT_BED = (256.0, 256.0, 256.0)   # Bambu X1/P1 class build volume (mm)

# =============================================================================
# 7. AUDIT TARGETS
# =============================================================================
MASS_BUDGET_G = 1750.0
COG_RADIUS_MAX = 15.0
COG_REF_XY = (0.0, 0.0)    # centroid of the 6-wheel support polygon

# =============================================================================
# 8. PROTO TIER (kits.PROTO_REPLACEMENTS, proto_tier.py)
#    The first robot, built from bought (COTS) modules and plain PETG prints. Every COTS size below is labelled:
#    PUBLISHED = from a datasheet or the shop listing; ASSUMED = typical part, measure the one you bought.
# =============================================================================
# Simple PETG box: open top, flat cover, no gasket groove, heatsink window, captive nuts or glands.
# Off-centre toward -X (X -150..+90): the battery sits at the far left to balance the 25GA on the right.
PROTO_BOX_X0, PROTO_BOX_X1 = -150.0, 90.0
PROTO_BOX_Y0, PROTO_BOX_Y1 = -52.0, 50.0
PROTO_WALL = 2.4           # 6 perimeters at 0.4
PROTO_FLOOR = TRAY_FLOOR   # 3.0: the core M5 clamp stack (washer + M5 x 12) seats exactly as in the tray
PROTO_RIM_Z = 86.0         # wall top: 28 mm inside, above the ESP32 stack and the cells
PROTO_COVER_T = 2.4
PROTO_CORNER_R = 6.0
PROTO_COVER_BOSS_D = 8.0   # M3 thread-forming bosses for the cover screws
# 18650 holder (owned, Phase 1), cells along X, side by side in Y
PROTO_HOLDER_L, PROTO_HOLDER_W, PROTO_HOLDER_H = 93.0, 43.0, 22.0   # MEASURED (owned holder, 4 Dec)
PROTO_HOLDER_BASE_T = 1.2  # ASSUMED
PROTO_CELL_D, PROTO_CELL_L = 18.0, 65.0    # MEASURED (owned cells, 4 Dec)
PROTO_CELL_PITCH = 20.0    # ASSUMED (holder cell spacing)
PROTO_BATT_X0, PROTO_BATT_Y0 = -146.0, -6.0  # holder corner (box frame): far left; Y top edge clear of the mid cover boss
MASS_18650 = 46.0          # PUBLISHED (typical 2,000–2,600 mAh cell, 45–48 g)
MASS_2S_HOLDER = 14.0      # ASSUMED (holder with leads)
PROTO_STRAP_W, PROTO_STRAP_T = 12.0, 3.0   # printed bar over the cells, two M3 screws into floor bosses
# Perfboard carrying the bought modules (soldered on headers), on 4 printed bosses
PROTO_PERF_L, PROTO_PERF_W, PROTO_PERF_T = 90.0, 70.0, 1.6   # cut from the 9 x 15 cm board bought (PUBLISHED 90 x 150 x 1.6)
PROTO_PERF_X0, PROTO_PERF_Y0 = -48.0, -24.0   # starts past the 93 mm holder's end cleat
PROTO_PERF_HOLE_IN = 2.5   # ASSUMED: corner holes Ø3, 2.5 mm in from each edge (drill them if missing)
PROTO_STANDOFF_H = 6.0     # printed bosses in the box floor: room for the solder side
# ESP32 dev board (owned: NodeMCU ESP32-WROOM-32D, 38 pins) on 2 rows of female headers
PROTO_ESP32_L, PROTO_ESP32_W, PROTO_ESP32_T = 55.0, 31.0, 1.6   # PUBLISHED length / ASSUMED width: 28 mm rows need a
                                                                 # ~31 mm board (wide 38-pin variant): measure it
PROTO_ESP32_ROWS = 27.94   # MEASURED 28.0 (4 Dec) = 11 x 2.54 on the perfboard grid
PROTO_WROOM = (18.0, 25.5, 3.1)     # PUBLISHED (ESP32-WROOM-32D module incl. can)
PROTO_SOCKET_H = 8.5       # PUBLISHED (2.54 mm female header)
MASS_ESP32_DEVKIT = 10.0   # ASSUMED
# DRV8833 2-channel modules (one for both N20s, one for the 25GA with both channels paralleled), plugged into
# female headers on the perfboard
PROTO_DRV_L, PROTO_DRV_W = 18.0, 16.0   # PUBLISHED width 18 (Zbotic) / ASSUMED length 16
PROTO_DRV_H = 8.0          # PUBLISHED (Zbotic 'height 8', parts included, no pins)
MASS_DRV8833 = 2.0         # ASSUMED
PROTO_INA_L, PROTO_INA_W, PROTO_INA_H = 25.0, 22.0, 10.0  # PUBLISHED 25 x 22 (generic INA219) / ASSUMED height (terminal)
MASS_INA219 = 3.0          # ASSUMED
PROTO_BUCK_L, PROTO_BUCK_W, PROTO_BUCK_H = 17.3, 11.2, 3.8  # PUBLISHED (Mini360 drawing 17.27 x 11.18; pads 15.24 x 9.14
                                                            # apart; height from listings)
MASS_BUCK = 2.0            # ASSUMED
PROTO_MOD_HDR_H = 2.5      # male-header plastic under the INA219 and the buck (soldered to the perfboard)
# Power switch: DPST rocker, snap-in, in the box's front wall (main battery switch, after the fuse)
PROTO_SWITCH_CUT = (19.2, 13.0)      # PUBLISHED (KCD1 4-pin DPST: CALON KCD1-104 19.2 x 13.0, Finglai KCD1-201 19 x 13)
PROTO_SWITCH_BEZEL = (21.0, 15.0, 2.0)   # PUBLISHED (CALON drawing; outside the wall)
PROTO_SWITCH_DEPTH = 24.6            # PUBLISHED (body 16.2 + terminals 8.4 behind the wall, before spade connectors)
PROTO_SWITCH_PANEL_T = 1.5           # PUBLISHED max panel for the snap clips: the wall is thinned to this round the hole
PROTO_SWITCH_POCKET = 3.0            # design choice: the thinned area reaches 3 mm past the cut-out on each side
PROTO_SWITCH_XZ = (40.0, 72.0)
MASS_SWITCH = 5.0          # ASSUMED
# Charge socket: panel-mount DC socket for the 2S charger's 5.5 x 2.5 plug, front wall, left of the rocker (above the
# cells' end, clear of the cover screws). Same DC-099 size as the product's jack (JACK_*: hole Ø11, nut 14 AF): ASSUMED,
# measure the socket you buy before the box is printed. Wired after the fuse, before the switch (PROTO_WIRING.md).
PROTO_JACK_XZ = (-95.0, 72.0)
PROTO_JACK_FLANGE_D, PROTO_JACK_FLANGE_T = 12.5, 2.0   # PUBLISHED (DC-099 / MX-2248A drawing, LCSC)
PROTO_JACK_BODY_L = 24.1   # PUBLISHED: 16.4 front face to body back, less the 2.0 flange, + 9.7 solder lugs
PROTO_JACK_MAX_PANEL = 4.5 # PUBLISHED (M11 5.5 x 2.5 panel jacks, look-alike): the 2.4 wall fits
MASS_PROTO_JACK = 6.0      # ASSUMED (with nut)
# Owned 25GA (12 V, 220 rpm): gearbox 21, body 51.8 (ASSUMED from the ratio: measure). Shorter than the modelled
# 54 mm motor, so it fits the same housing (the cap chamber gains 2.2 mm). Not re-modelled. About 130–140 rpm on 2S.
PROTO_GA25_L = 51.8        # PUBLISHED: 220 rpm is the rated speed of the ~21:1 box, gearbox 19-21 (TT/JGA tables)
# Roller: plain uPVC pipe cut square, printed PETG plugs, the product's TPU chevron collars bored to the pipe
PROTO_PIPE_OD, PROTO_PIPE_ID = 40.0, 36.0  # PUBLISHED (IS 4985 40 mm: OD 40.0-40.3; class 4 '8 kgf' wall 1.8-2.2
                                           # gives a bore of 35.9-36.4; class 3 is thinner and the plugs go loose)
# 10 Dec 2026: the collars are back (they replace the 3 Dec foam wrap). The product's slide-in pile strips are not
# bought: strips of a household microfibre cloth are stuck on the crest tops (Ø48.4) with double-sided tape, so the
# pile has to stand this much proud of the crest to loft to SLEEVE_FREE_D and reach the glass.
PROTO_STRIP_PILE = (SLEEVE_FREE_D - CHEVRON_TIP_D) / 2   # 2.1: pick a plush cloth (800 GSM car cloth: about 3-5 mm)
PROTO_STRIP_W = 8.0        # design choice: strip width on the 6.6 mm crest head (a little overhang each side)
PROTO_STRIP_L = 185.0      # the crest's helix length per collar (product strip length, 12 x 185)
# Bottom wheel on the owned V-wheel kit, no eccentric axle: M5 screw in a vertical slot of the printed endplate.
PROTO_BOT_SLOT_W = 5.3     # PUBLISHED (M5 clearance hole, medium series)
PROTO_BOT_SLOT_TRAVEL = 3.0  # design choice (a few tenths of rail tolerance plus wear-in): screw centre travel in Z
PROTO_BOT_SLOT_ABOVE = 1.0   # design choice: the nominal wheel axis (WHEEL_BOT_Z) sits this far below the slot's top
                             # end, so the wheel can be pushed UP against the rail (2.0 mm of travel is left downward)
# Adjuster (10 Dec 2026, from the first build: the nut alone did not hold the screw up, the wheel dropped off the rail;
# we packed two headless screws under it). An M3 grub screw turned up from the plate's bottom edge pushes the
# M5 screw to the top of the slot and holds it there.
PROTO_BOT_ADJ_D = 2.5     # PUBLISHED (M3 tap drill): the M3 grub cuts its own thread in the PETG
PROTO_BOT_ADJ_GRUB = (3, 8)   # design choice: M3 x 8 grub (cup point). Hole is 4.35 long (plate edge to slot floor); an 8 mm grub reaches the screw at the nominal axis with 1.5 mm to spare
PROTO_BOT_BOLT_L = 25.0    # PUBLISHED (the owned kit's M5 x 25 screw, button head as the rear wheel's)
PROTO_NUT_AF, PROTO_NUT_T = 8.0, 5.0   # PUBLISHED (M5 nyloc ISO 10511 / DIN 985: 8 mm across flats, about 5 mm high)
# Roller coupler printed in PETG (the machined one is ARC-M-06): M3 x 4 brass heat-set insert per grub
PROTO_INSERT_D = 4.4       # ASSUMED hole for the Robu M3 x 4 insert (PUBLISHED OD 4.8): about OD - 0.4; printed holes
                           # come out slightly under, so the knurl still bites (web research 4 Dec)
PROTO_INSERT_L = 4.0       # PUBLISHED (M3 x 4 mm heat-set insert, Robu): pocket floor 0.1 above the rod bore (3.8 deep), insert sits flush
# Rod: bought Ø4 x 400 mm EN31 steel rod used uncut . Right end stays at ROD_X (25GA shaft tip); the extra 10 mm comes out left.
PROTO_ROD_LEN = 400.0      # PUBLISHED (INVENTO EN31 4 mm x 400 mm smooth rod, Amazon.in)
PROTO_ROD_X_LEFT = PROTO_ROD_LEN - ROD_X   # 205.0: rod spans X in [-205, +195]
# One-piece printed drive wheel (replaces the Delrin wheel + Al hub + Ø2 dowel; no drilling, no insert, no grub).
# Its D-bore copies the N20 shaft exactly: Ø N20_SHAFT_D with the flat at N20_SHAFT_FLAT_Z, N20_SHAFT_L deep.
PROTO_DWHEEL_BORE_FIT = 0.0   # design choice: printed D-holes come out slightly small; push on, or open with a 3 mm drill by hand
PROTO_HOLE_CHAMFER = 0.5      # design choice: 45 degree chamfer on every proto box cable hole (the TPU grommet sits over it)
# Rail-end stop blocks (left rail, print 2 in PETG; tooling.proto_rail_stop). Rigid PETG, so the give that the
# product's TPU flag has comes from a soft pad (any 3-5 mm foam or rubber scrap) taped on a stiff PETG flag.
PROTO_STOP_SCREW_L = 8.0      # PUBLISHED (owned M5 x 8 button head, ISO 7380)
PROTO_STOP_HEAD_D = 9.5       # PUBLISHED (ISO 7380 M5 head diameter)
PROTO_STOP_TIP = BEAM_SLOT_DEPTH - 0.6   # 5.3: screw tip below the rail face, 0.6 clear of the slot floor;
                              # 2.0 mm of thread in the drop-in T-nut (it sits under the lip, 3.26 deep)
PROTO_STOP_FLAG_T = 3.0       # design choice: stiff flag (PETG cannot bend a few mm at 10 mm tall without cracking)
PROTO_STOP_FOAM_T = 4.0       # PUBLISHED (EVA sheet): pad on the flag face, about 2-3 mm of give
PROTO_STOP_L = 26.0           # design choice: block length along the rail

# ---- Easter eggs -------------------------------------------------------------
# Hidden debossed marks (design choice). Each is cut 0.3 mm deep, clear of every hole, boss, lip and mating face,
# with at least EGG_MIN_WALL of wall left behind it. Text uses the CAD library's default font.
EGG_DEPTH = 0.3               # design choice: deep enough to show in a 0.2 mm layer print, shallow enough to stay hidden
EGG_MIN_WALL = 1.2            # design choice: wall left behind every cut
EGG_FONT = 4.5                # design choice: font size; capitals come out about 3.2 mm tall (>= 3 mm)
# 1. Birth certificate, underside of the proto cover (reads right way round with the cover flipped over)
EGG_COVER_TEXT = "ARC #001 · THANE · DEC 2026"
EGG_COVER_XY = (-20.0, 0.0)   # centre; the lip ring is 3.9 mm inside the walls, cover bosses at the corners and x=-63.5
# 2. Home coordinates, inside floor of the proto box (Bhadla solar park, Rajasthan)
EGG_BOX_TEXT = "27.54N 71.92E"
EGG_BOX_XY = (-106.0, -33.0)  # centre: in front of the 2S holder cleat (y -7.8), behind the cover bosses (y -42.6),
                              # left of the left clamp pad (x -67), clear of the strap boss (y >= -14.5)
# 3. Camel, inner face of the bogie end plate (right-hand plate coordinates; the left plate is its mirror)
EGG_CAMEL_L = 12.0            # design choice: nose-to-tail length
EGG_CAMEL_YZ = (38.0, 8.0)    # centre: 3 mm clear of the Ø12 lightening hole at (24, 0), 8 mm clear of the 688 seat
