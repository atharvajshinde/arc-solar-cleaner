"""
ARC — First-order desert thermal model
=================================================
Lumped steady-state energy balance of the sealed avionics/battery enclosure
at peak desert conditions (50 °C air, 75 °C glass, 1100 W/m² sun), used to
choose between enclosure configurations. Plus a lumped transient for the
sealed 25GA roller motor over one cleaning pass.

This is a DESIGN-SELECTION model (±5–10 K), not a CFD substitute. Every
assumption is a named constant in datums.py. Validate on hardware with two
NTCs (battery face, DRV8871 pad) during a noon soak test.

Enclosure node T_e (air + walls + battery, lumped):
    Q_sun_lid + Q_shield_rad + Q_glass_rad + Q_int_box
        = h · A_conv · (T_e − T_amb) + Q_heatsink_path
"""

from __future__ import annotations

from dataclasses import dataclass

from . import datums as D

# Geometry (m²) derived from the datum sheet
A_LID = (2 * D.TRAY_X + 2 * D.TRAY_FLANGE_W) * (D.TRAY_Y1 - D.TRAY_Y0 + 2 * D.TRAY_FLANGE_W) * 1e-6
A_FLOOR = (2 * D.TRAY_X) * (D.TRAY_Y1 - D.TRAY_Y0) * 1e-6
A_WALLS = 2 * (2 * D.TRAY_X + D.TRAY_Y1 - D.TRAY_Y0) * (D.TRAY_RIM_Z - D.TRAY_Z0) * 1e-6
A_SHIELD = D.SHIELD_W * D.SHIELD_D * 1e-6
_N_FINS = D.HS_N_FINS
A_FINS = (_N_FINS * 2 * D.HS_FIN_H * (D.HS_Z1 - D.HS_Z0) + (D.HS_X1 - D.HS_X0) * (D.HS_Z1 - D.HS_Z0)) * 1e-6
FIN_EFF = 0.85
P_DRIVER_W = 2.0           # share of P_ELEC dissipated in the DRV8871 + buck hot zone
THETA_LOCAL_K_W = 20.0     # hot zone -> box air with no heatsink (PCB copper spreading)
# Under-board path, from the geometry: 1 mm 6 W/mK pad over the DRV8871 via field (the main
# source; ~20 x 20 mm of GND plane under U3/U4) + Al bar from that zone to the heatsink face.
K_PAD, K_AL = 6.0, 200.0
_A_HOT = (D.BAR_X1 - D.BAR_X0) * 20.0 * 1e-6
_L_BAR = ((D.TRAY_Y1 + 1.0) - (D.PCB_OY - D.PCB_HOT_KX)) * 1e-3
_A_BAR = (D.BAR_X1 - D.BAR_X0) * D.BAR_T * 1e-6
R_PAD_BAR_K_W = D.THERMAL_PAD_T * 1e-3 / (K_PAD * _A_HOT) + _L_BAR / (K_AL * _A_BAR)


def _k(t):
    return t + 273.15


@dataclass
class Config:
    name: str
    alpha_lid: float
    shield: bool
    shield_under_eps: float     # emissivity of the shield underside (foil = 0.05)
    floor_eps: float            # emissivity of the tray belly facing the glass
    heatsink: bool


@dataclass(frozen=True)
class Env:
    t_amb: float               # °C air
    t_glass: float             # °C surface under the belly
    solar: float               # W/m²


DESERT = Env(D.T_AMB_MAX, D.T_GLASS_MAX, D.SOLAR_W_M2)
LAB = Env(D.T_AMB_LAB, D.T_AMB_LAB, 0.0)          # base tier: indoors, no sun
# The base robot: white lid, no sun shield, no heatsink, bare plastic belly
LAB_CONFIG = Config("lab: white lid, no shield, no heatsink", D.ALPHA_WHITE_ASA, False, 0.9, D.EPS_PLASTIC, False)


CONFIGS = [
    Config("v2 baseline: smoked PC lid", D.ALPHA_SMOKED_PC, False, 0.9, D.EPS_PLASTIC, False),
    Config("white ASA lid", D.ALPHA_WHITE_ASA, False, 0.9, D.EPS_PLASTIC, False),
    Config("white lid + sun shield", D.ALPHA_WHITE_ASA, True, D.EPS_PLASTIC, D.EPS_PLASTIC, False),
    Config("v3: shield(foil) + heatsink + foil belly", D.ALPHA_WHITE_ASA, True, D.EPS_ALU_TAPE, D.EPS_ALU_TAPE, True),
]


def _eps_pair(e1, e2):
    return 1.0 / (1.0 / e1 + 1.0 / e2 - 1.0)


def solve(cfg: Config, env: Env = DESERT) -> dict:
    ta, tg, G, h = env.t_amb, env.t_glass, env.solar, D.H_CONV
    # Shield equilibrium: absorbs on top, convects on both faces (through-ventilated gap)
    t_sh = ta + D.ALPHA_WHITE_ASA * G / (2 * h) if cfg.shield else None
    q_int_box = D.P_ELEC_W - (0.8 * P_DRIVER_W if cfg.heatsink else 0.0)
    a_conv = A_LID + A_WALLS + 0.5 * A_FLOOR

    def residual(te):
        q_in = q_int_box
        q_in += 0.0 if cfg.shield else cfg.alpha_lid * G * A_LID
        if cfg.shield:
            q_in += D.SIGMA * _eps_pair(cfg.shield_under_eps, D.EPS_PLASTIC) * A_LID * (_k(t_sh) ** 4 - _k(te) ** 4)
        q_in += D.SIGMA * _eps_pair(cfg.floor_eps, 0.9) * A_FLOOR * (_k(tg) ** 4 - _k(te) ** 4)
        return q_in - h * a_conv * (te - ta)

    lo, hi = ta - 20, ta + 150
    for _ in range(100):
        mid = 0.5 * (lo + hi)
        if residual(mid) > 0:
            lo = mid
        else:
            hi = mid
    te = 0.5 * (lo + hi)
    if cfg.heatsink:
        r_hs = 1.0 / (h * A_FINS * FIN_EFF)
        t_hot = ta + 0.8 * P_DRIVER_W * (r_hs + R_PAD_BAR_K_W)
        t_hot = max(t_hot, te + 0.2 * P_DRIVER_W * THETA_LOCAL_K_W)
    else:
        t_hot = te + P_DRIVER_W * THETA_LOCAL_K_W
    return {"config": cfg.name, "T_box": te, "T_hotzone": t_hot, "T_shield": t_sh,
            "batt_ok": te <= D.T_BATT_MAX, "elec_ok": t_hot <= D.T_ELEC_MAX}


# --- 25GA transient over one cleaning pass ----------------------------------
GA25_LOSS_W = 3.0          # copper + brush + gear losses at cleaning load
GA25_C_J_K = 60.0          # motor (98 g, cp≈0.5) + housing share
GA25_A_M2 = 0.0072         # sleeve + collar + cap external area
GA25_ALPHA_FOIL = 0.15     # bright aluminium tape wrap on the black PA-CF sleeve
GA25_PROJ_M2 = 0.031 * 0.059
RUN_S = 15 * 60.0
T_MOTOR_MAX = 110.0        # class-B (130 °C) winding with 20 K margin


def ga25_transient(env: Env = DESERT) -> dict:
    import math
    hA = D.H_CONV * GA25_A_M2
    q = GA25_LOSS_W + GA25_ALPHA_FOIL * env.solar * GA25_PROJ_M2
    dt_ss = q / hA
    tau = GA25_C_J_K / hA
    t_end = env.t_amb + dt_ss * (1 - math.exp(-RUN_S / tau))
    return {"T_motor_end": t_end, "T_motor_ss": env.t_amb + dt_ss, "tau_min": tau / 60, "ok": t_end <= T_MOTOR_MAX}


def evaluate():
    rows = [solve(c) for c in CONFIGS]
    return rows, ga25_transient()


def evaluate_lab():
    """Base tier: one row (35 °C air, no sun, no heatsink) and the roller motor over one pass."""
    return solve(LAB_CONFIG, LAB), ga25_transient(LAB)


if __name__ == "__main__":
    rows, m = evaluate()
    for r in [*rows, evaluate_lab()[0]]:
        print(f"{r['config']:<44} box {r['T_box']:6.1f} °C  hot-zone {r['T_hotzone']:6.1f} °C  "
              f"{'OK' if r['batt_ok'] and r['elec_ok'] else 'FAIL'}")
    print(f"25GA after 15 min: {m['T_motor_end']:.1f} °C (steady {m['T_motor_ss']:.1f}, tau {m['tau_min']:.0f} min)")
