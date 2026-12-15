"""
Mechanical design checks for the 6-DoF wood-cutting robot arm.

Hand calculations for the worst static case: the arm stretched out
horizontally, holding the spindle and pushing on the wood.
It answers 4 design questions, for the original links and the lightened links:
  1. How much torque must the J2 (shoulder) and J3 (elbow) motors give?
  2. Are the links strong enough? (bending stress and safety factor)
  3. How much does the tool tip sag? (deflection)
  4. Are the joint pins strong enough? (shear and bearing pressure)

Masses and centres of gravity come from SolidWorks (Evaluate > Mass Properties).
These results are the reference values for the ANSYS static analysis.
"""
import numpy as np

G = 9.81  # m/s^2

# ---------------------------------------------------------------------------
# Inputs
# ---------------------------------------------------------------------------
# Lengths [m] (same as the SolidWorks parts)
L2 = 0.40      # shoulder J2 -> elbow J3 (link2, centre to centre)
L3 = 0.40      # elbow J3 -> wrist centre (link3 0.35 + link4 yoke 0.05)
L_TOOL = 0.10  # wrist centre -> tool tip

# Wrist and tool parts: mass [kg] and CG measured horizontally from J2 [m], arm stretched out
WRIST_PARTS = {
    "link4": (0.192, L2 + 0.375),   # wrist yoke, just below the wrist centre
    "link5": (0.195, L2 + L3),      # wrist pitch block, at the wrist centre
    "link6": (0.270, L2 + L3 + 0.05),  # tool holder
}

# The two versions of link2 and link3, from SolidWorks Mass Properties
DESIGNS = {
    "original": {
        "link2_mass": 4.950, "link2_cg": 0.200,          # solid bar
        "link3_mass": 3.250, "link3_cg": L2 + 0.147,     # solid D60 rod
        "link2_pocket": None,                            # (depth each side, height) [m]
        "link3_bore": 0.0,                               # inner diameter [m]
    },
    "lightened": {
        "link2_mass": 4.128, "link2_cg": 0.200,          # 2 pockets 30 x 260 mm, 20 mm deep each side
        "link3_mass": 2.266, "link3_cg": L2 + 0.1215,    # D40 x 290 mm bore (cable channel)
        "link2_pocket": (0.020, 0.030),
        "link3_bore": 0.040,
    },
}
LINK2_POCKET_START = 0.070   # m from J2: the pockets start 70 mm from the joint axis

# Assumptions (not modelled in SolidWorks yet) -> change them when the spindle is chosen
SPINDLE_MASS = 1.5      # kg, small router spindle mounted on the wrist
SPINDLE_CG = L2 + L3    # m from J2, at the wrist centre
CUTTING_FORCE = 50.0    # N, worst case pointing down at the tool tip
DYNAMIC_FACTOR = 1.5    # extra torque margin for acceleration and friction

# Materials (SolidWorks material library)
E_AL = 69.0e9           # Pa, Young's modulus of 6061-T6
YIELD_AL = 275e6        # Pa, yield strength of 6061-T6
YIELD_STEEL = 710e6     # Pa, AISI 4340 normalized (pins)
SAFETY_FACTOR_TARGET = 3.0   # usual target for machine parts with uncertain loads
TIP_SAG_LIMIT = 0.5e-3       # m, allowed tool sag for wood cutting

# Cross sections (from the drawings)
LINK2_B, LINK2_H, LINK2_R = 0.050, 0.060, 0.010   # link2 bar 50 x 60 mm, R10 on the long edges
LINK3_D = 0.060                                    # link3 rod D60
PIN_D = 0.030                                      # J2 and J3 pins D30 (bores D30 H7)
J2_HUB_WIDTH = 0.080                               # link2 hub width = pin length in contact
J3_HUB_WIDTH = 0.070                               # link3 hub width


# ---------------------------------------------------------------------------
# Cross-section properties
# ---------------------------------------------------------------------------
def link2_section(pocket):
    """I [m^4] and Z [m^3] of the link2 bar, bending around the horizontal axis.

    The section is cut into thin horizontal strips; each strip adds width * y^2 * dy.
    This handles the R10 edge rounds and the side pockets without special formulas.
    """
    y = np.linspace(-LINK2_H / 2, LINK2_H / 2, 20001)
    dy = y[1] - y[0]
    width = np.full_like(y, LINK2_B)
    # Rounded long edges: the width shrinks near the top and bottom
    in_round = np.abs(y) > LINK2_H / 2 - LINK2_R
    dist = np.minimum(np.abs(y[in_round]) - (LINK2_H / 2 - LINK2_R), LINK2_R)
    width[in_round] -= 2 * (LINK2_R - np.sqrt(LINK2_R**2 - dist**2))
    # Pockets: remove the depth on both sides in the pocket height
    if pocket:
        depth, height = pocket
        width[np.abs(y) <= height / 2] -= 2 * depth
    inertia = np.sum(width * y**2) * dy
    return inertia, inertia / (LINK2_H / 2)


def link3_section(bore):
    """I [m^4] and Z [m^3] of the link3 rod (hollow if bore > 0)."""
    inertia = np.pi * (LINK3_D**4 - bore**4) / 64
    return inertia, inertia / (LINK3_D / 2)


def cantilever_tip(L, EI, point_load=0.0, end_moment=0.0, line_load=0.0):
    """Tip deflection [m] and slope [rad] of a cantilever (textbook cases added together).

      point load P at the tip:   d = P L^3 / 3EI,  theta = P L^2 / 2EI
      moment M at the tip:       d = M L^2 / 2EI,  theta = M L / EI
      uniform load w (N/m):      d = w L^4 / 8EI,  theta = w L^3 / 6EI
    """
    d = point_load * L**3 / (3 * EI) + end_moment * L**2 / (2 * EI) + line_load * L**4 / (8 * EI)
    theta = point_load * L**2 / (2 * EI) + end_moment * L / EI + line_load * L**3 / (6 * EI)
    return d, theta


# ---------------------------------------------------------------------------
# The checks, for one design
# ---------------------------------------------------------------------------
def loads(design):
    """All vertical loads: list of (force [N], distance from J2 [m])."""
    items = [(design["link2_mass"] * G, design["link2_cg"]),
             (design["link3_mass"] * G, design["link3_cg"])]
    items += [(m * G, x) for m, x in WRIST_PARTS.values()]
    items.append((SPINDLE_MASS * G, SPINDLE_CG))
    items.append((CUTTING_FORCE, L2 + L3 + L_TOOL))
    return items


def bending_moment(design, x):
    """Bending moment [N m] in the arm at distance x from J2 (from all loads beyond x).

    link2's own weight is spread along its length, so only the part beyond x counts.
    """
    moment = 0.0
    w2 = design["link2_mass"] * G / L2                  # link2 weight per metre
    if x < L2:
        moment += w2 * (L2 - x) ** 2 / 2
    for force, pos in loads(design)[1:]:                # everything except link2
        if pos > x:
            moment += force * (pos - x)
    return moment


def check(design):
    t_j2 = bending_moment(design, 0.0)
    t_j3 = bending_moment(design, L2)

    i2_solid, z2_solid = link2_section(None)
    i2, z2 = link2_section(design["link2_pocket"])
    i3, z3 = link3_section(design["link3_bore"])

    # link2 stress: solid section at the hub, or pocketed section where the pockets start
    stress2 = max(t_j2 / z2_solid, bending_moment(design, LINK2_POCKET_START) / z2)
    stress3 = t_j3 / z3

    # Tip sag: link3 cantilever at the elbow, link2 cantilever at the shoulder
    # (the weakest section is used along the whole length -> slightly on the safe side)
    outboard3 = sum(m for m, _ in WRIST_PARTS.values()) + SPINDLE_MASS
    p3 = outboard3 * G + CUTTING_FORCE
    d3, th3 = cantilever_tip(L3, E_AL * i3, point_load=p3, line_load=design["link3_mass"] * G / L3)
    p2 = (design["link3_mass"] + outboard3) * G + CUTTING_FORCE
    d2, th2 = cantilever_tip(L2, E_AL * i2, point_load=p2, end_moment=t_j3,
                             line_load=design["link2_mass"] * G / L2)
    tip = d2 + th2 * (L3 + L_TOOL) + d3 + th3 * L_TOOL

    # Pins: the whole arm hangs on J2, everything beyond the elbow hangs on J3
    total = sum(f for f, _ in loads(design))
    beyond = total - design["link2_mass"] * G
    area = np.pi * PIN_D**2 / 4
    pins = {}
    for joint, load, hub in (("J2", total, J2_HUB_WIDTH), ("J3", beyond, J3_HUB_WIDTH)):
        shear = load / (2 * area)                     # pin through a fork: 2 shear planes
        bearing = load / (PIN_D * hub)                # projected contact area on the bore
        pins[joint] = (load, 0.577 * YIELD_STEEL / shear, YIELD_AL / bearing)

    return {
        "mass": design["link2_mass"] + design["link3_mass"],
        "t_j2": t_j2, "t_j3": t_j3,
        "stress2": stress2, "sf2": YIELD_AL / stress2,
        "stress3": stress3, "sf3": YIELD_AL / stress3,
        "tip": tip, "pins": pins,
        "i2": i2, "i2_solid": i2_solid,
    }


# ---------------------------------------------------------------------------
if __name__ == "__main__":
    results = {name: check(d) for name, d in DESIGNS.items()}
    a, b = results["original"], results["lightened"]

    def row(label, key, scale=1.0, fmt="{:8.2f}"):
        va, vb = a[key] * scale, b[key] * scale
        change = (vb - va) / va * 100
        print(f"{label:34s}" + fmt.format(va) + fmt.format(vb) + f"   {change:+6.1f} %")

    print("=" * 70)
    print("DESIGN CHECK - 6-DoF wood-cutting arm, worst case: arm horizontal")
    print(f"Spindle {SPINDLE_MASS} kg (assumed), cutting force {CUTTING_FORCE} N down at the tip")
    print("=" * 70)
    print(f"{'':34s}{'original':>8s}{'lighter':>8s}    change")
    row("link2 + link3 mass [kg]", "mass")
    row("J2 shoulder torque, static [N m]", "t_j2", fmt="{:8.1f}")
    row("J3 elbow torque, static [N m]", "t_j3", fmt="{:8.1f}")
    row("link2 max bending stress [MPa]", "stress2", 1e-6, "{:8.1f}")
    row("link3 max bending stress [MPa]", "stress3", 1e-6, "{:8.1f}")
    row("link2 safety factor (yield)", "sf2", fmt="{:8.0f}")
    row("link3 safety factor (yield)", "sf3", fmt="{:8.0f}")
    row("tool tip sag [mm]", "tip", 1e3, "{:8.3f}")
    print()
    print(f"Motor sizing (lightened, x{DYNAMIC_FACTOR} dynamic margin): "
          f"J2 >= {b['t_j2'] * DYNAMIC_FACTOR:.0f} N m, J3 >= {b['t_j3'] * DYNAMIC_FACTOR:.0f} N m")
    print(f"link2 bending stiffness in the pocket zone: {b['i2'] / b['i2_solid'] * 100:.0f} % of the solid bar")
    for joint, (load, sf_shear, sf_bearing) in b["pins"].items():
        print(f"Pin {joint} D30: load {load:4.0f} N, safety factor shear {sf_shear:.0f}, bore bearing {sf_bearing:.0f}")
    print()
    ok = (b["sf2"] >= SAFETY_FACTOR_TARGET and b["sf3"] >= SAFETY_FACTOR_TARGET
          and b["tip"] <= TIP_SAG_LIMIT)
    print(f"Lightened design: SF >= {SAFETY_FACTOR_TARGET:.0f} and tip sag <= "
          f"{TIP_SAG_LIMIT * 1e3:.1f} mm -> {'PASS' if ok else 'FAIL'}")
    print("Next: same load case in ANSYS Static Structural (see ansys/README.md).")
