"""
Mechanical design checks for the 6-DoF wood-cutting robot arm.

Hand calculations for the worst static case: the arm stretched out
horizontally, holding the spindle and pushing on the wood.
It answers 4 design questions:
  1. How much torque must the J2 (shoulder) and J3 (elbow) motors give?
  2. Are the links strong enough? (bending stress and safety factor)
  3. How much does the tool tip sag? (deflection)
  4. Are the joint pins strong enough? (shear and bearing pressure)

Masses come from the SolidWorks parts (title blocks of the drawings).
These results are the reference values for the ANSYS static analysis.
"""
import numpy as np

G = 9.81  # m/s^2

# ---------------------------------------------------------------------------
# Inputs
# ---------------------------------------------------------------------------
# Lengths [m] (same as the SolidWorks parts and the DH table)
L2 = 0.40      # shoulder J2 -> elbow J3 (link2, centre to centre)
L3 = 0.40      # elbow J3 -> wrist centre (link3 0.35 + link4 yoke 0.05)
L_TOOL = 0.10  # wrist centre -> tool tip

# Masses [kg] from SolidWorks (WEIGHT field of each drawing)
# and position of the centre of gravity, measured horizontally from J2
# with the arm stretched out.
PARTS = {
    #          mass [kg]  CG from J2 [m]
    "link2":  (4.950,     L2 / 2),           # symmetric bar: CG in the middle
    "link3":  (3.250,     L2 + 0.15),        # ESTIMATE: hub is heavy, CG ~0.15 m from elbow
    "link4":  (0.192,     L2 + 0.375),       # wrist yoke, just below the wrist centre
    "link5":  (0.195,     L2 + L3),          # wrist pitch block, at the wrist centre
    "link6":  (0.270,     L2 + L3 + 0.05),   # tool holder
}

# Assumptions (not modelled in SolidWorks yet) -> change them when the spindle is chosen
SPINDLE_MASS = 1.5      # kg, small router spindle mounted on the wrist
SPINDLE_CG = L2 + L3    # m from J2, at the wrist centre
CUTTING_FORCE = 50.0    # N, worst case pointing down at the tool tip
DYNAMIC_FACTOR = 1.5    # extra torque margin for acceleration and friction

# Aluminium 6061-T6 (SolidWorks material library)
E_AL = 69.0e9           # Pa, Young's modulus
YIELD_AL = 275e6        # Pa, yield strength
# Pin material: AISI 4340 normalized steel (same as link6)
YIELD_STEEL = 710e6     # Pa
SAFETY_FACTOR_TARGET = 3.0   # usual target for machine parts with uncertain loads

# Cross sections of the links (from the drawings)
LINK2_B, LINK2_H = 0.050, 0.060   # link2 bar: 50 mm thick, 60 mm tall (bending is around the 50 mm side)
LINK3_D = 0.060                    # link3: solid rod D60
PIN_D = 0.030                      # J2 and J3 pins D30 (bores D30 H7)
J2_HUB_WIDTH = 0.080               # link2 hub width = length of pin in contact
J3_HUB_WIDTH = 0.070               # link3 hub width


# ---------------------------------------------------------------------------
# Small formula helpers
# ---------------------------------------------------------------------------
def rect_section(b, h):
    """Rectangle: second moment of area I [m^4] and section modulus Z [m^3]."""
    inertia = b * h**3 / 12
    return inertia, inertia / (h / 2)


def round_section(d):
    """Solid round bar: I [m^4] and Z [m^3]."""
    inertia = np.pi * d**4 / 64
    return inertia, inertia / (d / 2)


def cantilever_tip(L, EI, point_load=0.0, end_moment=0.0, line_load=0.0):
    """Tip deflection [m] and tip slope [rad] of a cantilever beam.

    Superposition of 3 textbook cases (Roark / any strength-of-materials book):
      point load P at the tip:      d = P L^3 / 3EI,   theta = P L^2 / 2EI
      moment M at the tip:          d = M L^2 / 2EI,   theta = M L / EI
      uniform load w (N/m):         d = w L^4 / 8EI,   theta = w L^3 / 6EI
    """
    d = point_load * L**3 / (3 * EI) + end_moment * L**2 / (2 * EI) + line_load * L**4 / (8 * EI)
    theta = point_load * L**2 / (2 * EI) + end_moment * L / EI + line_load * L**3 / (6 * EI)
    return d, theta


# ---------------------------------------------------------------------------
# 1. Motor torques
# ---------------------------------------------------------------------------
def joint_torques():
    """Static torque [N m] at J2 and J3 with the arm horizontal (the worst pose)."""
    loads = [(m * G, x) for m, x in PARTS.values()]           # (force [N], lever arm from J2 [m])
    loads.append((SPINDLE_MASS * G, SPINDLE_CG))
    loads.append((CUTTING_FORCE, L2 + L3 + L_TOOL))

    t_j2 = sum(f * x for f, x in loads)                        # every load acts on J2
    t_j3 = sum(f * (x - L2) for f, x in loads if x > L2)       # only loads beyond the elbow act on J3
    return t_j2, t_j3


# ---------------------------------------------------------------------------
# 2 + 3. Link stress and tool-tip deflection
# ---------------------------------------------------------------------------
def link_checks():
    i2, z2 = rect_section(LINK2_B, LINK2_H)
    i3, z3 = round_section(LINK3_D)
    t_j2, t_j3 = joint_torques()

    # The bending moment is largest at the joint end of each link = the joint torque
    stress2 = t_j2 / z2
    stress3 = t_j3 / z3

    # Deflection: link3 is a cantilever clamped at the elbow ...
    m3 = PARTS["link3"][0]
    outboard3 = sum(m for name, (m, x) in PARTS.items() if x > L2 and name != "link3") + SPINDLE_MASS
    p3 = outboard3 * G + CUTTING_FORCE                     # everything at the wrist, simplified
    d3, th3 = cantilever_tip(L3, E_AL * i3, point_load=p3, line_load=m3 * G / L3)

    # ... and link2 is a cantilever clamped at the shoulder, loaded at its end by link3
    m2 = PARTS["link2"][0]
    p2 = (m3 + outboard3) * G + CUTTING_FORCE               # total weight of everything beyond the elbow
    d2, th2 = cantilever_tip(L2, E_AL * i2, point_load=p2, end_moment=t_j3, line_load=m2 * G / L2)

    # Tool tip sag = sag of link2 + its end slope carried over link3 and the tool + sag of link3
    tip = d2 + th2 * (L3 + L_TOOL) + d3 + th3 * L_TOOL
    return {
        "link2": (stress2, YIELD_AL / stress2, d2),
        "link3": (stress3, YIELD_AL / stress3, d3),
        "tip": tip,
    }


# ---------------------------------------------------------------------------
# 4. Joint pins
# ---------------------------------------------------------------------------
def pin_checks():
    """Shear stress in the pins and contact pressure on the aluminium bores."""
    total_mass = sum(m for m, _ in PARTS.values()) + SPINDLE_MASS
    beyond_elbow = total_mass - PARTS["link2"][0]
    area = np.pi * PIN_D**2 / 4
    results = {}
    for joint, load, hub in (("J2", total_mass * G + CUTTING_FORCE, J2_HUB_WIDTH),
                             ("J3", beyond_elbow * G + CUTTING_FORCE, J3_HUB_WIDTH)):
        shear = load / (2 * area)                       # pin goes through a fork: 2 shear planes
        bearing = load / (PIN_D * hub)                  # projected contact area on the bore
        sf_shear = (0.577 * YIELD_STEEL) / shear        # von Mises: shear yield = 0.577 x yield
        sf_bearing = YIELD_AL / bearing
        results[joint] = (load, shear, sf_shear, bearing, sf_bearing)
    return results


# ---------------------------------------------------------------------------
if __name__ == "__main__":
    total = sum(m for m, _ in PARTS.values())
    print("=" * 66)
    print("DESIGN CHECK - 6-DoF wood-cutting arm, worst case: arm horizontal")
    print("=" * 66)
    print(f"Arm mass from SolidWorks (link2..link6): {total:.2f} kg")
    print(f"Assumed spindle {SPINDLE_MASS} kg, cutting force {CUTTING_FORCE} N down at the tip\n")

    t_j2, t_j3 = joint_torques()
    print("1. MOTOR TORQUE (static, then x{:.1f} for acceleration)".format(DYNAMIC_FACTOR))
    print(f"   J2 shoulder: {t_j2:6.1f} N m  -> choose motor + gearbox >= {t_j2 * DYNAMIC_FACTOR:.0f} N m")
    print(f"   J3 elbow:    {t_j3:6.1f} N m  -> choose motor + gearbox >= {t_j3 * DYNAMIC_FACTOR:.0f} N m\n")

    links = link_checks()
    print("2. LINK BENDING STRESS (6061-T6, yield 275 MPa)")
    for name in ("link2", "link3"):
        stress, sf, _ = links[name]
        verdict = "OK" if sf >= SAFETY_FACTOR_TARGET else "TOO LOW"
        print(f"   {name}: {stress / 1e6:6.1f} MPa   safety factor {sf:5.1f}   {verdict}")
    print()

    print("3. DEFLECTION")
    print(f"   link2 end sag: {links['link2'][2] * 1000:.3f} mm")
    print(f"   link3 end sag: {links['link3'][2] * 1000:.3f} mm")
    print(f"   tool tip sag:  {links['tip'] * 1000:.3f} mm  (joints and gearboxes taken as rigid)\n")

    print("4. JOINT PINS D30 (AISI 4340) in 6061-T6 bores")
    for joint, (load, shear, sf_s, bearing, sf_b) in pin_checks().items():
        print(f"   {joint}: load {load:5.0f} N | pin shear {shear / 1e6:5.2f} MPa (SF {sf_s:4.0f}) | "
              f"bore pressure {bearing / 1e6:5.2f} MPa (SF {sf_b:4.0f})")
    print()
    print("Next: run the same load case in ANSYS Static Structural and compare.")
