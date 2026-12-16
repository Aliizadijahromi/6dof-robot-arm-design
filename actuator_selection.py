"""
Motor and gearbox selection for the 6 joints of the wood-cutting arm.

Uses the lightened link masses from design_calcs.py and adds the weight of the
actuators themselves: a motor at the elbow is a load for the shoulder, so the
selection is checked with every actuator mass in place.

Checks for each joint (worst pose: arm horizontal):
  - static torque  <= gearbox rated output torque       (continuous)
  - dynamic torque <= gearbox max output torque         (static x DYNAMIC_FACTOR, or inertia for J1)
  - motor torque x ratio x efficiency >= dynamic torque (stepper derated to 60 % of holding torque)

Gearbox data: Nanotec GPLE catalogue; Applied Motion 17PL020.
Motor data: typical hybrid stepper values (StepperOnline-type), masses approximate.
"""
import numpy as np

import design_calcs as dc

G = dc.G
L2, L3, LT = dc.L2, dc.L3, dc.L_TOOL
STEPPER_DERATING = 0.6      # usable fraction of holding torque at working speed

# --- catalogue --------------------------------------------------------------------------
GEARBOXES = {
    #                      ratio, rated Nm, max Nm, efficiency, mass kg
    "GPLE80-2S-20 (NEMA34)": (20, 120.0, 192.0, 0.96, 2.6),
    "GPLE60-2S-20 (NEMA23)": (20, 44.0, 70.0, 0.95, 1.1),
    "GPLE60-2S-40 (NEMA23)": (40, 40.0, 64.0, 0.95, 1.1),
    "17PL020 (NEMA17)": (20, 19.2, 30.0, 0.90, 0.73),
}
MOTORS = {
    #                         holding Nm, mass kg
    "NEMA34 stepper 12 Nm": (12.0, 5.0),
    "NEMA23 stepper 3.0 Nm": (3.0, 1.4),
    "NEMA23 stepper 1.9 Nm": (1.89, 1.0),
    "NEMA17 stepper 0.59 Nm": (0.59, 0.40),
}
SELECTION = {
    # joint: (motor, gearbox, position of the actuator CG measured from J2 along the arm [m])
    "J1": ("NEMA23 stepper 1.9 Nm", "GPLE60-2S-20 (NEMA23)", None),        # in the base, vertical axis
    "J2": ("NEMA34 stepper 12 Nm", "GPLE80-2S-20 (NEMA34)", 0.0),           # on the base column
    "J3": ("NEMA23 stepper 3.0 Nm", "GPLE60-2S-40 (NEMA23)", L2),           # at the elbow
    # wrist motors sit at the back of the forearm, near the elbow (short lever arm);
    # J5 and J6 are driven by 2:1 timing belts running through the D40 channel in link3
    "J4": ("NEMA17 stepper 0.59 Nm", "17PL020 (NEMA17)", L2 + 0.06),
    "J5": ("NEMA17 stepper 0.59 Nm", "17PL020 (NEMA17)", L2 + 0.06),
    "J6": ("NEMA17 stepper 0.59 Nm", "17PL020 (NEMA17)", L2 + 0.06),
}
# Extra reduction of the timing belts. J2: the motor + gearbox sit lower on the base column and
# drive the shoulder through a 2:1 belt, which halves the gearbox torque.
BELT_RATIO = {"J2": 2.0, "J4": 2.0, "J5": 2.0, "J6": 2.0}
J1_ACCEL = 2.0          # rad/s^2: 0 -> 90 deg/s in 0.8 s
J1_FRICTION = 2.0       # N m, bearing and seal friction (estimate)
SPINDLE_OFFSET_J5 = 0.05  # m, spindle CG from the J5 axis


def actuator_mass(joint):
    motor, gearbox, _ = SELECTION[joint]
    return MOTORS[motor][1] + GEARBOXES[gearbox][4]


def loads():
    """All weights (N) with their distance from J2 (m): links, wrist parts, spindle, actuators, cutting force."""
    d = dc.DESIGNS["lightened"]
    items = [(f, x) for f, x in dc.loads(d)]
    for joint, (_, _, pos) in SELECTION.items():
        if pos is not None and pos > 0:
            items.append((actuator_mass(joint) * G, pos))
    return items


def joint_requirements():
    items = loads()
    req = {}
    req["J2"] = sum(f * x for f, x in items)
    req["J3"] = sum(f * (x - L2) for f, x in items if x > L2)
    # J4 (roll): only off-axis loads; the cutting force side load at the tool tip (worst case)
    req["J4"] = dc.CUTTING_FORCE * LT
    # J5 (pitch): spindle weight + J6 actuator + cutting force about the wrist
    req["J5"] = dc.SPINDLE_MASS * SPINDLE_OFFSET_J5 * G + dc.CUTTING_FORCE * LT
    # J6 (tool roll): cutting torque of a D10 router bit, 50 N tangential at 5 mm radius
    req["J6"] = dc.CUTTING_FORCE * 0.005
    # J1 (vertical axis): no gravity torque, inertia of the stretched arm + friction
    inertia = sum((f / G) * x**2 for f, x in items[:-1])     # point masses about J1 (J2 is ~on the axis)
    req["J1"] = inertia * J1_ACCEL + J1_FRICTION
    return req, inertia


def check():
    req, inertia = joint_requirements()
    rows = []
    for joint in ("J1", "J2", "J3", "J4", "J5", "J6"):
        motor, gearbox, _ = SELECTION[joint]
        ratio, rated, tmax, eff, _ = GEARBOXES[gearbox]
        belt = BELT_RATIO.get(joint, 1.0)
        static = req[joint]
        dynamic = static if joint == "J1" else static * dc.DYNAMIC_FACTOR
        motor_out = MOTORS[motor][0] * STEPPER_DERATING * ratio * eff * belt
        # the gearbox only carries the joint torque divided by the belt ratio
        ok = static / belt <= rated and dynamic / belt <= tmax and motor_out >= dynamic
        rows.append((joint, motor, gearbox, belt, static, dynamic, rated, tmax, motor_out, ok))
    return rows, inertia


if __name__ == "__main__":
    rows, inertia = check()
    total = sum(actuator_mass(j) for j in SELECTION)
    print("=" * 112)
    print("ACTUATOR SELECTION - worst case (arm horizontal), lightened links, actuator weights included")
    print("=" * 112)
    print(f"{'Joint':5s} {'Motor':24s} {'Gearbox':24s} {'belt':>4s} {'static':>7s} {'dynamic':>8s} "
          f"{'gbx rated':>9s} {'gbx max':>8s} {'motor out':>9s}  check")
    for j, m, g, b, s, d, r, tm, mo, ok in rows:
        print(f"{j:5s} {m:24s} {g:24s} {b:4.0f} {s:7.1f} {d:8.1f} {r * b:9.1f} {tm * b:8.1f} {mo:9.1f}  "
              f"{'OK' if ok else 'FAIL'}")
    print("(all torques in N m at the joint; gearbox limits x belt ratio; 'motor out' = holding torque x 0.6 x ratio x efficiency x belt ratio)")
    print(f"\nArm inertia about J1 (stretched out): {inertia:.2f} kg m^2")
    print(f"Total actuator mass: {total:.1f} kg")
    print("All joints pass" if all(r[-1] for r in rows) else "Some joints FAIL - change the selection")
