import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import design_calcs as dc

f = np.load("field.npz"); cen, syy, vm = f["cen"], f["syy"], f["vm"]
d = dc.DESIGNS["lightened"]
_, z_solid = dc.link2_section(None)
_, z_pock = dc.link2_section(d["link2_pocket"])
xs = np.linspace(0.05, 0.35, 61)
pocket = (xs >= 0.07) & (xs <= 0.33)
hand = [dc.bending_moment(d, x) / (z_pock if p else z_solid) / 1e6 for x, p in zip(xs, pocket)]
fe_x = np.arange(0.05, 0.351, 0.01)
fe = []
for x in fe_x:
    sel = (np.abs(cen[1] - x) < 0.004) & (np.abs(cen[2]) > 0.025)
    fe.append(np.abs(syy[sel]).max() / 1e6)
res = json.load(open("results.json"))

fig, ax = plt.subplots(figsize=(7.5, 4.2), dpi=150)
ax.plot(xs * 1000, hand, color="#2f6db5", lw=2, label="Hand calculation  M/Z")
ax.plot(fe_x * 1000, fe, "o", color="#d1612b", ms=5, label="FEA  (outer flange, max |σyy|)")
ax.axvspan(70, 330, color="0.85", alpha=0.5, zorder=0, label="Pocket zone (I-section)")
ax.set_xlabel("Distance from J2 axis [mm]")
ax.set_ylabel("Bending stress [MPa]")
ax.set_title(f"link2 (6061-T6), arm horizontal — FEA peak von Mises {res['max_von_mises_MPa']:.1f} MPa, "
             f"SF {res['safety_factor_yield']:.0f}", fontsize=9)
ax.set_xlim(40, 360); ax.set_ylim(0, 4)
ax.grid(alpha=0.3); ax.legend(fontsize=8, loc="upper right", frameon=False)
fig.tight_layout(); fig.savefig("link2_fea_vs_hand.png")
print(np.round(fe, 2)); print(np.round(hand[::6], 2))
