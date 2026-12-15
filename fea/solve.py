"""Linear static FEA of link2 (quadratic tetrahedra), same load case as design_calcs.py.

Supports and loads (arm horizontal, link along +Y, gravity -Z):
  - J2 bore (Y = 0): fixed
  - J3 bore (Y = 0.4): force -Z and moment about X from link3 + wrist + spindle + cutting force,
    applied as a surface traction on the bore
  - link2 own weight (gravity)
"""
import json
import time

import numpy as np
import pyamg
from skfem import (Basis, ElementTetP2, ElementVector, FacetBasis, LinearForm, MeshTet,
                   asm, condense)
from skfem.helpers import dot
from skfem.models.elasticity import lame_parameters, linear_elasticity

E, NU, RHO, G = 69.0e9, 0.33, 2700.0, 9.81
F_J3 = 93.39          # N, down, at the J3 bore (from design_calcs.py)
M_J3 = 36.25          # N m, about the J3 axis, same sense as the force
R_BORE, L_HUB = 0.015, 0.080

t0 = time.time()
d = np.load("mesh.npz")
mesh = MeshTet(d["nodes"].T, d["elems"].T.astype(np.int64))
mesh = mesh.with_boundaries({
    "j2": lambda x: (np.hypot(x[1], x[2]) < R_BORE + 2e-4),
    "j3": lambda x: (np.hypot(x[1] - 0.4, x[2]) < R_BORE + 2e-4),
})
e = ElementVector(ElementTetP2())
basis = Basis(mesh, e, intorder=2)
print(f"elements {mesh.t.shape[1]}, dofs {basis.N}, setup {time.time() - t0:.0f} s", flush=True)

lam, mu = lame_parameters(E, NU)
K = asm(linear_elasticity(lam, mu), basis)


@LinearForm
def gravity(v, w):
    return -RHO * G * v[2]


area = 2 * np.pi * R_BORE * L_HUB
fb = FacetBasis(mesh, e, facets=mesh.boundaries["j3"], intorder=4)


@LinearForm
def j3_load(v, w):
    y, z = w.x[1] - 0.4, w.x[2]
    r = np.sqrt(y**2 + z**2)
    # uniform shear-free downward traction + tangential traction giving the moment about X
    # (M about -X: same sense as a downward force further out along +Y)
    tz = -F_J3 / area + (-M_J3) / (area * R_BORE) * (y / r)
    ty = -(-M_J3) / (area * R_BORE) * (z / r)
    return ty * v[1] + tz * v[2]


f = asm(gravity, basis) + asm(j3_load, fb)
fixed = basis.get_dofs("j2").all()
print(f"assembled in {time.time() - t0:.0f} s, fixed dofs {len(fixed)}", flush=True)

A, b, x0, I = condense(K, f, D=fixed)
# rigid-body modes (3 translations + 3 rotations) so the multigrid works for elasticity
xyz = basis.doflocs
comp = np.zeros(basis.N, dtype=int)
for k in range(3):
    comp[basis.nodal_dofs[k]] = k
    comp[basis.edge_dofs[k]] = k
B = np.zeros((basis.N, 6))
for k in range(3):
    B[comp == k, k] = 1.0
x_, y_, z_ = xyz
B[comp == 1, 3], B[comp == 2, 3] = -z_[comp == 1], y_[comp == 2]
B[comp == 0, 4], B[comp == 2, 4] = z_[comp == 0], -x_[comp == 2]
B[comp == 0, 5], B[comp == 1, 5] = -y_[comp == 0], x_[comp == 1]
ml = pyamg.smoothed_aggregation_solver(A.tocsr(), B=B[I], max_coarse=2000)
res = []
xI = ml.solve(b, tol=1e-8, accel="cg", residuals=res, maxiter=300)
print(f"solved in {time.time() - t0:.0f} s, {len(res)} iterations, residual {res[-1] / res[0]:.1e}",
      flush=True)
u = np.zeros(basis.N)
u[I] = xI

# --- results -----------------------------------------------------------------
# Deflection: average uz of the J3 bore nodes
dofs = basis.nodal_dofs
uz = u[dofs[2]]
p = mesh.p
j3 = np.hypot(p[1] - 0.4, p[2]) < R_BORE + 2e-4
sag = -uz[j3].mean()

# Stress at element centroids (P2 -> evaluate at the element mid point)
from skfem.helpers import sym_grad, trace, eye
from skfem import Functional


def stress_tensor(w):
    eps = sym_grad(w["u"])
    return 2 * mu * eps + lam * eye(trace(eps), 3)


basis_c = Basis(mesh, e, intorder=1)      # one point per element (centroid)
uh = basis_c.interpolate(u)
sig = stress_tensor({"u": uh})            # shape (3, 3, nelem, 1)
s = sig[..., 0]
vm = np.sqrt(0.5 * ((s[0, 0] - s[1, 1])**2 + (s[1, 1] - s[2, 2])**2 + (s[2, 2] - s[0, 0])**2)
             + 3 * (s[0, 1]**2 + s[1, 2]**2 + s[2, 0]**2))
cen = mesh.p[:, mesh.t].mean(axis=1)

# Bending stress sigma_yy in the outer flange fibre at a few sections (away from the bore contact)
sections = {}
for ys in (0.070, 0.100, 0.200, 0.300):
    sel = (np.abs(cen[1] - ys) < 0.004) & (np.abs(cen[2]) > 0.025)
    sections[ys] = float(np.abs(s[1, 1][sel]).max() / 1e6) if sel.any() else None

# Peak von Mises away from the fixed bore (fixed support gives an artificial peak there)
away = np.hypot(cen[1], cen[2]) > 0.025
imax = np.argmax(np.where(away, vm, 0))

out = {
    "elements": int(mesh.t.shape[1]), "dofs": int(basis.N),
    "tip_sag_mm": float(sag * 1e3),
    "max_von_mises_MPa": float(vm[away].max() / 1e6),
    "max_von_mises_at_mm": [round(float(c) * 1e3, 1) for c in cen[:, imax]],
    "max_von_mises_incl_support_MPa": float(vm.max() / 1e6),
    "flange_bending_stress_MPa": {f"{k * 1000:.0f} mm": v for k, v in sections.items()},
    "safety_factor_yield": float(275e6 / vm[away].max()),
}
print(json.dumps(out, indent=2))
json.dump(out, open("results.json", "w"), indent=2)
np.savez("field.npz", cen=cen, vm=vm, syy=s[1, 1], p=mesh.p, uz=uz[: mesh.p.shape[1]])
