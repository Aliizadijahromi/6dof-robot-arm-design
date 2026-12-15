import numpy as np, sys
from OCP.STEPControl import STEPControl_Reader
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
import tetgen

r = STEPControl_Reader(); r.ReadFile(sys.argv[1]); r.TransferRoots(); shape = r.OneShape()
BRepMesh_IncrementalMesh(shape, float(sys.argv[2]), False, 0.2, True)
pts, tris = [], []
exp = TopExp_Explorer(shape, TopAbs_FACE)
while exp.More():
    f = TopoDS.Face(exp.Current()); loc = TopLoc_Location()
    t = BRep_Tool.Triangulation_s(f, loc)
    if t is not None:
        trsf = loc.Transformation(); off = len(pts)
        for i in range(1, t.NbNodes()+1):
            p = t.Node(i).Transformed(trsf); pts.append((p.X(), p.Y(), p.Z()))
        rev = f.Orientation() == TopAbs_REVERSED
        for i in range(1, t.NbTriangles()+1):
            a,b,c = t.Triangle(i).Get()
            tris.append((off+a-1, off+c-1, off+b-1) if rev else (off+a-1, off+b-1, off+c-1))
    exp.Next()
pts = np.array(pts); tris = np.array(tris)
# merge duplicate nodes on shared edges
key = np.round(pts, 6); uniq, inv = np.unique(key, axis=0, return_inverse=True)
tris = inv.ravel()[tris]; tris = tris[(tris[:,0]!=tris[:,1])&(tris[:,1]!=tris[:,2])&(tris[:,0]!=tris[:,2])]
print('surface', len(uniq), 'nodes', len(tris), 'tris')
tg = tetgen.TetGen(uniq, tris)
res = tg.tetrahedralize(order=1, mindihedral=0, minratio=12.0, maxvolume=float(sys.argv[3]), quality=True)
nodes, elems = res[0], res[1]
print("tets", len(elems), 'nodes', len(nodes))
np.savez('mesh.npz', nodes=nodes/1000.0, elems=elems)   # mm -> m
print('bbox m', nodes.min(0)/1000, nodes.max(0)/1000)
