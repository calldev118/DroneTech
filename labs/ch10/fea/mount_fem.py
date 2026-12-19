"""Finite-element check of RD-2's printed motor mount with FreeCAD FEM + CalculiX (Section 10.7).

    tools/freecad/fc.sh freecadcmd labs/ch10/fea/mount_fem.py      (after cad/motor_mount.py)
or in FreeCAD: Macro > Macros... > mount_fem.py > Execute. Same steps as the FEM workbench by hand:
  1 the solid (a copy of the Part Design body)          4 force: upward on the motor face
  2 material: PA-CF printed, E 6 GPa, nu 0.35            5 mesh: Gmsh, 2nd-order tetrahedra
  3 fixed: the bore, bonded to the carbon tube           6 solve with CalculiX, read von Mises
Load: full thrust, 8.64 N (the model is linear, so stress per newton scales to any load). Then
compared with the load that breaks the arm tube (labs/ch09 arm model at the real 145 mm free length).

Two revisions are solved by changing one spreadsheet cell (rib_t). Writes results/mount_fem_A/B.FCStd
(open one to see the colour map), mount_fem.json, and mount_fem_A/B_surface.npz (the outer surface
mesh with von Mises at each corner node, for the book's comparison figure).
"""
import json
import math
import os
import sys

sys.dont_write_bytecode = True       # FreeCAD's Python ignores PYTHONDONTWRITEBYTECODE

import FreeCAD as App
import ObjectsFem
from femmesh.gmshtools import GmshTools
from femtools import ccxtools

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.join(HERE, "..", "cad", "results")
OUT = os.path.join(HERE, "results")
E_MPA, NU = 6000.0, 0.35            # PA-CF printed, along the print lines (Ch 9 materials table)
STRENGTH = 80.0                     # MPa along the lines; about half that across layers
F = 8.64                            # N, full thrust (T/W 2); stress scales linearly with load
MESH_MAX, MESH_MIN = 1.6, 0.4       # mm


def faces_where(shape, test):
    return [f"Face{k}" for k, f in enumerate(shape.Faces, 1) if test(f)]


REVS = [("A", 3.0, "rib 3 mm: a 1 mm slot is left between rib and socket"),
        ("B", 4.0, "rib 4 mm: rib flush with the socket wall")]


def variant(rib_t):
    """The motor mount with the spreadsheet cell rib_t changed: the parametric model rebuilds itself."""
    src = App.openDocument(os.path.join(CAD, "motor_mount.FCStd"))
    sheet = src.getObject("Params")
    sheet.set(sheet.getCellFromAlias("rib_t"), f"={rib_t} mm")
    src.recompute()
    solid = src.getObject("MotorMount").Shape.copy()
    App.closeDocument(src.Name)
    return solid


def solve(rev, solid, mesh_max=MESH_MAX, mesh_min=MESH_MIN, keep=True):
    doc = App.newDocument(f"mount_fem_{rev}")
    part = doc.addObject("Part::Feature", "MotorMount")
    part.Shape = solid
    doc.recompute()
    sh = part.Shape

    analysis = ObjectsFem.makeAnalysis(doc, "Analysis")
    solver = ObjectsFem.makeSolverCalculiXCcxTools(doc, "CalculiX")
    solver.AnalysisType = "static"
    solver.GeometricalNonlinearity = False
    analysis.addObject(solver)

    mat = ObjectsFem.makeMaterialSolid(doc, "PA_CF")
    m = mat.Material
    m.update({"Name": "PA-CF printed", "YoungsModulus": f"{E_MPA} MPa", "PoissonRatio": str(NU),
              "Density": "1170 kg/m^3"})
    mat.Material = m
    analysis.addObject(mat)

    # the bore: cylindrical faces of radius 10 mm whose axis runs along x
    bore = faces_where(sh, lambda f: hasattr(f.Surface, "Radius") and abs(f.Surface.Radius - 10) < 0.01
                       and abs(abs(f.Surface.Axis.x) - 1) < 1e-6)
    fixed = ObjectsFem.makeConstraintFixed(doc, "Bonded_to_tube")
    fixed.References = [(part, bore)]
    analysis.addObject(fixed)

    # the motor face: the plane face at the top of the plate (z = 16 mm)
    top = faces_where(sh, lambda f: f.Surface.__class__.__name__ == "Plane"
                      and abs(f.BoundBox.ZMin - 16) < 1e-6 and abs(f.BoundBox.ZMax - 16) < 1e-6)
    force = ObjectsFem.makeConstraintForce(doc, "Motor_load")
    force.References = [(part, top)]
    force.Force = f"{F} N"
    force.Direction = (part, [top[0]])          # normal of the top face: +z, upwards
    force.Reversed = False
    analysis.addObject(force)

    mesh = ObjectsFem.makeMeshGmsh(doc, "Mesh")
    mesh.Shape = part
    mesh.ElementOrder = "2nd"
    mesh.CharacteristicLengthMax = f"{mesh_max} mm"
    mesh.CharacteristicLengthMin = f"{mesh_min} mm"
    analysis.addObject(mesh)
    doc.recompute()
    err = GmshTools(mesh).create_mesh()
    if err:
        print("gmsh:", err)
    print(f"mesh: {mesh.FemMesh.NodeCount} nodes, {mesh.FemMesh.VolumeCount} tetrahedra (2nd order);"
          f" bore faces {bore}, motor face {top}")

    work = os.path.join(OUT, "ccx")
    os.makedirs(work, exist_ok=True)
    fea = ccxtools.FemToolsCcx(analysis, solver)
    fea.update_objects()
    fea.setup_working_dir(work)
    fea.setup_ccx()
    msg = fea.check_prerequisites()
    if msg:
        print("prerequisites:", msg)
        return
    fea.purge_results()
    fea.write_inp_file()
    fea.ccx_run()
    fea.load_results()
    res = next(o for o in analysis.Group if o.isDerivedFrom("Fem::FemResultObject"))

    vm = list(res.vonMises)
    k = max(range(len(vm)), key=vm.__getitem__)
    p = mesh.FemMesh.getNodeById(res.NodeNumbers[k])
    disp = max(res.DisplacementLengths)
    print(f"rev {rev}: {F} N upwards on the motor face: max von Mises {vm[k]:.3f} MPa at"
          f" ({p.x:.1f}, {p.y:.1f}, {p.z:.1f}) mm; max displacement {disp * 1000:.2f} um;"
          f" volume {solid.Volume / 1000:.2f} cm^3")
    out = dict(vm=vm[k] / F, at=[p.x, p.y, p.z], disp=disp / F, nodes=mesh.FemMesh.NodeCount,
               tets=mesh.FemMesh.VolumeCount, volume_cm3=solid.Volume / 1000)
    if keep:
        surface(rev, sh, mesh.FemMesh, dict(zip(res.NodeNumbers, vm)))
        path = os.path.join(OUT, f"mount_fem_{rev}.FCStd")
        if os.path.exists(path):
            os.remove(path)
        doc.saveAs(path)
    App.closeDocument(doc.Name)
    return out


def converge():
    """Rev B on coarser and finer meshes. The displacement (stiffness) settles quickly; the peak
    stress sits at a sharp inside corner, where an elastic model has no finite answer, so it keeps
    creeping up as the elements shrink: compare designs on the same mesh, or round the corner."""
    rows = []
    solid = variant(4.0)
    for mx, mn in ((3.2, 0.8), (1.6, 0.4), (1.0, 0.25), (0.7, 0.18)):
        r = solve("B", solid, mx, mn, keep=False)
        rows.append(dict(max_mm=mx, min_mm=mn, nodes=r["nodes"], vm=r["vm"] * F, disp_um=r["disp"] * F * 1000))
        print(f"   mesh {mx:.2f}/{mn:.2f} mm: {r['nodes']:7d} nodes, peak {r['vm'] * F:.2f} MPa,"
              f" max displacement {r['disp'] * F * 1000:.2f} um")
    json.dump(rows, open(os.path.join(OUT, "mount_fem_converge.json"), "w"), indent=1)


def surface(rev, shape, fm, vm_at):
    """Outer surface triangles (corner nodes) with von Mises at each node, saved for plotting."""
    import numpy as np
    tris = []
    for k in range(1, len(shape.Faces) + 1):
        for fid in fm.getFacesByFace(shape.getElement(f"Face{k}")):
            tris.append(fm.getElementNodes(fid)[:3])
    ids = sorted({n for t in tris for n in t})
    index = {n: i for i, n in enumerate(ids)}
    xyz = np.array([[c.x, c.y, c.z] for c in (fm.getNodeById(n) for n in ids)])
    np.savez_compressed(os.path.join(OUT, f"mount_fem_{rev}_surface.npz"), xyz=xyz,
                        tri=np.array([[index[n] for n in t] for t in tris]),
                        vm=np.array([vm_at[n] for n in ids]), load_N=F)


def main():
    os.makedirs(OUT, exist_ok=True)
    out = {}
    for rev, rib, note in REVS:
        print(f"--- rev {rev}: {note}")
        out[rev] = solve(rev, variant(rib))
        out[rev]["note"] = note
    a, b = out["A"]["vm"], out["B"]["vm"]
    print(f"peak stress per newton: rev A {a:.3f}, rev B {b:.3f} MPa/N ({(b - a) / a * 100:+.0f} %);"
          f" stiffness x {out['A']['disp'] / out['B']['disp']:.1f}")

    # loads to compare with: hover, full thrust, and the load that breaks the carbon tube
    sys.path.insert(0, os.path.join(HERE, "..", "..", "ch09", "structures"))
    import arm
    arm.L = 0.145
    tube = next(arm.analyse(*o) for o in arm.OPTIONS if o[0].startswith("CF tube 20"))
    loads = {"hover": 4.32, "full thrust": 8.64, "tube breaks": tube["F_break"]}
    for rev in ("A", "B"):
        s_n = out[rev]["vm"]
        f_fail, f_fail_z = STRENGTH / s_n, 0.5 * STRENGTH / s_n
        out[rev]["fail_N"] = [f_fail_z, f_fail]
        print(f"rev {rev}: reaches {STRENGTH:.0f} MPa at {f_fail:.0f} N ({f_fail_z:.0f} N if the peak runs"
              " across the layers)")
        for name, load in loads.items():
            print(f"   {name:12s} {load:6.1f} N -> {s_n * load:6.1f} MPa (strength ratio {STRENGTH / (s_n * load):5.1f})")
    print(f"the tube breaks at {tube['F_break']:.0f} N: the printed mount always fails first,"
          " so a crash costs a cheap part, not a carbon tube")
    out.update(unit_load_N=F, strength_MPa=STRENGTH, tube_break_N=tube["F_break"], E_MPa=E_MPA, nu=NU)
    json.dump(out, open(os.path.join(OUT, "mount_fem.json"), "w"), indent=1)
    print("written results/mount_fem_A.FCStd, mount_fem_B.FCStd, mount_fem.json")


if os.environ.get("FEA_CONVERGE") == "1":    # FEA_CONVERGE=1 fc.sh freecadcmd fea/mount_fem.py
    converge()
else:
    main()
