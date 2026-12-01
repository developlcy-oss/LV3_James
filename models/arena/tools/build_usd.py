"""Build the Project 3 (recycling sort) USD assets for Isaac Sim.

Units: metres, Z up, kilograms. World origin = centre of the lower-left outer wall pillar,
+X right, +Y up on the common-map drawing (same as Project 2).
Run with any Python that has `usd-core` (pip install usd-core):  python tools/build_usd.py
"""
import math
from pathlib import Path
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ROOT = Path(__file__).resolve().parent.parent
USD = ROOT / 'usd'
MM = 0.001

# ---------------------------------------------------------------- common map (mm)
OUTER = (4464, 6364)              # outside size of the outer frame
OUTER_C = (OUTER[0] - 30, OUTER[1] - 30)  # outer wall centre lines run at x = 0 / 4434 and y = 0 / 6334
INNER_WALLS = [  # name, x1, y1, x2, y2 (centre lines, mm). Ends that touch the frame stop at its centre line.
    ('W1', 0, 4900, 1460, 4900), ('W2', 1460, 5650, 1460, 6334), ('W3', 3000, 4400, 3000, 6334),
    ('W4', 3000, 4400, 3730, 4400), ('W5', 2960, 1500, 4434, 1500), ('W6', 2960, 0, 2960, 800),
    ('W7', 750, 3200, 3000, 3200), ('W8', 2200, 3200, 2200, 4400), ('W9', 1460, 1500, 1460, 3200),
    ('W10', 1460, 1500, 2300, 1500),
]
WALL_T, INNER_H, OUTER_H = 30, 380, 390
STANDS = [('Space1', 21, 700, 5650, 0), ('Space2', 22, 3730, 5500, -90), ('Space3', 23, 3750, 750, 180)]
BINS = [('BinCan', 'can', 225, 2900), ('BinPet', 'pet', 225, 2400), ('BinPaper', 'paper', 225, 1900)]
BIN_TAG = {'can': 30, 'pet': 31, 'paper': 32}
DEFAULT_ITEMS = [('Item1', 'can_slim', 'Space1'), ('Item2', 'pet_bottle', 'Space2'), ('Item3', 'paper_pack', 'Space3')]
OBSTACLES = {'bypass': (2000, 900, 0), 'blocking': (2960, 1150, 90)}  # centre (mm) and yaw (deg); long side along local X
START = (100, 100, 1000, 1000)
ROBOT_START = (550, 550, 0)

COLORS = {'wall': (0.85, 0.85, 0.82), 'floor': (0.55, 0.55, 0.55), 'stand': (0.78, 0.74, 0.66),
          'can': (0.75, 0.77, 0.80), 'can_lid': (0.60, 0.62, 0.65), 'pet': (0.70, 0.85, 0.95),
          'pet_cap': (0.10, 0.35, 0.80), 'paper': (0.96, 0.96, 0.93), 'paper_band': (0.20, 0.55, 0.30),
          'bin_can': (0.55, 0.57, 0.60), 'bin_pet': (0.25, 0.50, 0.85), 'bin_paper': (0.80, 0.65, 0.40),
          'start': (0.30, 0.60, 0.95), 'obstacle': (0.72, 0.55, 0.35)}


def new_stage(path, default):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, '/' + default)
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
    return stage, root


def material(stage, scope, name, rgb, opacity=1.0, roughness=0.6, metallic=0.0):
    mat = UsdShade.Material.Define(stage, f'{scope}/{name}')
    sh = UsdShade.Shader.Define(stage, f'{scope}/{name}/Surface')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
    if opacity < 1:
        sh.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(opacity)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return mat


def physics_material(stage, path, static_f, dynamic_f, restitution=0.0):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(restitution)
    return mat


def bind(prim, mat, purpose=None):
    api = UsdShade.MaterialBindingAPI.Apply(prim)
    if purpose:
        api.Bind(mat, UsdShade.Tokens.weakerThanDescendants, purpose)
    else:
        api.Bind(mat)


def box(stage, path, center, size, mat=None, collide=True):
    """Axis-aligned box from a unit cube (centre and size in metres)."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    if mat:
        bind(cube.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def tag_quad(stage, path, center, normal_axis, tex_rel, side=0.060):
    """Textured AprilTag square (white quiet zone included). normal_axis: '+X' or '-Y' etc. (local).
    UVs are laid out so the image reads correctly when looking at the face against its normal."""
    h = side / 2
    # (right, up) unit vectors seen by a viewer looking at the face
    right = {'+X': (0, 1, 0), '-X': (0, -1, 0), '+Y': (-1, 0, 0), '-Y': (1, 0, 0)}[normal_axis]
    nvec = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0), '-Y': (0, -1, 0)}[normal_axis]
    c, r, u = Gf.Vec3f(*center), Gf.Vec3f(*right), Gf.Vec3f(0, 0, 1)
    pts = [c - r * h - u * h, c + r * h - u * h, c + r * h + u * h, c - r * h + u * h]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([Gf.Vec3f(*nvec)] * 4)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    mat = UsdShade.Material.Define(stage, path + '_Mat')
    reader = UsdShade.Shader.Define(stage, path + '_Mat/St')
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tex = UsdShade.Shader.Define(stage, path + '_Mat/Tex')
    tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(tex_rel)
    tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
    tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
    tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
    surf = UsdShade.Shader.Define(stage, path + '_Mat/Surface')
    surf.CreateIdAttr('UsdPreviewSurface')
    surf.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
    surf.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(1.0)
    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), 'surface')
    bind(mesh.GetPrim(), mat)
    return mesh


def tex_path(tid):
    return f'../../textures/tag36h11_{tid:05d}.png'


# ---------------------------------------------------------------- props
def build_stand():
    stage, root = new_stage(USD / 'props/item_stand.usda', 'ItemStand')
    root.GetPrim().SetDocumentation('Item stand 205 x 205 x 70 mm (static). Origin: bottom centre. Front face (tag) = +X.')
    mat = material(stage, '/ItemStand/Looks', 'Stand', COLORS['stand'])
    pm = physics_material(stage, '/ItemStand/Looks/StandPhysics', 0.6, 0.5)
    body = box(stage, '/ItemStand/Body', (0, 0, 0.035), (0.205, 0.205, 0.070), mat)
    bind(body.GetPrim(), pm, 'physics')
    vs = root.GetPrim().GetVariantSets().AddVariantSet('tagId')
    for tid in (21, 22, 23):
        vs.AddVariant(f'id{tid}')
        vs.SetVariantSelection(f'id{tid}')
        with vs.GetVariantEditContext():
            tag_quad(stage, '/ItemStand/Tag', (0.1025 + 0.0005, 0, 0.035), '+X', tex_path(tid))
    vs.AddVariant('none')
    vs.SetVariantSelection('id21')
    stage.GetRootLayer().Save()


def build_bin():
    stage, root = new_stage(USD / 'props/recycle_bin.usda', 'RecycleBin')
    root.GetPrim().SetDocumentation(
        'Sorting bin: outside 196 (X, depth) x 246 (Y, width) mm, walls/floor 3 mm, back and side walls 160 mm, '
        'front lip 25 mm on the +X side. Origin: bottom centre. Tag on the inner back wall, centre 100 mm high.')
    pm = physics_material(stage, '/RecycleBin/Looks/BinPhysics', 0.5, 0.4)
    D, Wd, T, H, HF = 0.196, 0.246, 0.003, 0.160, 0.025
    parts = {
        'Floor': ((0, 0, T / 2), (D, Wd, T)),
        'Back': ((-D / 2 + T / 2, 0, H / 2), (T, Wd, H)),
        'Left': ((0, Wd / 2 - T / 2, H / 2), (D, T, H)),
        'Right': ((0, -Wd / 2 + T / 2, H / 2), (D, T, H)),
        'FrontLip': ((D / 2 - T / 2, 0, HF / 2), (T, Wd - 2 * T, HF)),
    }
    vs = root.GetPrim().GetVariantSets().AddVariantSet('binType')
    for kind in ('can', 'pet', 'paper'):
        vs.AddVariant(kind)
        vs.SetVariantSelection(kind)
        with vs.GetVariantEditContext():
            mat = material(stage, '/RecycleBin/Looks', 'Shell_' + kind, COLORS['bin_' + kind])
            for name, (c, s) in parts.items():
                prim = stage.OverridePrim(f'/RecycleBin/{name}')
                bind(prim, mat)
            tag_quad(stage, '/RecycleBin/Tag', (-D / 2 + T + 0.0005, 0, 0.100), '+X', tex_path(BIN_TAG[kind]))
    vs.SetVariantSelection('can')
    for name, (c, s) in parts.items():
        b = box(stage, f'/RecycleBin/{name}', c, s)
        bind(b.GetPrim(), pm, 'physics')
    stage.GetRootLayer().Save()


def rigid_root(stage, root, mass):
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(mass)


def build_can():
    stage, root = new_stage(USD / 'props/can_slim.usda', 'CanSlim')
    root.GetPrim().SetDocumentation('Empty slim can, 250 mL class: diameter 53 mm, height 134 mm, about 11 g. Origin: bottom centre.')
    rigid_root(stage, root, 0.011)
    pm = physics_material(stage, '/CanSlim/Looks/CanPhysics', 0.5, 0.4)
    body = UsdGeom.Cylinder.Define(stage, '/CanSlim/Body')
    body.CreateRadiusAttr(0.0265); body.CreateHeightAttr(0.134); body.CreateAxisAttr('Z')
    body.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.067))
    bind(body.GetPrim(), material(stage, '/CanSlim/Looks', 'Aluminium', COLORS['can'], roughness=0.3, metallic=0.8))
    UsdPhysics.CollisionAPI.Apply(body.GetPrim())
    bind(body.GetPrim(), pm, 'physics')
    stage.GetRootLayer().Save()


def revolve(profile, n=48):
    """profile: list of (radius, z) from bottom to top; returns points, counts, indices (closed ends)."""
    pts, counts, idx = [], [], []
    for r, z in profile:
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append(Gf.Vec3f(r * math.cos(a), r * math.sin(a), z))
    rings = len(profile)
    for i in range(rings - 1):
        for k in range(n):
            a, b = i * n + k, i * n + (k + 1) % n
            counts.append(4); idx += [a, b, b + n, a + n]
    bottom = len(pts); pts.append(Gf.Vec3f(0, 0, profile[0][1]))
    top = len(pts); pts.append(Gf.Vec3f(0, 0, profile[-1][1]))
    for k in range(n):
        counts.append(3); idx += [bottom, (k + 1) % n, k]
        base = (rings - 1) * n
        counts.append(3); idx += [top, base + k, base + (k + 1) % n]
    return pts, counts, idx


def build_pet():
    stage, root = new_stage(USD / 'props/pet_bottle.usda', 'PetBottle')
    root.GetPrim().SetDocumentation('Empty 500 mL PET bottle: body diameter 65 mm, height 210 mm, neck diameter 28 mm '
                                    '(grasp the neck), about 15 g. Origin: bottom centre.')
    rigid_root(stage, root, 0.015)
    pm = physics_material(stage, '/PetBottle/Looks/PetPhysics', 0.5, 0.4)
    profile = [(0.0300, 0.0), (0.0325, 0.006), (0.0325, 0.140), (0.0220, 0.160), (0.0140, 0.175),
               (0.0140, 0.192), (0.0150, 0.192), (0.0150, 0.210)]
    pts, counts, idx = revolve(profile)
    mesh = UsdGeom.Mesh.Define(stage, '/PetBottle/Body')
    mesh.CreatePointsAttr(pts); mesh.CreateFaceVertexCountsAttr(counts); mesh.CreateFaceVertexIndicesAttr(idx)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    bind(mesh.GetPrim(), material(stage, '/PetBottle/Looks', 'Plastic', COLORS['pet'], opacity=0.55, roughness=0.15))
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('convexDecomposition')
    bind(mesh.GetPrim(), pm, 'physics')
    cap = UsdGeom.Cylinder.Define(stage, '/PetBottle/CapLook')  # visual only, inside the collision shape
    cap.CreateRadiusAttr(0.0152); cap.CreateHeightAttr(0.017); cap.CreateAxisAttr('Z')
    cap.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.2015))
    bind(cap.GetPrim(), material(stage, '/PetBottle/Looks', 'Cap', COLORS['pet_cap']))
    stage.GetRootLayer().Save()


def build_paper():
    stage, root = new_stage(USD / 'props/paper_pack.usda', 'PaperPack')
    root.GetPrim().SetDocumentation('Empty 200 mL paper carton: 55 x 55 x 95 mm body, about 10 g. Origin: bottom centre.')
    rigid_root(stage, root, 0.010)
    pm = physics_material(stage, '/PaperPack/Looks/PaperPhysics', 0.6, 0.5)
    body = box(stage, '/PaperPack/Body', (0, 0, 0.0475), (0.055, 0.055, 0.095),
               material(stage, '/PaperPack/Looks', 'Paper', COLORS['paper'], roughness=0.8))
    bind(body.GetPrim(), pm, 'physics')
    box(stage, '/PaperPack/Band', (0, 0, 0.060), (0.0556, 0.0556, 0.020),
        material(stage, '/PaperPack/Looks', 'Band', COLORS['paper_band']), collide=False)
    stage.GetRootLayer().Save()


def build_obstacle():
    stage, root = new_stage(USD / 'props/obstacle_box.usda', 'ObstacleBox')
    root.GetPrim().SetDocumentation('Obstacle for the Nav test: cardboard box 300 (X) x 200 (Y) x 200 (Z) mm, about 0.3 kg, '
                                    'not fixed to the floor. Origin: bottom centre.')
    rigid_root(stage, root, 0.3)
    pm = physics_material(stage, '/ObstacleBox/Looks/BoxPhysics', 0.6, 0.5)
    body = box(stage, '/ObstacleBox/Body', (0, 0, 0.100), (0.300, 0.200, 0.200),
               material(stage, '/ObstacleBox/Looks', 'Cardboard', COLORS['obstacle'], roughness=0.9))
    bind(body.GetPrim(), pm, 'physics')
    stage.GetRootLayer().Save()


def build_tag():
    stage, root = new_stage(USD / 'props/apriltag_60mm.usda', 'AprilTag60mm')
    root.GetPrim().SetDocumentation('tag36h11, 48 mm black square, 60 mm with white border. Visual only. Face = +X, origin = tag centre.')
    vs = root.GetPrim().GetVariantSets().AddVariantSet('tagId')
    for tid in (21, 22, 23, 30, 31, 32):
        vs.AddVariant(f'id{tid}')
        vs.SetVariantSelection(f'id{tid}')
        with vs.GetVariantEditContext():
            tag_quad(stage, '/AprilTag60mm/Tag', (0, 0, 0), '+X', tex_path(tid))
    vs.SetVariantSelection('id21')
    stage.GetRootLayer().Save()


# ---------------------------------------------------------------- arena and layout
def build_arena():
    stage, root = new_stage(USD / 'arena/common_map.usda', 'CommonMap')
    root.GetPrim().SetDocumentation('Project 3 common map: floor, outer frame and fixed inner walls W1-W10 (static colliders).')
    wall_mat = material(stage, '/CommonMap/Looks', 'Wall', COLORS['wall'])
    floor_mat = material(stage, '/CommonMap/Looks', 'Floor', COLORS['floor'], roughness=0.9)
    wall_pm = physics_material(stage, '/CommonMap/Looks/WallPhysics', 0.5, 0.4)
    floor_pm = physics_material(stage, '/CommonMap/Looks/FloorPhysics', 0.8, 0.7)
    fx, fy = OUTER_C[0] * MM, OUTER_C[1] * MM
    floor = box(stage, '/CommonMap/Floor', (fx / 2, fy / 2, -0.01), (fx + 1.0, fy + 1.0, 0.02), floor_mat)
    bind(floor.GetPrim(), floor_pm, 'physics')
    UsdGeom.Scope.Define(stage, '/CommonMap/OuterWalls'); UsdGeom.Scope.Define(stage, '/CommonMap/InnerWalls')
    t, ho = WALL_T * MM, OUTER_H * MM
    outer = {'South': ((fx / 2, 0, ho / 2), (fx + t, t, ho)), 'North': ((fx / 2, fy, ho / 2), (fx + t, t, ho)),
             'West': ((0, fy / 2, ho / 2), (t, fy + t, ho)), 'East': ((fx, fy / 2, ho / 2), (t, fy + t, ho))}
    for name, (c, s) in outer.items():
        bind(box(stage, f'/CommonMap/OuterWalls/{name}', c, s, wall_mat).GetPrim(), wall_pm, 'physics')
    hi = INNER_H * MM
    for name, x1, y1, x2, y2 in INNER_WALLS:
        cx, cy = (x1 + x2) / 2 * MM, (y1 + y2) / 2 * MM
        lx, ly = abs(x2 - x1) * MM + t, abs(y2 - y1) * MM + t
        b = box(stage, f'/CommonMap/InnerWalls/{name}', (cx, cy, hi / 2), (lx, ly, hi), wall_mat)
        b.GetPrim().SetDocumentation(f'{name}: ({x1}, {y1}) -> ({x2}, {y2}) mm centre line')
        bind(b.GetPrim(), wall_pm, 'physics')
    x0, y0, x1, y1 = (v * MM for v in START)
    box(stage, '/CommonMap/StartZone', ((x0 + x1) / 2, (y0 + y1) / 2, 0.0005), (x1 - x0, y1 - y0, 0.001),
        material(stage, '/CommonMap/Looks', 'StartZone', COLORS['start'], opacity=0.35), collide=False)
    stage.GetRootLayer().Save()


def place(stage, path, ref, xyz_mm, yaw_deg=0.0, variants=None):
    prim = stage.DefinePrim(path, 'Xform')
    prim.GetReferences().AddReference(ref)
    x = UsdGeom.Xformable(prim)
    x.AddTranslateOp().Set(Gf.Vec3d(*(v * MM for v in xyz_mm)))
    x.AddRotateZOp().Set(yaw_deg)
    for vset, sel in (variants or {}).items():
        prim.GetVariantSets().GetVariantSet(vset).SetVariantSelection(sel)
    return prim


def build_layout():
    stage = Usd.Stage.CreateNew(str(USD / 'project3_layout.usda'))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0); UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, '/Project3'); stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetDocumentation('Common map + stands + bins + items. No physics scene or lights: reference this '
                                    'into a stage that already has them (see project3_world.usda and sim/project3_scene.py).')
    place(stage, '/Project3/CommonMap', './arena/common_map.usda', (0, 0, 0))
    UsdGeom.Scope.Define(stage, '/Project3/Stands'); UsdGeom.Scope.Define(stage, '/Project3/Bins')
    UsdGeom.Scope.Define(stage, '/Project3/Items')
    centres = {}
    for name, tid, x, y, yaw in STANDS:
        place(stage, f'/Project3/Stands/{name}', './props/item_stand.usda', (x, y, 0), yaw, {'tagId': f'id{tid}'})
        centres[name] = (x, y)
    for name, kind, x, y in BINS:
        place(stage, f'/Project3/Bins/{name}', './props/recycle_bin.usda', (x, y, 0), 0, {'binType': kind})
    for name, asset, space in DEFAULT_ITEMS:
        x, y = centres[space]
        place(stage, f'/Project3/Items/{name}', f'./props/{asset}.usda', (x, y, 70.5))
    obs = UsdGeom.Xform.Define(stage, '/Project3/Obstacles')
    obs.GetPrim().SetDocumentation("Variant 'obstacle': none (default, full-process rounds), bypass (2000, 900) mm, "
                                   "blocking (2960, 1150) mm across the Space 3 entrance.")
    vs = obs.GetPrim().GetVariantSets().AddVariantSet('obstacle')
    vs.AddVariant('none')
    for name, (x, y, yaw) in OBSTACLES.items():
        vs.AddVariant(name)
        vs.SetVariantSelection(name)
        with vs.GetVariantEditContext():
            place(stage, '/Project3/Obstacles/Box', './props/obstacle_box.usda', (x, y, 0.5), yaw)
    vs.SetVariantSelection('none')
    marker = UsdGeom.Xform.Define(stage, '/Project3/RobotStart')
    marker.GetPrim().SetDocumentation('Robot start pose: base_footprint at (0.55, 0.55, 0), facing +X.')
    marker.AddTranslateOp().Set(Gf.Vec3d(*(v * MM for v in ROBOT_START)))
    stage.GetRootLayer().Save()


def build_world():
    stage = Usd.Stage.CreateNew(str(USD / 'project3_world.usda'))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0); UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, '/World'); stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, '/World/Physics')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); scene.CreateGravityMagnitudeAttr(9.81)
    from pxr import UsdLux
    UsdLux.DomeLight.Define(stage, '/World/DomeLight').CreateIntensityAttr(800)
    sun = UsdLux.DistantLight.Define(stage, '/World/SunLight'); sun.CreateIntensityAttr(1500)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(-35, 20, 0))
    place(stage, '/World/Project3', './project3_layout.usda', (0, 0, 0))
    stage.GetRootLayer().Save()


if __name__ == '__main__':
    for sub in ('props', 'arena'):
        (USD / sub).mkdir(parents=True, exist_ok=True)
    for f in list(USD.rglob('*.usda')):
        f.unlink()
    for step in (build_stand, build_bin, build_can, build_pet, build_paper, build_obstacle, build_tag, build_arena, build_layout, build_world):
        step()
        print('built', step.__name__)
