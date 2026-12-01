"""Draw one round: which item goes to which space, where on the stand top, and its yaw.
Writes usd/rounds/round_<seed>.usda (opens like project3_world.usda) and round_<seed>.json.
Run with any Python that has usd-core:  python tools/draw_round.py --seed 7
"""
import argparse
import json
import random
from pathlib import Path
from pxr import Gf, Sdf, Usd, UsdGeom

ROOT = Path(__file__).resolve().parent.parent
STANDS = {'Space1': (0.700, 5.650), 'Space2': (3.730, 5.500), 'Space3': (3.750, 0.750)}
ITEMS = {'can_slim': 0.0265, 'pet_bottle': 0.0325, 'paper_pack': 0.039}  # footprint radius (m)
HALF_TOP = 0.1025  # stand top half width

parser = argparse.ArgumentParser()
parser.add_argument('--seed', type=int, required=True)
args = parser.parse_args()
rng = random.Random(args.seed)
spaces = list(STANDS)
rng.shuffle(spaces)
plan = []
for (asset, r), space in zip(ITEMS.items(), spaces):
    lim = HALF_TOP - r - 0.010  # keep 10 mm from the stand edge
    dx, dy = rng.uniform(-lim, lim), rng.uniform(-lim, lim)
    yaw = rng.uniform(-180, 180)
    sx, sy = STANDS[space]
    plan.append({'item': asset, 'space': space, 'x_m': round(sx + dx, 4), 'y_m': round(sy + dy, 4), 'yaw_deg': round(yaw, 1)})

out = ROOT / 'usd/rounds'
out.mkdir(exist_ok=True)
stage = Usd.Stage.CreateNew(str(out / f'round_{args.seed:03d}.usda'))
stage.GetRootLayer().subLayerPaths.append('../project3_world.usda')
for i, p in enumerate(plan, 1):
    prim = stage.OverridePrim(f'/World/Project3/Items/Item{i}')
    prim.GetReferences().ClearReferences()
    prim.GetReferences().AddReference(f'../props/{p["item"]}.usda')
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(p['x_m'], p['y_m'], 0.0705))
    x.AddRotateZOp().Set(p['yaw_deg'])
stage.GetRootLayer().Save()
(out / f'round_{args.seed:03d}.json').write_text(json.dumps({'seed': args.seed, 'items': plan}, ensure_ascii=False, indent=2))
for p in plan:
    print(f"{p['item']:<11} -> {p['space']}  ({p['x_m']:.3f}, {p['y_m']:.3f}) m, yaw {p['yaw_deg']:.1f} deg")
