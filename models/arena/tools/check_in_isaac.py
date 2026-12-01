"""Open project3_world.usda in Isaac Sim, run physics for 3 s, render check views and decode the AprilTags.
Run:  ~/isaacsim6_venv/bin/python tools/check_in_isaac.py [--headless]
Writes previews/*.png and prints item drift and the tag IDs seen by OpenCV."""
import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
parser = argparse.ArgumentParser()
parser.add_argument('--headless', action='store_true')
parser.add_argument('--obstacle', choices=['none', 'bypass', 'blocking'], default='none')
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless, 'width': 1280, 'height': 720})
import numpy as np
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from PIL import Image
from pxr import Gf, Usd, UsdGeom

ctx = omni.usd.get_context()
ctx.open_stage(str(ROOT / 'usd/project3_world.usda'))
for _ in range(60):
    app.update()
stage = ctx.get_stage()
stage.GetPrimAtPath('/World/Project3/Obstacles').GetVariantSets().GetVariantSet('obstacle').SetVariantSelection(args.obstacle)
for _ in range(10):
    app.update()
items = [p for p in stage.Traverse() if str(p.GetPath()).startswith('/World/Project3/Items/') and p.GetPath().pathElementCount == 4]
box = stage.GetPrimAtPath('/World/Project3/Obstacles/Box')
if box.IsValid():
    items.append(box)


def pos(prim):
    return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation())


start = {str(p.GetPath()): pos(p) for p in items}
timeline = omni.timeline.get_timeline_interface()
timeline.play()
for _ in range(180):  # about 3 s at 60 Hz
    app.update()
timeline.pause()
for p in items:
    d = pos(p) - start[str(p.GetPath())]
    print(f'DRIFT {p.GetPath()} dx={d[0]*1000:.1f} dy={d[1]*1000:.1f} dz={d[2]*1000:.1f} mm', flush=True)

views = {  # name: (eye, target, resolution)
    'overview': ((2.2, -2.2, 6.5), (2.2, 3.0, 0.0), (1280, 960)),
    'space2_tag22': ((3.73, 5.10, 0.088), (3.73, 5.40, 0.05), (640, 480)),
    'bin_can_tag30': ((0.62, 2.90, 0.16), (0.13, 2.90, 0.10), (640, 480)),
    'space1_items': ((1.10, 5.45, 0.25), (0.70, 5.65, 0.12), (640, 480)),
}
shots = {}
for name, (eye, target, res) in views.items():
    cam = UsdGeom.Camera.Define(stage, f'/World/CheckCams/{name}')
    cam.CreateFocalLengthAttr(14.3 if res[0] == 640 else 18.0)
    cam.CreateHorizontalApertureAttr(20.0); cam.CreateVerticalApertureAttr(20.0 * res[1] / res[0])
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100))
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
    cam.AddTransformOp().Set(m)
    rp = rep.create.render_product(str(cam.GetPath()), res)
    ann = rep.AnnotatorRegistry.get_annotator('rgb'); ann.attach(rp)
    shots[name] = ann
for _ in range(10):
    rep.orchestrator.step(rt_subframes=8)
(ROOT / 'previews').mkdir(exist_ok=True)
import cv2
dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
for name, ann in shots.items():
    img = np.asarray(ann.get_data())[..., :3].astype(np.uint8)
    suffix = '' if args.obstacle == 'none' else f'_{args.obstacle}'
    Image.fromarray(img).save(ROOT / f'previews/isaac_{name}{suffix}.png')
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        _, ids, _ = cv2.aruco.ArucoDetector(dic).detectMarkers(gray)
    else:
        _, ids, _ = cv2.aruco.detectMarkers(gray, dic)
    print(f'TAGS {name}: {None if ids is None else sorted(ids.flatten().tolist())}', flush=True)
app.close()
