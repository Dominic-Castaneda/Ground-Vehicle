#!/usr/bin/env python3
"""Writes worlds/lab.sdf, worlds/lab.json (footprints, for plots and clearances) and the textures.
    python make_world.py PACKAGE_DIR
Metres. The room is 9 x 6, corner at (0, 0)."""
import json, math, os, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

PKG = sys.argv[1]
MAT = f"{PKG}/materials"
rng = np.random.default_rng(4)
os.makedirs(MAT, exist_ok=True)

# ---------------------------------------------------------------- textures
def blur_noise(n, r, amp):
    im = Image.fromarray((rng.random((n, n))*255).astype("uint8")).filter(ImageFilter.GaussianBlur(r))
    a = np.asarray(im, float); a = (a-a.mean())/(a.std()+1e-9)
    return a*amp

def floor():
    n, w, h = 2048, 9.0, 6.0
    a = 158 + blur_noise(n, 60, 4) + blur_noise(n, 9, 2.2) + rng.normal(0, 2.2, (n, n))
    im = Image.fromarray(np.stack([a*.985, a, a*1.02], -1).clip(0, 255).astype("uint8"))
    d = ImageDraw.Draw(im)
    for i in range(1, 9):
        d.line([(i/w*n, 0), (i/w*n, n)], fill=(133, 136, 140), width=3)
    for i in range(1, 6):
        d.line([(0, i/h*n), (n, i/h*n)], fill=(133, 136, 140), width=4)
    im.save(f"{MAT}/floor.png")

def wood():
    n = 512; y = np.arange(n)
    a = np.zeros((n, n, 3))
    for k in range(6):
        t = np.sin(y[:, None]/(3.0+k) + 3*np.sin(np.arange(n)[None]/140.0 + k))*3 + rng.normal(0, 2, (n, n))
        s = slice(k*n//6, (k+1)*n//6); base = np.array([196, 158, 112]) + rng.normal(0, 6)
        a[s] = base + t[s][..., None]
    Image.fromarray(a.clip(0, 255).astype("uint8")).save(f"{MAT}/wood.png")

def cardboard():
    n = 512; a = np.array([188, 146, 98]) + (blur_noise(n, 12, 4) + rng.normal(0, 2, (n, n)))[..., None]
    im = Image.fromarray(a.clip(0, 255).astype("uint8")); d = ImageDraw.Draw(im)
    d.rectangle([0, 228, n, 284], fill=(206, 176, 128)); d.line([(0, 256), (n, 256)], fill=(150, 116, 76), width=3)
    d.rectangle([330, 330, 460, 430], fill=(236, 234, 228))
    for i in range(16):
        d.rectangle([345+i*6, 345, 345+i*6+int(rng.integers(1, 5)), 395], fill=(30, 30, 30))
    im.save(f"{MAT}/cardboard.png")

def hazard():
    im = Image.new("RGB", (256, 256), (236, 186, 20)); d = ImageDraw.Draw(im)
    for k in range(-4, 8, 2):
        d.polygon([(k*64, 256), (k*64+64, 256), (k*64+320, 0), (k*64+256, 0)], fill=(28, 28, 30))
    im.save(f"{MAT}/hazard.png")

def pad(name, color, kind):
    n = 512; im = Image.new("RGB", (n, n), color); d = ImageDraw.Draw(im)
    d.rectangle([18, 18, n-18, n-18], outline=(245, 245, 245), width=16)
    if kind == "goal":
        for r, c in ((170, (245, 245, 245)), (120, color), (70, (245, 245, 245))):
            d.ellipse([n/2-r, n/2-r, n/2+r, n/2+r], fill=c)
    else:
        d.polygon([(380, 256), (220, 150), (220, 215), (130, 215), (130, 297), (220, 297), (220, 362)], fill=(245, 245, 245))
    im.save(f"{MAT}/{name}.png")

floor(); wood(); cardboard(); hazard(); pad("goal", (22, 128, 78), "goal"); pad("home", (28, 92, 170), "home")

# ---------------------------------------------------------------- sdf helpers
prints = []           # footprints at lidar height, for the plots
def tex(name, rough=.75, metal=0.0):
    return (f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>model://ground_vehicle_sim/materials/{name}.png</albedo_map>"
            f"<roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr></material>")
def col(r, g, b, rough=.6, metal=0.0, a=1):
    return (f"<material><ambient>{r} {g} {b} {a}</ambient><diffuse>{r} {g} {b} {a}</diffuse><specular>.3 .3 .3 1</specular>"
            f"<pbr><metal><roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr></material>")
def geom(g):
    k, v = g
    if k == "box": return f"<box><size>{v[0]} {v[1]} {v[2]}</size></box>"
    if k == "cyl": return f"<cylinder><radius>{v[0]}</radius><length>{v[1]}</length></cylinder>"
    if k == "cone": return f"<cone><radius>{v[0]}</radius><length>{v[1]}</length></cone>"
    if k == "cap": return f"<capsule><radius>{v[0]}</radius><length>{v[1]}</length></capsule>"
    if k == "ell": return f"<ellipsoid><radii>{v[0]} {v[1]} {v[2]}</radii></ellipsoid>"
def model(name, x, y, yaw, parts, z=0.0, static=True):
    """parts: (geometry, (x, y, z, roll, pitch, yaw), material, solid)"""
    o = f'<model name="{name}"><static>{str(static).lower()}</static><pose>{x} {y} {z} 0 0 {yaw}</pose><link name="link">'
    for i, (g, p, m, solid) in enumerate(parts):
        p = " ".join(str(round(v, 4)) for v in p)
        o += f'<visual name="v{i}"><pose>{p}</pose><geometry>{geom(g)}</geometry>{m}</visual>'
        if solid:
            o += f'<collision name="c{i}"><pose>{p}</pose><geometry>{geom(g)}</geometry></collision>'
    return o + "</link></model>\n"
def note(name, x, y, yaw, w, d, kind="furniture"):
    prints.append(dict(name=name, x=x, y=y, yaw=yaw, w=w, d=d, kind=kind))
def B(w, d, h, x=0, y=0, z=None, m="", solid=True, yaw=0):
    return (("box", (w, d, h)), (x, y, h/2 if z is None else z, 0, 0, yaw), m, solid)

WALL, SKIRT, TRIM = col(.86, .87, .87, .9), col(.16, .27, .40, .8), col(.93, .94, .95, .7)
STEEL, DARK, WHITE = col(.62, .64, .67, .35, .6), col(.13, .14, .16, .6), col(.88, .89, .90, .5)
BLUE, RED, ORANGE = col(.10, .30, .58, .5), col(.70, .12, .10, .5), col(.95, .36, .05, .6)
GREEN, WOOD, CARD = col(.12, .42, .20, .8), tex("wood", .6), tex("cardboard", .9)
out = []

def wall(name, x0, y0, x1, y1, h=1.05, t=.1):
    w, d = max(x1-x0, t), max(y1-y0, t); x, y = (x0+x1)/2, (y0+y1)/2
    out.append(model(name, x, y, 0, [B(w, d, h, m=WALL), B(w+.012, d+.012, .10, m=SKIRT, solid=False),
                                     B(w+.02, d+.02, .03, z=h+.01, m=TRIM, solid=False)]))
    note(name, x, y, 0, w, d, "wall")
wall("wall_south", -.1, -.05, 9.1, -.05); wall("wall_north", -.1, 6.05, 9.1, 6.05)
wall("wall_west", -.05, 0, -.05, 6); wall("wall_east", 9.05, 0, 9.05, 6)
wall("wall_mid_a", 5.0, 0, 5.0, 1.10); wall("wall_mid_b", 5.0, 2.10, 5.0, 6.0)
for i, y in enumerate((1.10, 2.10)):          # door frame
    out.append(model(f"door_post_{i}", 5.0, y, 0, [B(.16, .05, 1.35, m=BLUE)])); note(f"door_post_{i}", 5.0, y, 0, .16, .05, "wall")
out.append(model("door_head", 5.0, 1.6, 0, [B(.16, 1.05, .07, z=1.385, m=BLUE)]))

def bench(name, x, y, yaw, w, d, h=.75, stuff=()):
    p = [B(w-.08, d-.10, h-.12, z=(h-.12)/2+.06, m=DARK), B(w, d, .04, z=h-.02, m=WOOD)]
    n = max(2, int(w/.45))
    for k in range(n):
        for z in (.2, .42, .6):
            p.append(B((w-.16)/n-.02, .012, .18 if z > .15 else .1, x=-(w-.16)/2+(k+.5)*(w-.16)/n, y=-(d-.10)/2-.005, z=z, m=STEEL, solid=False))
    out.append(model(name, x, y, yaw, p+list(stuff))); note(name, x, y, yaw, w-.08, d-.10)
def crate(w, d, h, x, y, z0, m, yaw=0):
    return B(w, d, h, x, y, z0+h/2, m, False, yaw)
bench("island_bench", 2.45, 2.95, 0, 1.9, .85, stuff=[
    crate(.36, .05, .24, -.55, .1, .80, DARK), crate(.05, .05, .06, -.55, .12, .75, DARK), crate(.38, .14, .02, -.55, -.12, .75, WHITE),
    crate(.30, .22, .13, .1, .05, .75, BLUE), crate(.22, .16, .10, .55, -.08, .75, ORANGE), crate(.16, .16, .16, .72, .18, .75, WHITE)])
bench("north_bench", 2.7, 5.68, 0, 2.6, .6, stuff=[
    crate(.5, .06, .32, .75, .08, .83, DARK), crate(.3, .25, .25, 0, 0, .75, STEEL), crate(.35, .25, .12, -.7, .02, .75, RED),
    crate(.2, .2, .3, -1.05, .02, .75, WHITE)])

def cabinet(name, x, y, yaw, w, d, h, m):
    p = [B(w, d, h, m=m)]
    for k in range(3):
        p += [B(w-.05, .012, h/3-.03, y=-d/2-.004, z=(k+.5)*h/3, m=m, solid=False), B(.14, .02, .015, y=-d/2-.018, z=(k+.8)*h/3, m=STEEL, solid=False)]
    out.append(model(name, x, y, yaw, p)); note(name, x, y, yaw, w, d)
cabinet("tool_chest_a", .30, 2.9, math.pi/2, .75, .5, .95, RED)
cabinet("tool_chest_b", .30, 2.05, math.pi/2, .75, .5, .95, BLUE)

def cone(name, x, y):
    out.append(model(name, x, y, 0, [B(.26, .26, .025, m=ORANGE), (("cone", (.10, .42)), (0, 0, .235, 0, 0, 0), ORANGE, True),
        (("cyl", (.062, .06)), (0, 0, .21, 0, 0, 0), WHITE, False)]))
    note(name, x, y, 0, .15, .15, "round")
cone("cone_a", 3.45, 1.15); cone("cone_b", 3.95, .75)

def round_thing(name, x, y, r, h, m, extra=()):
    out.append(model(name, x, y, 0, [(("cyl", (r, h)), (0, 0, h/2, 0, 0, 0), m, True)]+list(extra))); note(name, x, y, 0, 2*r, 2*r, "round")
leaves = [(("ell", (.05, .16, .05)), (.10*math.cos(a), .10*math.sin(a), .52+.05*(i % 3), .5, 0, a+1.57), GREEN, False) for i, a in enumerate(np.linspace(0, 6.28, 10)[:-1])]
leaves += [(("ell", (.12, .12, .16)), (0, 0, .58, 0, 0, 0), GREEN, False)]
round_thing("plant_a", .4, .45, .16, .36, WHITE, leaves); round_thing("plant_b", 5.35, 5.6, .16, .36, WHITE, leaves)
round_thing("bin", 4.65, 5.65, .17, .55, DARK); round_thing("drum_a", 8.55, .5, .28, .85, BLUE); round_thing("drum_b", 7.92, .42, .28, .85, RED)

# test cell in the south of the lab: table, robot arm shape, fence
out.append(model("machine", 1.9, .75, 0, [B(1.3, .8, .7, m=col(.80, .82, .84, .5)), B(1.34, .84, .05, z=.72, m=DARK),
    (("cyl", (.11, .16)), (-.2, 0, .82, 0, 0, 0), ORANGE, False), (("cap", (.06, .32)), (-.2, 0, 1.06, 0, .35, 0), ORANGE, False),
    (("cap", (.05, .34)), (.02, 0, 1.24, 0, 1.75, 0), ORANGE, False), (("cyl", (.03, .12)), (.24, 0, 1.17, 0, .1, 0), DARK, False),
    B(.3, .02, .3, x=.35, y=-.0, z=.95, m=WHITE, solid=False), B(.45, .3, .06, x=.35, y=.2, z=.77, m=STEEL, solid=False)]))
note("machine", 1.9, .75, 0, 1.3, .8)

def shelf(name, x, y, yaw, w=1.5, d=.5, h=1.45):
    k = round(w/.48)                                 # boxes on the lowest shelf, what the lidar sees
    p = [B((w-.06)/k-.01, d-.06, .30, x=-(w-.06)/2+(i+.5)*(w-.06)/k, z=.17, m=CARD) for i in range(k)]
    for sx in (-1, 1):
        for sy in (-1, 1): p.append(B(.05, .05, h, sx*(w/2-.025), sy*(d/2-.025), m=BLUE))
    for z in (.38, .74, 1.10, 1.42): p.append(B(w, d, .03, z=z, m=ORANGE, solid=False))
    for lv, z0 in enumerate((.395, .755, 1.115)):
        x0 = -w/2+.08
        while x0 < w/2-.3:
            bw = float(rng.uniform(.2, .36)); bh = float(rng.uniform(.15, .28))
            p.append(crate(bw, d-.12, bh, x0+bw/2, 0, z0, CARD if rng.random() < .7 else (WHITE if rng.random() < .5 else BLUE))); x0 += bw+.04
    out.append(model(name, x, y, yaw, p)); note(name, x, y, yaw, w, d)
shelf("shelf_a", 8.68, 1.75, -math.pi/2); shelf("shelf_b", 8.68, 3.35, -math.pi/2); shelf("shelf_c", 6.15, 5.65, 0, w=1.0)

def pallet(name, x, y, yaw):
    p = [B(.9, .75, .03, z=.115, m=WOOD)] + [B(.1, .75, .1, x=sx*.38, z=.05, m=WOOD) for sx in (-1, 0, 1)]
    for i, (cx, cy) in enumerate(((-.22, -.18), (.22, -.18), (-.22, .18), (.22, .18))):
        p.append(B(.42, .34, .36, cx, cy, .13+.18, CARD))
        if i != 1: p.append(B(.40, .33, .3, cx, cy, .13+.36+.15, CARD))
    out.append(model(name, x, y, yaw, p)); note(name, x, y, yaw, .9, .75)
pallet("pallet_a", 5.75, 3.85, .06)
pallet("pallet_b", 6.35, .55, math.pi/2+.05)

# floor marks: only paint, the vehicle does not use them
flat = lambda w, d, t, z=.0012: (("box", (w, d, .002)), (0, 0, z, 0, 0, 0), t, False)
HAZ = tex("hazard", .7)
START, GOAL = (.75, 4.75, 0.0), (7.55, 4.75, math.radians(52))
out.append(model("home_pad", *START[:2], math.pi/2, [flat(.46, .62, tex("home", .7))]))
out.append(model("goal_pad", *GOAL[:2], 0, [flat(.62, .62, tex("goal", .7))]))
out.append(model("door_mark", 5.0, 1.6, 0, [flat(.12, .95, HAZ, .0015)]))

# things the tests put in the way; parked far outside until needed
def movable(name, i, parts): out.append(model(name, -30-3*i, -30, 0, parts))
movable("box_a", 0, [B(.38, .30, .32, m=CARD)])
movable("box_b", 1, [B(.30, .30, .34, m=CARD)])
movable("tote", 2, [B(.46, .32, .28, m=BLUE), B(.49, .35, .035, z=.29, m=DARK)])
movable("barrier", 3, [B(1.0, .10, .55, m=HAZ), B(.08, .42, .05, -.42, m=DARK), B(.08, .42, .05, .42, m=DARK)])
SKIN, HAIR, SHIRT, PANTS = col(.80, .60, .47, .8), col(.16, .10, .07, .9), col(.13, .36, .58, .9), col(.17, .19, .25, .9)
def limb(a, b, r, m, solid=False):
    a, b = np.array(a, float), np.array(b, float); d = b-a; L = np.linalg.norm(d)
    pitch = math.atan2(math.hypot(d[0], d[1]), d[2]); yaw = math.atan2(d[1], d[0]); c = (a+b)/2
    return (("cap", (r, L)), (*c, 0, pitch, yaw), m, solid)
movable("person", 4, [
    limb((.24, .09, .10), (.10, .09, .48), .052, PANTS, True), limb((.10, .09, .48), (0, .08, .88), .070, PANTS),
    limb((-.27, -.09, .13), (-.05, -.09, .48), .052, PANTS, True), limb((-.05, -.09, .48), (0, -.08, .88), .070, PANTS),
    (("ell", (.14, .052, .045)), (.29, .09, .045, 0, 0, 0), DARK, True), (("ell", (.14, .052, .045)), (-.23, -.09, .062, 0, .35, 0), DARK, True),
    (("ell", (.125, .18, .13)), (0, 0, .92, 0, 0, 0), PANTS, False), limb((0, 0, .98), (.02, 0, 1.28), .135, SHIRT),
    (("ell", (.13, .205, .12)), (.02, 0, 1.33, 0, 0, 0), SHIRT, False),
    limb((.02, .21, 1.36), (-.12, .25, 1.10), .048, SHIRT), limb((-.12, .25, 1.10), (-.06, .24, .86), .036, SKIN),
    limb((.02, -.21, 1.36), (.12, -.25, 1.10), .048, SHIRT), limb((.12, -.25, 1.10), (.28, -.23, .95), .036, SKIN),
    limb((.03, 0, 1.42), (.04, 0, 1.53), .05, SKIN), (("ell", (.095, .078, .12)), (.05, 0, 1.63, 0, 0, 0), SKIN, False),
    (("ell", (.10, .085, .09)), (.035, 0, 1.69, 0, 0, 0), HAIR, False)])

def overlay(f, name, title, x, y, w, h, extra=""):
    return (f'<plugin filename="{f}" name="{name}"><gz-gui><title>{title}</title><property type="bool" key="showTitleBar">false</property>'
            f'<property type="bool" key="resizable">false</property><property type="double" key="height">{h}</property><property type="double" key="width">{w}</property>'
            f'<property type="double" key="z">1</property><property type="string" key="state">floating</property>'
            f'<anchors target="3D View"><line own="{x}" target="{x}"/><line own="{y}" target="{y}"/></anchors></gz-gui>{extra}</plugin>')
hidden = lambda f, n: (f'<plugin filename="{f}" name="{n}"><gz-gui><property key="state" type="string">floating</property><property key="width" type="double">5</property>'
    '<property key="height" type="double">5</property><property key="showTitleBar" type="bool">false</property><property key="resizable" type="bool">false</property></gz-gui></plugin>')
GUI = ('<gui fullscreen="0"><plugin filename="MinimalScene" name="3D View"><gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property>'
    '<property type="string" key="state">docked</property></gz-gui><engine>ogre2</engine><scene>scene</scene><ambient_light>.82 .83 .85</ambient_light>'
    '<background_color>.90 .92 .94</background_color><camera_pose>0.35 3.25 1.75 0 0.62 0.52</camera_pose></plugin>'
    + hidden("GzSceneManager", "Scene Manager") + hidden("InteractiveViewControl", "Interactive view control") + hidden("CameraTracking", "Camera Tracking")
    + hidden("EntityContextMenuPlugin", "Entity context menu")
    + overlay("WorldControl", "World control", "World control", "left", "bottom", 121, 72, "<play_pause>true</play_pause><step>true</step><start_paused>false</start_paused>")
    + overlay("WorldStats", "World stats", "World stats", "right", "bottom", 290, 110, "<sim_time>true</sim_time><real_time>true</real_time><real_time_factor>true</real_time_factor><iterations>true</iterations>")
    + '</gui>')

sun = lambda n, x, y, z, i, s: (f'<light name="{n}" type="directional"><pose>0 0 6 0 0 0</pose><cast_shadows>{s}</cast_shadows><intensity>{i}</intensity>'
    f'<diffuse>1 .98 .94 1</diffuse><specular>.3 .3 .3 1</specular><direction>{x} {y} {z}</direction></light>')
sdf = f"""<?xml version="1.0"?>
<!-- written by scripts/make_world.py -->
<sdf version="1.10"><world name="lab">
<physics name="p" type="ode"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
<plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader"><module_name>people</module_name></plugin>
{GUI}
<scene><ambient>.82 .83 .85 1</ambient><background>.90 .92 .94 1</background><shadows>true</shadows><grid>false</grid></scene>
{sun("key", -.22, .26, -1, 1.05, "true")}{sun("fill", .5, -.4, -.8, .28, "false")}
<model name="floor"><static>true</static><link name="link">
<collision name="c"><geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry></collision>
<visual name="v"><pose>4.5 3 -.01 0 0 0</pose><geometry><box><size>9.2 6.2 .02</size></box></geometry>{tex("floor", .55)}</visual></link></model>
<!-- FILM -->
{"".join(out)}</world></sdf>
"""
os.makedirs(f"{PKG}/worlds", exist_ok=True)
open(f"{PKG}/worlds/lab.sdf", "w").write(sdf)
# the way the person walks while pushing the vehicle (hand-drawn lines, only the teaching runs use them)
TO_DOOR = [[.75, 4.75], [1.5, 4.74], [2.5, 4.62], [3.4, 4.45], [3.95, 3.95], [4.05, 3.2], [4.02, 2.35], [4.35, 1.75], [5.0, 1.58], [5.75, 1.62]]
ROUTES = dict(
    storeroom=TO_DOOR+[[6.5, 1.85], [6.95, 2.5], [6.98, 3.4], [7.10, 4.15], [7.55, 4.75]],
    drums=TO_DOOR+[[6.5, 1.68], [7.1, 1.62], [7.6, 1.50]],
    robot_table=[[.75, 4.75], [1.08, 4.63], [1.2, 4.2], [1.07, 3.5], [1.04, 2.6], [1.2, 2.05], [1.7, 1.82], [2.3, 1.80], [2.9, 1.80]])
json.dump(dict(size=[9, 6], start=START, prints=prints, routes=ROUTES,
    movable=dict(box_a=[.38, .30], box_b=[.30, .30], tote=[.46, .32], barrier=[1.0, .10], person=[.35, .30])),
    open(f"{PKG}/worlds/lab.json", "w"), indent=1)
