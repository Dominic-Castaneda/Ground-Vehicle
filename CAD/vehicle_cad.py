"""Route-Learning Ground Vehicle: CAD for the simulated vehicle.

Writes one STEP of the whole car and one STL per colour group for ROS 2 / Gazebo.
Units mm. Origin: middle of the car at wheel axle height, x forward, z up.
    python vehicle_cad.py OUT_CAD_DIR OUT_MESH_DIR
"""
import sys, math
import cadquery as cq
from cadquery import exporters

WHEEL_R, WHEEL_W = 32.5, 26.0
AXLE_X, TRACK_Y = 62.0, 80.0          # wheel centres at (+-62, +-80)
LIDAR_Z = 117.0                       # scan plane above the axle

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))

def cyl(x, y, z0, z1, d):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d/2).extrude(z1-z0)

def union(parts):
    r = parts[0]
    for p in parts[1:]:
        r = r.union(p)
    return r

def plate(length, width, z, t, slots):
    p = cq.Workplane("XY", origin=(0, 0, z)).rect(length, width).extrude(t).edges("|Z").fillet(16)
    for x, y, l, a in slots:
        p = p.cut(cq.Workplane("XY", origin=(x, y, z-1)).slot2D(l, 5, a).extrude(t+2))
    return p

STAND = [(sx*98, sy*48) for sx in (1, -1) for sy in (1, -1)]
g = {}
g["plates"] = union([
    plate(250, 124, 14, 3, [(sx*85, y, 30, 0) for sx in (1, -1) for y in (-25, 0, 25)]),
    plate(226, 124, 47, 3, [(-10, sy*50, 60, 0) for sy in (1, -1)] + [(104, y, 18, 90) for y in (-28, 28)]),
])
g["standoffs"] = union([cyl(x, y, 17, 47, 7) for x, y in STAND] +
                       [cyl(38+sx*29, sy*24.5, 50, 84, 5) for sx in (1, -1) for sy in (1, -1)])
gear, can = [], []
for sx in (1, -1):
    for sy in (1, -1):
        x = sorted((sx*28, sx*74)); y = sorted((sy*41, sy*62))
        gear.append(box(x[0], x[1], y[0], y[1], -11, 11).edges("|Y").fillet(4))
        can.append(cq.Workplane("YZ", origin=(min(sx*28, sx*6), sy*51.5, 0)).circle(10).extrude(22))
        can.append(cq.Workplane("XZ", origin=(sx*AXLE_X, max(sy*62, sy*70), 0)).circle(2.7).extrude(8))
g["gearboxes"], g["metal"] = union(gear), union(can)
g["battery"] = box(-52, 30, -22, 22, 17, 41).edges("|X").fillet(5)
g["battery_label"] = box(-36, 14, -14, 14, 40.6, 41.4)
g["board_controller"] = box(-88, -18, -27, 27, 56, 57.6)
g["board_computer"] = box(-4.5, 80.5, -28, 28, 58, 59.6)
g["chips"] = union([
    box(-84, -30, 20.5, 25, 57.6, 66), box(-76, -30, -25, -20.5, 57.6, 66),
    box(-62, -28, -8, 2, 57.6, 61.5), box(-92, -80, -25, -15, 57.6, 68),
    box(20, 36, -8, 8, 59.6, 62), box(6, 58, 22, 27, 59.6, 68), box(44, 56, -6, 6, 59.6, 61.4),
    cyl(-24, -34, 50, 62, 9), cyl(-24, 34, 50, 62, 9)])
g["ports"] = union([box(-95, -79, 5, 17, 57.6, 68), box(64, 82, -26, -12, 59.6, 73),
                    box(64, 82, -8, 6, 59.6, 73), box(64, 82, 9, 24, 59.6, 73)])
g["lidar_base"] = union([box(0, 76, -34, 34, 84, 87).edges("|Z").fillet(10),
                         cyl(38, 0, 87, 104, 72)])
g["lidar_head"] = union([cyl(38, 0, 105, 110, 64),
                         cyl(38, 0, 110, 125, 68).edges(">Z").fillet(3)])
g["lidar_window"] = union([box(68, 72.6, -14, -3, 113, 121), box(68, 72.6, 3, 14, 113, 121)])
path = (cq.Workplane("YZ", origin=(-106, 0, 0)).moveTo(-46, 50).lineTo(-46, 80).radiusArc((-34, 92), 12)
        .lineTo(34, 92).radiusArc((46, 80), 12).lineTo(46, 50))
g["push_bar"] = cq.Workplane("XY", origin=(-106, -46, 50)).circle(4).sweep(path, transition="round")
g["bumper"] = (cq.Workplane("XY", origin=(0, 0, 6)).moveTo(118, -58).threePointArc((134, 0), (118, 58))
               .lineTo(112, 58).threePointArc((128, 0), (112, -58)).close().extrude(17))
g["lamps"] = union([cq.Workplane("YZ", origin=(122, sy*40, 25)).circle(6).extrude(5) for sy in (1, -1)])

# one wheel, axle along y, centred
tire = cq.Workplane("XZ", origin=(0, WHEEL_W/2, 0)).circle(WHEEL_R).circle(24.5).extrude(WHEEL_W).edges("%CIRCLE").chamfer(1.2)
for i in range(20):
    c = box(WHEEL_R-2.2, WHEEL_R+3, -WHEEL_W, WHEEL_W, -1.3, 1.3)
    tire = tire.cut(c.rotate((0, 0, 0), (0, 1, 0), i*18))
hub = cq.Workplane("XZ", origin=(0, WHEEL_W/2-3, 0)).circle(24.5).circle(21).extrude(WHEEL_W-6)
hub = hub.union(cq.Workplane("XZ", origin=(0, WHEEL_W/2-3, 0)).circle(7).extrude(WHEEL_W-6))
for i in range(5):
    hub = hub.union(box(4, 22.5, -8, 8, -3, 3).rotate((0, 0, 0), (0, 1, 0), i*72))

COL = dict(plates=(.10, .11, .13), standoffs=(.80, .62, .25), gearboxes=(.95, .72, .10), metal=(.72, .73, .75),
           battery=(.06, .06, .07), battery_label=(.10, .35, .75), board_controller=(.0, .42, .45),
           board_computer=(.05, .38, .14), chips=(.05, .05, .05), ports=(.75, .76, .78), lidar_base=(.13, .13, .14),
           lidar_head=(.05, .05, .06), lidar_window=(.45, .02, .05), push_bar=(.95, .38, .05), bumper=(.95, .38, .05),
           lamps=(.95, .95, .88), tire=(.05, .05, .055), hub=(.95, .72, .10))

if __name__ == "__main__":
    cad, mesh = sys.argv[1], sys.argv[2]
    asm = cq.Assembly(name="route_learning_ground_vehicle")
    for n, s in g.items():
        asm.add(s, name=n, color=cq.Color(*COL[n]))
    for sx, fx in ((1, "front"), (-1, "rear")):
        for sy, fy in ((1, "left"), (-1, "right")):
            loc = cq.Location(cq.Vector(sx*AXLE_X, sy*(TRACK_Y), 0))
            asm.add(tire, name=f"tire_{fx}_{fy}", loc=loc, color=cq.Color(*COL["tire"]))
            asm.add(hub, name=f"hub_{fx}_{fy}", loc=loc, color=cq.Color(*COL["hub"]))
    asm.export(f"{cad}/Route_Learning_Ground_Vehicle.step")
    for n, s in {**g, "tire": tire, "hub": hub}.items():
        exporters.export(s, f"{mesh}/{n}.stl", tolerance=0.08, angularTolerance=0.2)
    bb = asm.toCompound().BoundingBox()
    print("overall mm", round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1))
