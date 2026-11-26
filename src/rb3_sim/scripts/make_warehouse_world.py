#!/usr/bin/env python3
"""Generates worlds/warehouse_sorting.sdf: RB3 package-sorting cell. SIMULATION ONLY.

World frame: floor z = 0, RB3 base (link0) at the origin on a 0.20 m pedestal, +y toward the conveyor.
The robot itself is NOT in the SDF: sim.launch.py spawns it (rb3_1200e or rb3_1200e_u) at spawn_z = PED_H.
All sizes not given by the project brief are placeholders for simulation (docs: README.md).

  python3 make_warehouse_world.py > ../worlds/warehouse_sorting.sdf
  python3 make_warehouse_world.py --scene-yaml > ../config/warehouse_scene.yaml   # MoveIt/MTC scene + suction objects
  python3 make_warehouse_world.py --shots DIR > /tmp/warehouse_shots.sdf   # + 4 screenshot cameras saving to DIR
"""
import math
import sys

PED_H = 0.20
PED = 0.40
CONV_X, CONV_Y, CONV_L, CONV_W, CONV_TOP = 0.0, 0.70, 1.4, 0.5, 0.75
# driven rollers that form the moving belt (the mechanism of make_conveyor_world.py, tested there with small cartons)
# ROLLER_L must stay clear of the guide rails: their undersides are at the roller tops and their inner faces 0.46 apart.
# Longer rollers rubbed on the rails in Gazebo and the belt ran at only 0.04-0.06 m/s instead of 0.15.
ROLLER_R, ROLLER_PITCH, ROLLER_L = 0.02, 0.05, 0.45
N_ROLLERS = int(round(CONV_L / ROLLER_PITCH))
ST_TOP, ST_SIZE, BIN_H = 0.40, 0.50, 0.15
ST_X = (-0.87, -0.29, 0.29, 0.87)   # x of the zone signs on the fence (one every 0.58 m)
# Stations on an arc of radius 0.95 m around the robot (angles 195, 235, 305, 345 deg): tool-down placing needs the bins
# within about 1.0 m of the base axis (checked with scripts/check_reach.py); a straight row at y = -0.65 put A and D at 1.09 m.
ST_POS = tuple((round(0.95 * math.cos(math.radians(a)), 3), round(0.95 * math.sin(math.radians(a)), 3))
               for a in (195, 235, 305, 345))
FENCE = dict(x0=-1.6, x1=1.6, y0=-1.25, y1=1.55, h=1.8)
CAM_POS = (0.0, 0.70, 1.95)
ZONES = [("A", "small", (0.15, 0.78, 0.25)), ("B", "medium", (0.15, 0.40, 0.85)),
         ("C", "large", (0.95, 0.75, 0.10)), ("D", "reject", (0.85, 0.12, 0.12))]
PKG = {"small": (0.15, 0.15, 0.15), "medium": (0.25, 0.20, 0.20), "large": (0.35, 0.25, 0.25)}
PKG_MASS = {"small": 0.20, "medium": 0.35, "large": 0.50}   # placeholder masses (kg)
YELLOW = (0.95, 0.75, 0.05)
STEEL = (0.55, 0.57, 0.60)
DARK = (0.17, 0.18, 0.20)

FONT = {  # 5 x 7 bitmap letters for the zone signs
    "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
    "B": ["11110", "10001", "10001", "11110", "10001", "10001", "11110"],
    "C": ["01110", "10001", "10000", "10000", "10000", "10001", "01110"],
    "D": ["11110", "10001", "10001", "10001", "10001", "10001", "11110"],
}


def f(v):
    return f"{v:.4f}".rstrip("0").rstrip(".") if isinstance(v, float) else str(v)


def pose(p, rpy=(0, 0, 0)):
    return " ".join(f(float(v)) for v in (*p, *rpy))


def col(c, a=1.0):
    return f"{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} {a}"


GROUPS = {}


class Link:
    """Collects visual/collision elements of one static link."""

    def __init__(self, group=None):
        self.n = 0
        self.out = []
        self.cboxes = []          # (size, position, yaw) of every box collision, for the MoveIt scene yaml
        if group:
            GROUPS[group] = self

    def box(self, size, p, c, collide=True, a=1.0, rpy=(0, 0, 0), mu=None, rough=0.8, metal=0.0):
        self.n += 1
        i = self.n
        g = "<geometry><box><size>" + " ".join(f(float(s)) for s in size) + "</size></box></geometry>"
        mat = (f"<material><ambient>{col(c, a)}</ambient><diffuse>{col(c, a)}</diffuse>"
               f"<pbr><metal><roughness>{rough}</roughness><metalness>{metal}</metalness></metal></pbr></material>")
        tr = f"<transparency>{f(1.0 - a)}</transparency>" if a < 1.0 else ""
        self.out.append(f'<visual name="v{i}"><pose>{pose(p, rpy)}</pose>{g}{tr}{mat}</visual>')
        if collide:
            self.cboxes.append((tuple(float(v) for v in size), tuple(float(v) for v in p), float(rpy[2])))
            sf = (f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>" if mu else "")
            self.out.append(f'<collision name="c{i}"><pose>{pose(p, rpy)}</pose>{g}{sf}</collision>')

    def scene_box(self, size, p):
        """A box for the MoveIt planning scene only: nothing is added to the Gazebo world."""
        self.cboxes.append((tuple(float(v) for v in size), tuple(float(v) for v in p), 0.0))

    def cyl(self, r, l, p, c, collide=True, rpy=(0, 0, 0)):
        self.n += 1
        i = self.n
        g = f"<geometry><cylinder><radius>{f(r)}</radius><length>{f(l)}</length></cylinder></geometry>"
        self.out.append(f'<visual name="v{i}"><pose>{pose(p, rpy)}</pose>{g}<material><ambient>{col(c)}</ambient>'
                        f'<diffuse>{col(c)}</diffuse></material></visual>')
        if collide:
            self.out.append(f'<collision name="c{i}"><pose>{pose(p, rpy)}</pose>{g}</collision>')

    def xml(self, name):
        return f'<link name="{name}">\n' + "\n".join(self.out) + "\n</link>"


def pedestal():
    L = Link('pedestal')
    L.box((0.60, 0.60, 0.02), (0, 0, 0.01), DARK)                     # floor anchor plate
    L.box((PED, PED, PED_H - 0.02), (0, 0, 0.02 + (PED_H - 0.02) / 2), (0.30, 0.34, 0.40), rough=0.5, metal=0.5)
    L.box((PED + 0.02, PED + 0.02, 0.015), (0, 0, PED_H - 0.0075), STEEL, metal=0.6)  # top plate, top = PED_H
    for sx in (-1, 1):
        for sy in (-1, 1):
            L.cyl(0.012, 0.02, (0.26 * sx, 0.26 * sy, 0.03), STEEL, collide=False)  # anchor bolts (visual)
    return L.xml("link")


def conveyor():
    L = Link('conveyor')
    cx, cy = CONV_X, CONV_Y
    L.scene_box((CONV_L, CONV_W, 0.04), (cx, cy, CONV_TOP - 0.02))       # MoveIt: the belt is one solid slab, top = CONV_TOP
    L.box((CONV_L + 0.1, 0.03, 0.14), (cx, cy - CONV_W / 2 - 0.015, CONV_TOP - 0.07), STEEL, metal=0.6)
    L.box((CONV_L + 0.1, 0.03, 0.14), (cx, cy + CONV_W / 2 + 0.015, CONV_TOP - 0.07), STEEL, metal=0.6)
    L.box((CONV_L, 0.02, 0.04), (cx, cy - CONV_W / 2 + 0.01, CONV_TOP + 0.02), YELLOW, a=1.0)  # guide rails
    L.box((CONV_L, 0.02, 0.04), (cx, cy + CONV_W / 2 - 0.01, CONV_TOP + 0.02), YELLOW)
    for sx in (-1, 1):
        for sy in (-1, 1):
            L.box((0.06, 0.06, CONV_TOP - 0.14), (cx + sx * (CONV_L / 2 - 0.08), cy + sy * (CONV_W / 2 + 0.02),
                                                  (CONV_TOP - 0.14) / 2), STEEL, metal=0.5)
        L.box((0.04, CONV_W + 0.08, 0.04), (cx + sx * (CONV_L / 2 - 0.08), cy, 0.25), STEEL)   # cross brace
    L.box((0.9, 0.03, 0.03), (cx, cy - CONV_W / 2 - 0.02, 0.25), STEEL)
    L.box((0.9, 0.03, 0.03), (cx, cy + CONV_W / 2 + 0.02, 0.25), STEEL)
    L.box((0.26, 0.20, 0.22), (cx + CONV_L / 2 - 0.15, cy + CONV_W / 2 + 0.17, 0.11 + 0.0), (0.2, 0.3, 0.5))  # drive motor box
    for sx in (-1, 1):                                                     # pick-zone limits (x = +-0.25), on the side frames
        for sy in (-1, 1):
            L.box((0.012, 0.03, 0.004), (cx + sx * 0.25, cy + sy * (CONV_W / 2 + 0.015), CONV_TOP + 0.002), DARK, collide=False)
    return L.xml("link")


def station(letter, label, color, pos, sign_x):
    L = Link(f'station_{letter}')
    s = ST_SIZE
    x, y = pos
    L.box((s, s, 0.04), (x, y, ST_TOP - 0.02), STEEL, metal=0.5)
    for sx in (-1, 1):
        for sy in (-1, 1):
            L.box((0.05, 0.05, ST_TOP - 0.04), (x + sx * (s / 2 - 0.04), y + sy * (s / 2 - 0.04), (ST_TOP - 0.04) / 2),
                  STEEL, metal=0.5)
    L.box((s - 0.04, s - 0.04, 0.004), (x, y, ST_TOP + 0.002), color, collide=False)             # coloured pad
    wt = 0.02
    for dx, dy, sx_, sy_ in ((0, s / 2 - wt / 2, s, wt), (0, -(s / 2 - wt / 2), s, wt),
                             (s / 2 - wt / 2, 0, wt, s - 2 * wt), (-(s / 2 - wt / 2), 0, wt, s - 2 * wt)):
        L.box((sx_, sy_, BIN_H), (x + dx, y + dy, ST_TOP + BIN_H / 2), color, rough=0.6)
    # sign board hung on the inside of the -y fence, facing +y, with a bitmap letter
    sy_pos, bz, bw = FENCE["y0"] + 0.04, 1.15, 0.42
    L.box((bw, 0.02, 0.42), (sign_x, sy_pos, bz), color, rough=0.5, collide=False)
    px, rows = 0.04, FONT[letter]
    for r, row in enumerate(rows):
        for c_, ch in enumerate(row):
            if ch == "1":
                L.box((px, 0.006, px), (sign_x - (c_ - 2) * px, sy_pos + 0.0135, bz + (3 - r) * px), (1, 1, 1), collide=False)
    # floor marking
    L.box((s + 0.03, s + 0.03, 0.003), (x, y, 0.0015), color, collide=False, a=0.8)
    return L.xml(f"station_{letter}")


def fence():
    F = FENCE
    L = Link()
    h = F["h"]
    gate = (F["x1"], 0.0, 1.2)       # gate gap on the +x side: y from 0.0 to 1.2
    pts = []                        # polyline of (x, y) corners, closed
    corners = [(F["x0"], F["y0"]), (F["x1"], F["y0"]), (F["x1"], F["y1"]), (F["x0"], F["y1"])]
    segs = [(corners[i], corners[(i + 1) % 4]) for i in range(4)]
    for (ax, ay), (bx, by) in segs:
        length = math.hypot(bx - ax, by - ay)
        n = max(1, round(length / 0.8))
        for k in range(n):
            t0, t1 = k / n, (k + 1) / n
            x0, y0 = ax + (bx - ax) * t0, ay + (by - ay) * t0
            x1, y1 = ax + (bx - ax) * t1, ay + (by - ay) * t1
            in_gate = (abs(x0 - gate[0]) < 1e-6 and abs(x1 - gate[0]) < 1e-6 and
                       min(y0, y1) >= gate[1] - 1e-6 and max(y0, y1) <= gate[2] + 1e-6)
            L.box((0.06, 0.06, h), (x0, y0, h / 2), YELLOW, rough=0.5)
            if not in_gate:
                mx, my = (x0 + x1) / 2, (y0 + y1) / 2
                ln = math.hypot(x1 - x0, y1 - y0) - 0.06
                yaw = math.atan2(y1 - y0, x1 - x0)
                L.box((ln, 0.012, h - 0.35), (mx, my, 0.15 + (h - 0.35) / 2), (0.4, 0.45, 0.5), a=0.35, rpy=(0, 0, yaw))
                L.box((ln, 0.04, 0.04), (mx, my, h - 0.04), YELLOW, rpy=(0, 0, yaw))
                L.box((ln, 0.04, 0.04), (mx, my, 0.15), YELLOW, rpy=(0, 0, yaw))
    for (x, y) in corners:
        L.box((0.06, 0.06, h), (x, y, h / 2), YELLOW)
    # gate posts and a warning sign
    L.box((0.06, 0.06, h), (gate[0], gate[1], h / 2), YELLOW)
    L.box((0.06, 0.06, h), (gate[0], gate[2], h / 2), YELLOW)
    L.box((0.02, 0.30, 0.20), (gate[0] + 0.0, gate[1] - 0.2, 1.4), (0.9, 0.1, 0.1), collide=False)
    # hazard floor line around the fence (visual only)
    ow = 0.12
    for (cx, cy, sx, sy) in ((0, F["y0"] - ow / 2, F["x1"] - F["x0"] + 2 * ow, ow), (0, F["y1"] + ow / 2, F["x1"] - F["x0"] + 2 * ow, ow),
                             (F["x0"] - ow / 2, (F["y0"] + F["y1"]) / 2, ow, F["y1"] - F["y0"]),
                             (F["x1"] + ow / 2, (F["y0"] + F["y1"]) / 2, ow, F["y1"] - F["y0"])):
        L.box((sx, sy, 0.003), (cx, cy, 0.0015), YELLOW, collide=False)
    return L.xml("link")


def belt_rollers():
    """The moving belt: driven rollers with their tops at CONV_TOP. All joint controllers listen on the gz topic
    /conveyor/cmd_vel (gz.msgs.Double, rad/s). They start at 0, so the belt is stopped until it is commanded."""
    mass, length = 0.4, ROLLER_L
    axial, across = 0.5 * mass * ROLLER_R ** 2, mass * (3 * ROLLER_R ** 2 + length ** 2) / 12
    out = ['<link name="frame"><inertial><mass>20</mass><inertia><ixx>1</ixx><iyy>1</iyy><izz>1</izz></inertia></inertial></link>',
           '<joint name="fix_to_world" type="fixed"><parent>world</parent><child>frame</child></joint>']
    shape = f"<geometry><cylinder><radius>{f(ROLLER_R)}</radius><length>{f(length)}</length></cylinder></geometry>"
    for i in range(N_ROLLERS):
        x = CONV_X - (N_ROLLERS - 1) * ROLLER_PITCH / 2 + i * ROLLER_PITCH
        out.append(f"""<link name="roller_{i:02d}"><pose>{pose((x, CONV_Y, CONV_TOP - ROLLER_R))}</pose>
<inertial><mass>{mass}</mass><inertia><ixx>{across:.6g}</ixx><iyy>{axial:.6g}</iyy><izz>{across:.6g}</izz></inertia></inertial>
<collision name="c"><pose>0 0 0 1.5708 0 0</pose>{shape}<surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface></collision>
<visual name="v"><pose>0 0 0 1.5708 0 0</pose>{shape}<material><ambient>{col(DARK)}</ambient><diffuse>{col(DARK)}</diffuse></material></visual></link>
<joint name="roller_{i:02d}_joint" type="revolute"><parent>frame</parent><child>roller_{i:02d}</child>
<axis><xyz>0 1 0</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>
<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
<joint_name>roller_{i:02d}_joint</joint_name><topic>/conveyor/cmd_vel</topic><initial_velocity>0</initial_velocity></plugin>""")
    return "\n".join(out)


def camera_mount():
    """Overhead gantry (two posts + beam + boom) holding a simulated D435i looking straight down."""
    L = Link()
    px, py, pz = CAM_POS
    by, bz = 1.25, 2.05
    for sx in (-1, 1):
        L.box((0.08, 0.08, bz), (sx * 1.0, by, bz / 2), STEEL, metal=0.5)
        L.box((0.30, 0.30, 0.02), (sx * 1.0, by, 0.01), DARK)
    L.box((2.08, 0.08, 0.08), (0, by, bz), STEEL, metal=0.5)
    L.box((0.06, by - py + 0.04, 0.06), (px, (by + py) / 2, bz), STEEL, metal=0.5)           # boom to the camera
    L.box((0.10, 0.10, 0.04), (px, py, pz + 0.05), DARK)                                      # camera plate
    link = L.xml("link")
    r, p, y = 0, math.pi / 2, math.pi / 2
    cam = f'''<link name="camera_link"><pose>{pose(CAM_POS, (r, p, y))}</pose>
<visual name="body"><geometry><box><size>0.025 0.09 0.025</size></box></geometry>
<material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material></visual>
<sensor name="d435i_rgbd" type="rgbd_camera">
<always_on>true</always_on><update_rate>30</update_rate><visualize>false</visualize><topic>camera</topic>
<camera><horizontal_fov>1.2043</horizontal_fov>
<image><width>848</width><height>480</height><format>R8G8B8</format></image>
<clip><near>0.28</near><far>10.0</far></clip>
<depth_camera><clip><near>0.28</near><far>10.0</far></clip></depth_camera>
<noise><type>gaussian</type><mean>0.0</mean><stddev>0.007</stddev></noise></camera>
<gz_frame_id>camera_color_optical_frame</gz_frame_id></sensor></link>
<joint name="cam_fix" type="fixed"><parent>link</parent><child>camera_link</child></joint>'''
    return link + "\n" + cam


def lighting():
    """Four lighting columns + trusses with 4 high-bay lamps (visual) and spot lights."""
    L = Link()
    zc, zl = 3.2, 3.0
    xs, ys = (-1.9, 1.9), (-1.55, 1.85)
    for x in xs:
        for y in ys:
            L.box((0.10, 0.10, zc), (x, y, zc / 2), STEEL, metal=0.5)
    for y in ys + (-0.55, 0.80):
        L.box((xs[1] - xs[0], 0.06, 0.06), (0, y, zc), STEEL, collide=False)
    for x in xs:
        L.box((0.06, ys[1] - ys[0], 0.06), (x, 0.15, zc), STEEL, collide=False)
    lamps = []
    for lx in (-0.9, 0.9):
        for ly in (-0.55, 0.80):
            L.box((0.50, 0.20, 0.06), (lx, ly, zl), (0.9, 0.9, 0.85), collide=False)
            L.box((0.44, 0.14, 0.01), (lx, ly, zl - 0.035), (1.0, 1.0, 0.9), collide=False)
            lamps.append((lx, ly))
    lights = []
    for i, (lx, ly) in enumerate(lamps):
        lights.append(f'''<light type="spot" name="lamp_{i}"><pose>{lx} {ly} {zl - 0.05} 0 0 0</pose>
<cast_shadows>false</cast_shadows><diffuse>0.55 0.53 0.5 1</diffuse><specular>0.05 0.05 0.05 1</specular>
<attenuation><range>8</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
<direction>0 0 -1</direction><spot><inner_angle>0.9</inner_angle><outer_angle>1.5</outer_angle><falloff>0.8</falloff></spot></light>''')
    return L.xml("link"), "\n".join(lights)


def package(name, kind, p, yaw=0.0, tape=True):
    sx, sy, sz = PKG[kind]
    m = PKG_MASS[kind]
    ixx, iyy, izz = m / 12 * (sy ** 2 + sz ** 2), m / 12 * (sx ** 2 + sz ** 2), m / 12 * (sx ** 2 + sy ** 2)
    sz_s = f"{f(sx)} {f(sy)} {f(sz)}"
    box_geom = f"<geometry><box><size>{sz_s}</size></box></geometry>"
    tape_v = ""
    if tape:  # packing tape strip across the top + white label (visual only)
        tape_v = (f'<visual name="tape"><pose>0 0 {f(sz / 2 + 0.0005)} 0 0 0</pose><geometry><box><size>{f(sx)} 0.045 0.001</size></box></geometry>'
                  f'<material><ambient>0.80 0.65 0.40 1</ambient><diffuse>0.80 0.65 0.40 1</diffuse></material></visual>'
                  f'<visual name="label"><pose>{f(sx / 2 - 0.0005)} 0 0 0 0 0</pose><geometry><box><size>0.001 {f(sy * 0.5)} {f(sz * 0.4)}</size></box></geometry>'
                  f'<material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual>')
    return f'''<model name="pkg_{name}"><pose>{pose(p, (0, 0, yaw))}</pose>
<link name="link">
<inertial><mass>{m}</mass><inertia><ixx>{ixx:.6g}</ixx><iyy>{iyy:.6g}</iyy><izz>{izz:.6g}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
<collision name="collision">{box_geom}<surface><friction><ode><mu>0.7</mu><mu2>0.7</mu2></ode></friction>
<contact><ode><kp>100000</kp><kd>100</kd></ode></contact></surface></collision>
<visual name="visual">{box_geom}<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
<pbr><metal><albedo_map>../textures/cardboard.png</albedo_map><roughness>0.9</roughness><metalness>0</metalness></metal></pbr></material></visual>
{tape_v}
</link></model>'''


PAL_X, PAL_Y, PAL_TOP = -1.15, 0.70, 0.14
# (name, kind, position, yaw): 4 on the belt (graspable in the MTC scene) + 3 on the infeed pallet
PLACEMENTS = [("s1", "small", (-0.55, 0.70, CONV_TOP + 0.075 + 0.002), 0.10),
              ("m1", "medium", (-0.25, 0.68, CONV_TOP + 0.10 + 0.002), -0.08),
              ("l1", "large", (0.15, 0.71, CONV_TOP + 0.125 + 0.002), 0.05),
              ("s2", "small", (0.52, 0.70, CONV_TOP + 0.075 + 0.002), -0.12),
              ("p_l", "large", (PAL_X - 0.15, PAL_Y, PAL_TOP + 0.125 + 0.002), 0.0),
              ("p_m", "medium", (PAL_X + 0.20, PAL_Y - 0.12, PAL_TOP + 0.10 + 0.002), 0.2),
              ("p_s", "small", (PAL_X + 0.22, PAL_Y + 0.15, PAL_TOP + 0.075 + 0.002), -0.3)]


def pallet_and_packages():
    """Infeed pallet with three spare packages + four packages on the conveyor belt."""
    L = Link('pallet')
    px, py = -1.15, 0.70
    L.box((0.80, 0.60, 0.02), (px, py, 0.13), (0.55, 0.40, 0.22), mu=0.7)           # deck, top z = 0.14
    for dy in (-0.26, 0.0, 0.26):
        L.box((0.80, 0.08, 0.12), (px, py + dy, 0.06), (0.50, 0.36, 0.20))
    pallet = L.xml("link")
    items = []
    for n, k, p, yaw in PLACEMENTS:
        items.append(package(n, k, p, yaw))
    return pallet, "\n".join(items)


def shots(dirpath):
    """Four screenshot cameras (gz topics /shot_<name>; grabbed by scripts/grab_screenshots.py). dirpath is unused."""
    def look(pos, tgt):
        dx, dy, dz = (tgt[i] - pos[i] for i in range(3))
        return (0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx) if abs(dx) + abs(dy) > 1e-6 else math.pi / 2)
    views = {"isometric": ((-3.7, -0.4, 3.0), (0.0, 0.1, 0.6), 1.1),
             "top": ((0.0, 0.15, 5.5), (0.0, 0.15, 0.0), 1.05),
             "robot_conveyor": ((-1.45, -0.55, 1.55), (0.0, 0.65, 0.55), 1.1),
             "stations": ((1.45, 0.45, 1.5), (-0.1, -0.7, 0.55), 1.2)}
    out = []
    for name, (pos, tgt, fov) in views.items():
        r, p, y = look(pos, tgt)
        out.append(f'''<model name="shot_{name}"><static>true</static><pose>{pose(pos, (r, p, y))}</pose><link name="link">
<sensor name="cam_{name}" type="camera"><always_on>true</always_on><update_rate>2</update_rate><topic>shot_{name}</topic>
<camera><horizontal_fov>{fov}</horizontal_fov><image><width>1600</width><height>900</height></image>
<clip><near>0.1</near><far>30</far></clip></camera></sensor></link></model>''')
    return "\n".join(out)


def scene_yaml():
    """ROS parameter yaml for the MoveIt / MTC scene and the suction node. Positions are in the MoveIt `world` frame,
    where link0 is at the origin: Gazebo z minus the pedestal height."""
    world(None)  # fills GROUPS
    dz = PED_H
    out = ["# GENERATED by scripts/make_warehouse_world.py --scene-yaml. Do not edit. Frame: MoveIt `world` (link0 at the origin,",
           f"# = Gazebo world minus the {dz} m pedestal height). Packages with `graspable: true` are on the belt.",
           '"/**":', "  ros__parameters:", f"    world_z_offset: {dz}   # Gazebo z = MoveIt z + this"]
    fmt = lambda v: "[" + ", ".join(f"{x:.4f}" for x in v) + "]"
    names = []
    body = []
    for g in ("pedestal", "conveyor", "pallet", *(f"station_{z[0]}" for z in ZONES)):
        for i, (size, pos, yaw) in enumerate(GROUPS[g].cboxes):
            n = f"{g}_{i}"
            names.append(n)
            gap = 0.004 if g == "pedestal" else 0.0   # keep the pedestal 4 mm below the robot base: exact contact reads as a collision
            body += [f"      {n}:", f"        size: {fmt(size)}", f"        position: {fmt((pos[0], pos[1], pos[2] - dz - gap))}",
                     f"        yaw: {yaw:.4f}"]
    out += ["    obstacles: [" + ", ".join(names) + "]", "    obstacle:"] + body
    onames, obody = [], []
    for n, k, p, yaw in PLACEMENTS:
        name = f"pkg_{n}"
        onames.append(name)
        obody += [f"      {name}:", f"        kind: {k}", f"        size: {fmt(PKG[k])}",
                  f"        position: {fmt((p[0], p[1], p[2] - dz))}", f"        yaw: {yaw:.4f}",
                  f"        graspable: {'true' if n in ('s1', 'm1', 'l1', 's2') else 'false'}"]
    out += ["    objects: [" + ", ".join(onames) + "]", "    object:"] + obody
    out += ["    zone_of_kind: {small: A, medium: B, large: C}", "    zone:"]
    for (l, lab, c), (x, y) in zip(ZONES, ST_POS):
        out += [f"      {l}:", f"        name: {lab}",
                f"        position: {fmt((x, y, ST_TOP - dz))}   # bin centre at the table-top height",
                f"        floor_z: {ST_TOP - dz:.4f}", f"        rim_z: {ST_TOP + BIN_H - dz:.4f}",
                f"        inner: [{ST_SIZE - 0.08:.3f}, {ST_SIZE - 0.08:.3f}]"]
    return "\n".join(out) + "\n"


def world(shots_dir=None):
    ped = pedestal()
    conv = conveyor()
    rollers = belt_rollers()
    sts = "\n".join(f'<model name="station_{l}_{lab}"><static>true</static>{station(l, lab, c, pos, sx)}</model>'
                    for (l, lab, c), pos, sx in zip(ZONES, ST_POS, ST_X))
    fen = fence()
    cam = camera_mount()
    light_link, lights = lighting()
    pallet, pk = pallet_and_packages()
    sh = shots(shots_dir) if shots_dir else ""
    return f'''<?xml version="1.0"?>
<!-- GENERATED by scripts/make_warehouse_world.py - edit the script, not this file. SIMULATION ONLY.
     RB3 package-sorting cell. The robot (rb3_1200e or rb3_1200e_u) is spawned by sim.launch.py at z={PED_H} (pedestal top). -->
<sdf version="1.9">
<world name="warehouse_sorting">
<physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<gravity>0 0 -9.81</gravity>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
<engine><filename>gz-physics-bullet-featherstone-plugin</filename></engine></plugin>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><ambient>0.35 0.35 0.38 1</ambient><background>0.55 0.6 0.66 1</background><shadows>true</shadows></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
<diffuse>0.35 0.35 0.35 1</diffuse><specular>0.05 0.05 0.05 1</specular><direction>-0.4 0.3 -0.9</direction></light>
{lights}
<model name="ground_plane"><static>true</static><link name="link">
<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
<surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>
<visual name="visual"><pose>0 0 -0.02 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
<material><ambient>0.35 0.35 0.37 1</ambient><diffuse>0.35 0.35 0.37 1</diffuse></material></visual></link></model>
<model name="floor"><static>true</static><link name="link"><pose>0 0.15 -0.005 0 0 0</pose>
<visual name="slab"><geometry><box><size>6 6 0.01</size></box></geometry>
<material><ambient>0.5 0.5 0.52 1</ambient><diffuse>0.5 0.5 0.52 1</diffuse>
<pbr><metal><albedo_map>../textures/concrete_floor.png</albedo_map><roughness>0.9</roughness><metalness>0</metalness></metal></pbr></material></visual>
</link></model>
<model name="robot_pedestal"><static>true</static>{ped}</model>
<model name="input_conveyor"><static>true</static>{conv}</model>
<model name="belt_rollers">
{rollers}
</model>
{sts}
<model name="safety_fence"><static>true</static>{fen}</model>
<model name="camera_mount"><static>true</static><pose>0 0 0 0 0 0</pose>{cam}</model>
<model name="lighting_rig"><static>true</static>{light_link}</model>
<model name="infeed_pallet"><static>true</static>{pallet}</model>
{pk}
{sh}
</world>
</sdf>
'''


if __name__ == "__main__":
    if len(sys.argv) >= 2 and sys.argv[1] == "--scene-yaml":
        sys.stdout.write(scene_yaml())
    elif len(sys.argv) >= 3 and sys.argv[1] == "--shots":
        sys.stdout.write(world(sys.argv[2]))
    else:
        sys.stdout.write(world())
