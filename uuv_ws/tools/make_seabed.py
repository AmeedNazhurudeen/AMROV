"""Writes the simulator's seabed picture (sand, rubble, coral heads: all generated here) and the reef world.  python3 make_seabed.py"""
import math
import os
import random
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, "..", "src", "amrov_uuv")
random.seed(7); np.random.seed(7)

S = 1024
low = cv2.resize(np.random.rand(32, 32).astype(np.float32), (S, S), interpolation=cv2.INTER_CUBIC)
img = np.dstack([110 + 40 * low, 150 + 45 * low, 165 + 50 * low]).astype(np.float32)          # sand, BGR
img += np.random.normal(0, 14, (S, S, 1))
img = np.clip(img, 0, 255).astype(np.uint8)
colours = [(60, 70, 200), (40, 140, 230), (150, 80, 170), (90, 150, 60), (60, 190, 220), (120, 110, 90), (70, 60, 120)]
for _ in range(900):                                                                          # pebbles and rubble
    p, r = (random.randrange(S), random.randrange(S)), random.randrange(2, 7)
    cv2.circle(img, p, r, [random.randrange(40, 150)] * 3, -1)
for _ in range(110):                                                                          # coral heads
    cx, cy, R, c = random.randrange(S), random.randrange(S), random.randrange(14, 46), random.choice(colours)
    for _ in range(R * 3):
        a, d = random.uniform(0, 2 * math.pi), random.uniform(0, R)
        shade = random.uniform(0.55, 1.25)
        cv2.circle(img, (int(cx + d * math.cos(a)), int(cy + d * math.sin(a))), random.randrange(2, max(3, R // 4)), [min(255, int(v * shade)) for v in c], -1)
cv2.imwrite(os.path.join(PKG, "media", "materials", "textures", "seabed.png"), img)

SCALE = {"Pool": 0.25, "Deep": 0.2}                    # texture repeats 4x over the pool floor, 5x over the reef floor
with open(os.path.join(PKG, "media", "materials", "scripts", "amrov.material"), "w") as f:
    for name, s in SCALE.items():
        f.write("material Amrov/%s\n{\n  technique\n  {\n    pass\n    {\n      ambient 1 1 1 1\n      diffuse 1 1 1 1\n"
                "      texture_unit\n      {\n        texture seabed.png\n        scale %.3f %.3f\n      }\n    }\n  }\n}\n" % (name, s, s))


def material(name):
    return ("<material><script><uri>file://media/materials/scripts</uri><uri>file://media/materials/textures</uri><name>Amrov/%s</name></script></material>" % name)


def solid(name, pose, geometry, look):
    return ('    <model name="%s"><static>true</static><pose>%s</pose><link name="link">\n      <collision name="c"><geometry>%s</geometry></collision>'
            '<visual name="v"><geometry>%s</geometry>%s</visual></link></model>\n' % (name, pose, geometry, geometry, look))


def floor_z(x):                                        # 10 m deep, rising to 5 m
    return -10.0 + 5.0 * min(1.0, max(0.0, x / 10.0))


a = math.atan2(5.0, 10.0)
box = lambda x, y, z: "<box><size>%.3f %.3f %.3f</size></box>" % (x, y, z)
world = solid("deep_floor", "-6 0 -10.1 0 0 0", box(12, 20, 0.2), material("Deep"))
world += solid("slope", "%.3f 0 %.3f 0 %.4f 0" % (5 + 0.1 * math.sin(a), -7.5 - 0.1 * math.cos(a), -a), box(math.hypot(10, 5), 20, 0.2), material("Deep"))
world += solid("shallow_floor", "15 0 -5.1 0 0 0", box(10, 20, 0.2), material("Deep"))
for n in range(45):                                    # rocks and coral heads standing on the bottom
    x, y, r = random.uniform(-9, 18), random.uniform(-8, 8), random.uniform(0.2, 0.55)
    if math.hypot(x, y) < 1.5:
        continue
    b, g, rr = random.choice(colours)
    rgb = "%.2f %.2f %.2f 1" % (rr / 255, g / 255, b / 255)
    world += solid("coral_%d" % n, "%.2f %.2f %.2f 0 0 0" % (x, y, floor_z(x) + r * 0.6), "<sphere><radius>%.2f</radius></sphere>" % r,
                   "<material><ambient>%s</ambient><diffuse>%s</diffuse></material>" % (rgb, rgb))
head = open(os.path.join(PKG, "worlds", "amrov_pool.world")).read().split('    <model name="floor">')[0].replace("amrov_pool", "amrov_reef")
open(os.path.join(PKG, "worlds", "amrov_reef.world"), "w").write(head + world + "    <gui><camera name=\"user_camera\"><pose>2 -18 3 0 0.45 1.5708</pose></camera></gui>\n  </world>\n</sdf>\n")

pool = os.path.join(PKG, "worlds", "amrov_pool.world")
text = open(pool).read()
plain = "<material><ambient>0.25 0.32 0.28 1</ambient><diffuse>0.25 0.32 0.28 1</diffuse></material>"
if plain in text:
    open(pool, "w").write(text.replace(plain, material("Pool")))
print("seabed texture, material and reef world written")
