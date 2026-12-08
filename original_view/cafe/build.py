"""Build the cafe fixtures in the pickup station's metre frame."""
from pathlib import Path
import json
import trimesh
from trimesh.transformations import rotation_matrix
from math import pi
out = Path(__file__).parent
parts = {}
def box(color, center, size):
    mesh = trimesh.creation.box(extents=size)
    mesh.apply_translation(center)
    parts.setdefault(color, []).append(mesh)
def tilted_box(color, center, size, angle):
    mesh = trimesh.creation.box(extents=size)
    mesh.apply_transform(rotation_matrix(angle,(0,1,0)))
    mesh.apply_translation(center)
    parts.setdefault(color, []).append(mesh)

def disc(color, center, radius, axis):
    mesh = trimesh.creation.cylinder(radius=radius, height=.014, sections=48)
    mesh.apply_transform(rotation_matrix(pi/2,axis))
    mesh.apply_translation(center)
    parts.setdefault(color, []).append(mesh)
black, white, steel = '252427','eeefea','a8abac'
projection = .48  # Customer-side extension from the timber opening, metres.
box(black,(.78-projection/2,0,.055),(.66+projection,2.04,.11))
for i in range(4):
    box(white,(.82-projection/2,(i-1.5)*.51,.5125),(.74+projection,.507,.805))
    box(white,(-.018,(i-1.5)*.51,.950),(.024,.507,.07))
# Build the counter around a flush display and a recessed service channel.
for x0,x1 in ((-.15,-.005),(.195,.235),(.365,1.23)):
    box(black,((x0+x1)/2,0,1.0025),(x1-x0,2.10,.035))
for side in (-1,1):
    box(black,(.095,side*.955,1.0025),(.20,.19,.035))
    box(black,(.30,side*.975,1.0025),(.13,.15,.035))
box('365465',(.095,0,1.014),(.20,1.72,.012))
box('17191a',(.30,0,.9225),(.13,1.80,.015))
for x in (.238,.362):
    box(black,(x,0,.9575),(.006,1.80,.055))
for side in (-1, 1):
    box(black,(.21,side*1.235,.055),(.48,.43,.11))
    box(white,(.195,side*1.235,.5475),(.45,.427,.875))
    box(black,(.125,side*1.26,1.0025),(.55,.42,.035))
# tower_32 opening header front is at world X 6.02807701; fixture origin is at 5.62.
panel_front = 6.02807701 - 5.62
box(steel,(panel_front+.0175,0,1.5675),(.035,2.06,.655))
# Open-front cubbies underneath the screen fascia.
box('17191a',(panel_front+.12,0,1.13),(.012,2.06,.22))
box(black,(panel_front+.057,0,1.035),(.14,2.06,.030))
for y in (-1.02,-.53,-.02,.51,1.02):
    box(black,(panel_front+.055,y,1.145),(.14,.012,.19))
for y in (-.82,-.65,.69):
    cup = trimesh.creation.revolve([[0,0],[.025,0],[.034,.074],[.031,.074],[.023,.004],[0,.004]],sections=32)
    cup.apply_translation((panel_front+.045,y,1.05))
    parts[white].append(cup)
box(black,(panel_front-.006,0,1.235),(.028,2.07,.018))
box(black,(panel_front-.0095,.49,1.49),(.017,.83,.585))
box('d1e8ea',(panel_front-.0245,.49,1.49),(.009,.795,.55))
for j in range(3):
    box('76b6bd',(panel_front-.0325,.74,1.61-.115*j),(.005,.095,.081))
    box('73949a',(panel_front-.0325,.51,1.625-.115*j),(.005,.27,.016))
    box('9cbcc1',(panel_front-.0325,.54,1.595-.115*j),(.005,.205,.012))
for y,z in [(-.19,1.56),(-.51,1.45),(-.78,1.63)]:
    disc(black,(panel_front-.0115,y,z),.099,(0,1,0))
# Customer-facing payment terminal and a small angled sign at opposite ends.
for y in (-1.23,1.22):
    box(black,(.11,y,1.032),(.125,.18,.024))
    box(black,(.13,y,1.084),(.035,.065,.09))
    tilted_box(black,(.11,y,1.16),(.024,.18,.14),-.38)
    tilted_box('73949a',(.096,y,1.166),(.004,.153,.108),-.38)
box(black,(panel_front-.025,.10,1.80),(.034,.074,.032))
# The side wall meets the timber surround just outside the counter.
box('93462e',(-.57,-1.94,1.53),(3.52,.064,3.06))
for j in range(45):
    box('703820',(-2.29+j*.078,-1.905,1.53),(.003,.006,3.06))
for z in (.50,1.00,1.50,2.00,2.50):
    box('703820',(-.57,-1.902,z),(3.52,.005,.005))
box('ffd485',(-.57,-1.899,3.045),(3.52,.012,.018))
for z in (.94,1.34,1.74,2.14):
    disc('493b33',(.49,-1.889,z),.099,(1,0,0))
    disc('fff0c7',(.49,-1.871,z),.078,(1,0,0))
box('b36649',(-.03,-1.69,.43),(1.48,.42,.095))
box('86432e',(-.03,-1.76,.20),(1.39,.25,.40))
for color, meshes in parts.items():
    trimesh.util.concatenate(meshes).export(out/(color+'.obj'))
(out/'palette.json').write_text(json.dumps(list(parts)))
