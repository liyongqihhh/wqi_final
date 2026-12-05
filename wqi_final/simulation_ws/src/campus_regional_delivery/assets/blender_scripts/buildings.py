"""Campus façades derived from recorded building footprints and delivery floors."""
import math

from geometry import Mesh, label


STYLES = {
    "laboratory": ("LABORATORY", "concrete", "glass", .66),
    "innovation_center": ("INNOVATION", "metal", "sky_glass", .88),
    "library": ("CAMPUS LIBRARY", "ivory", "glass", .63),
    "dormitory": ("RESIDENCE", "terracotta", "sky_glass", .44),
    "cafeteria": ("CAMPUS DINING", "cream", "glass", .85),
    "gymnasium": ("SPORTS CENTRE", "metal", "sky_glass", .78),
    "logistics_center": ("CAMPUS LOGISTICS", "concrete", "glass", .50),
}


def building(spec):
    kind = spec["building_type"]
    title, cladding, glazing, window_ratio = STYLES[kind]
    w,d,h = spec["dimensions"]
    floors = spec["floor_count"]
    level = h/floors
    number = 0
    if kind == "dormitory":
        number = int(spec["building_id"][-1])
        cladding = ("terracotta", "ivory", "concrete", "cream")[number-1]
        title += f" {number:02d}"
    facing = 1 if spec["delivery_pose"][1] > spec["world_pose"][1] else -1
    mesh = Mesh()
    parapet = .45
    mesh.box((0,0,(h-parapet)/2),(w-.28,d-.26,h-parapet),cladding)
    mesh.box((0,0,.18),(w,d,.36),"concrete")
    for floor in range(floors):
        base = floor*level
        for side in (-1,1):
            for frontage,length,depth in ((True,w,d),(False,d,w)):
                bays = max(3, round(length/(2.1 if kind=="dormitory" else 2.8)))
                pitch = length/bays
                for bay in range(bays):
                    t = -length/2+pitch*(bay+.5)
                    if floor == 0 and frontage and side == facing and abs(t) < 2.8:
                        continue
                    span = pitch*window_ratio
                    z = base+level*.55
                    glass = glazing if (bay+floor+number)%5 else "glass"
                    edge = side*(depth/2-.085)
                    if frontage:
                        mesh.box((t,edge,z),(span,.09,level*.58),glass)
                        mesh.box((t,edge+side*.04,z),(span,.09,.07),"aluminium")
                    else:
                        mesh.box((edge,t,z),(.09,span,level*.58),glass)
                    if kind=="dormitory" and frontage and (bay+number)%3==0:
                        balcony_y = side*(d/2+.34)
                        mesh.box((t,balcony_y,base+.50),(span+.3,.74,.14),"concrete")
                        mesh.box((t,balcony_y+side*.35,base+.94),(span+.3,.08,.82),"aluminium")
                        mesh.box((t+span*.26,edge+side*.11,base+.64),(.44,.30,.30),"ivory")
                    if kind=="laboratory" and frontage and bay%3==0:
                        mesh.box((t+.25,edge+side*.12,base+.53),(.63,.38,.42),"aluminium")
        mesh.box((0,0,base+level*.92),(w+.06,d+.06,.16),
                 "aluminium" if kind in ("laboratory","innovation_center","gymnasium") else "ivory")
    mesh.box((0,0,h-.39),(w,d,.23),"roof")
    for y in (-d/2+.12, d/2-.12):
        mesh.box((0,y,h-.18),(w,.22,.36),cladding)
    for x in (-w/2+.12, w/2-.12):
        mesh.box((x,0,h-.18),(.22,d,.36),cladding)

    front = facing*d/2
    entrance_y = front+facing*.037
    mesh.box((0,entrance_y,1.48),(3.9,.14,2.9),"glass")
    for x in (-1.93,0,1.93):
        mesh.box((x,entrance_y+facing*.08,1.52),(.085,.10,2.88),"aluminium")
    mesh.box((0,front+facing*.52,3.04),(5.1,1.17,.19),"aluminium")

    if kind in ("library","innovation_center"):
        width = w*(.24 if kind=="library" else .33)
        height = h*(.58 if kind=="library" else .70)
        mesh.box((0,front+facing*.14,height/2+.25),(width,.38,height),"sky_glass")
        for i in range(-2,3):
            mesh.box((width*i/5,front+facing*.38,height/2+.25),(.09,.12,height),"aluminium")
        if kind=="innovation_center":
            mesh.box((w*.24,front+facing*.29,h*.62),(w*.40,.82,level*.90),"ivory")
            for i in range(7):
                mesh.box((-w*.31,front+facing*.13*(i+1),.13*(7-i)),
                         (2.0,.28,.24),"metal")
            mesh.box((-w*.25,0,h-.25),(w*.28,d*.72,.28),"wood")
        else:
            for x in (-w*.3,w*.3):
                mesh.box((x,0,h-.23),(w*.22,d*.53,.28),"grass")
    if kind in ("laboratory","dormitory","innovation_center"):
        for x in (-w*.28,0,w*.28):
            mesh.box((x,d*.21,h-.14),(1.1,1.12,.51),"aluminium")
            for i in range(3):
                mesh.box((x-.33+i*.33,d*.21+.57,h-.14),(.08,.035,.26),"ink")
    if kind=="cafeteria":
        for x in (-w*.33,w*.33):
            mesh.box((x,front+facing*.44,3.03),(w*.26,1.04,.15),"wood")
            for i in range(5):
                mesh.box((x+(i-2)*.48,front+facing*.49,3.16),(.15,1.32,.14),"ivory")
    if kind=="gymnasium":
        # Ribbed shallow arch over the preserved height envelope.
        for i in range(11):
            y = d*(i/10-.5)
            height = h-.13+.73*(1-(2*y/d)**2)
            mesh.box((0,y,height),(w+.15,d/10+.08,.20),"roof")
            mesh.box((0,y-.48,height+.12),(w+.25,.11,.09),"aluminium")
        for x in (-w*.39,-w*.27,w*.27,w*.39):
            mesh.box((x,front,2.05),(.22,.34,3.92),"aluminium")
    if kind=="logistics_center":
        for x in (-w*.34,-w*.17,w*.17,w*.34):
            mesh.box((x,front+facing*.055,1.9),(3.12,.18,3.65),"metal")
            for j in range(1,12):
                mesh.box((x,front+facing*.16,.30+j*.28),(3.02,.05,.038),"aluminium")
            mesh.box((x,front+facing*.20,3.82),(3.23,.22,.15),"yellow")
            for i in (-1,1):
                mesh.box((x+i*1.63,front+facing*.16,.29),(.065,.32,.57),"yellow")
        mesh.box((0,d*.17,h-.20),(w*.62,1.8,.26),"solar")
    sign_y = front+facing*(.54 if kind in ("library","innovation_center") else .17)
    mesh.box((0, sign_y, 3.58),(min(w*.63,15),.10,.66),"ink")
    mesh.solid(spec["building_id"])
    rotation = (math.pi/2,0,0 if facing<0 else math.pi)
    label(title,(0,sign_y+facing*.055,3.41),.48,"marking",rotation)
