"""Ground and airborne visual assets. Runtime motion remains the Gazebo plugin's."""
import math

from geometry import Mesh


GROUND = ("pedestrian", "student", "pedestrian_pair", "car", "bus", "delivery_vehicle")
AIR = ("aerial_drone", "multirotor", "bird_flock")
VEHICLE_SIZES = {"car": (3.6,1.65,1.38), "bus": (4.2,1.80,2.20),
                 "delivery_vehicle": (3.9,1.75,2.03)}


def build(kind):
    m=Mesh()
    if kind in GROUND[:3]:
        people=[(0,0,"blue")] if kind=="pedestrian" else [(0,0,"teal")]
        if kind=="pedestrian_pair":
            people=[(0,-.22,"red"),(.12,.22,"blue")]
        for x,y,color in people:
            m.cylinder((x,y,1.52),.122,.24,"skin",10,.76)
            m.cylinder((x,y,1.64),.121,.069,"ink",10,.63)
            m.box((x,y,1.26),(.28,.35,.44),color)
            for side in (-1,1):
                m.box((x+.035*side,y+side*.19,1.22),(.12,.095,.34),color)
                m.box((x+.05*side,y+side*.20,.99),(.10,.075,.18),"skin")
                m.box((x+.13*side,y+side*.086,.55),(.15,.13,.68),"ink")
                m.box((x+.15*side+.078,y+side*.086,.16),(.24,.145,.13),"ivory")
            if kind=="student":
                m.box((x-.18,y,1.24),(.16,.28,.36),"yellow")
    elif kind in VEHICLE_SIZES:
        l,w,h=VEHICLE_SIZES[kind]
        body="red" if kind=="car" else "teal" if kind=="bus" else "ivory"
        m.box((0,0,.49),(l,w,.59),body)
        m.box((0,0,.27),(l+.06,w+.03,.16),"ink")
        if kind=="delivery_vehicle":
            m.box((-.56,0,1.22),(l*.57,w*.97,1.49),"ivory")
            m.box((-.58,0,1.37),(l*.57+.012,w*.99,.24),"blue")
            m.box((l*.23,0,1.09),(l*.37,w*.91,.77),body)
            m.box((l*.415,0,1.19),(.045,w*.83,.39),"glass")
        else:
            cabin=l*(.57 if kind=="car" else .91)
            m.box((-.04,0,(.83+h)/2),(cabin,w*.90,h-.83),"glass")
            m.box((-.04,0,h-.04),(cabin+.08,w*.94,.09),body)
            for i in (-2,-1,0,1,2):
                m.box((i*cabin/5,0,h-.32),(.07,w*.92,.51),body)
        for x in (-l*.30,l*.30):
            for y in (-w/2+.04,w/2-.04):
                m.cylinder((x,y,.30),.30,.21,"ink",16,axis="y")
                m.cylinder((x,y+math.copysign(.112,y),.30),.16,.025,"aluminium",12,axis="y")
        for side in (-1,1):
            m.box((l*.5+.02,side*w*.33,.58),(.05,.28,.15),"marking")
            m.box((-l*.50-.02,side*w*.33,.58),(.05,.26,.15),"red")
    elif kind in AIR[:2]:
        n=4 if kind=="aerial_drone" else 6
        m.box((0,0,0),(.43,.31,.18),"ivory" if n==4 else "ink")
        m.box((.08,0,-.12),(.19,.19,.11),"metal")
        m.cylinder((0,0,.112),.086,.09,"blue",10)
        for i in range(n):
            a=math.tau*(i+.5)/n
            x,y=.47*math.cos(a),.47*math.sin(a)
            m.segment((0,0,.01),(x,y,.01),.062,.054,"ink")
            m.cylinder((x,y,.052),.071,.09,"metal",12)
            m.box((x,y,.106),(.27,.038,.017),"ink",a+1)
            m.cylinder((x,y,-.032),.039,.023,"teal" if x>0 else "red",8)
    elif kind=="bird_flock":
        for x,y,z in ((0,0,0),(-.48,.55,.12),(-.64,-.52,-.08)):
            m.box((x,y,z),(.29,.11,.10),"ink")
            for side in (-1,1):
                m.face_set([(x+.11,y,z),(x+.02,y+side*.22,z+.18),
                            (x-.16,y+side*.47,z+.01),(x-.09,y,z)],
                           [(0,1,2,3),(3,2,1,0)],"metal")
    else:
        raise ValueError(kind)
    return m.solid(kind)
