"""Road ribbons and reusable streetscape scenery."""
import math
import xml.etree.ElementTree as ET

from geometry import Mesh, label


def distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def paint(mesh, center, length, width, yaw, color):
    x, y, z = center
    c, s = math.cos(yaw), math.sin(yaw)
    points = [(x+c*u-s*v, y+s*u+c*v, z)
              for u,v in ((-length/2,-width/2), (length/2,-width/2),
                          (length/2,width/2), (-length/2,width/2))]
    mesh.face_set(points, [(0,1,2,3)], color)


def roadway(manifest, original):
    mesh = Mesh()
    link = ET.parse(original).find("world/model[@name='regional_roads']/link")
    for visual in link.findall("visual"):
        x,y,z,_,_,yaw = map(float, visual.findtext("pose").split())
        if visual.find("geometry/box") is not None:
            size = tuple(map(float, visual.findtext("geometry/box/size").split()))
            mesh.box((x,y,z), size, "asphalt", yaw)
        else:
            mesh.cylinder((x,y,z), float(visual.findtext("geometry/cylinder/radius")),
                          float(visual.findtext("geometry/cylinder/length")), "asphalt", 32)

    roads = [(road["name"], road["width"], list(zip(road["sampled_points"],
                                                    road["sampled_points"][1:])))
             for road in manifest["roads"]]
    for name, width, segments in roads:
        if width < 6:
            continue
        for a, b in segments:
            length = math.dist(a,b)
            # Curve samples and tiny access stubs carry no separate strips.
            if length < 7.0:
                continue
            ux,uy = (b[0]-a[0])/length, (b[1]-a[1])/length
            yaw = math.atan2(uy,ux)

            def location(station, offset):
                return a[0]+ux*station-uy*offset, a[1]+uy*station+ux*offset, .025

            def crossing(station, offset):
                x, y, _ = location(station, offset)
                if any(abs(x-center[0]) < size[0]/2+.6 and abs(y-center[1]) < size[1]/2+.6
                       for center,size in manifest["paved_areas"]):
                    return True
                return any(other != name and any(distance((x,y),c,d) < other_width/2+.65
                                                 for c,d in pieces)
                           for other,other_width,pieces in roads)

            for station in range(3, int(length)-2, 4):
                if all(not crossing(station+end,0.) for end in (-.9,.9)):
                    paint(mesh, location(station,0.), 1.7, .095, yaw, "yellow")

            # Lengthwise paint is flush and stops at bends, merges and pads.
            # Merge adjacent accepted samples into a single line per stretch.
            for offset in (width/2-.36, -width/2+.36):
                first = None
                steps = math.ceil((length-4.6)/.35)
                step_size = (length-4.6)/steps
                for step in range(steps+1):
                    station = 2.3 + step*step_size
                    clear = step < steps and not any(crossing(station+d,offset)
                                                     for d in (0.,step_size/2,step_size))
                    if clear and first is None:
                        first = station
                    elif not clear and first is not None:
                        if station-first >= 2.0:
                            paint(mesh, location((first+station)/2,offset), station-first,
                                  .075, yaw, "marking")
                        first = None

    for key,region in {"hub":manifest["hub"],**manifest["regions"]}.items():
        x,y=region["depot_pose"][:2]
        w,d=region["paved_size"]
        for side in (-1,1):
            for offset in (-.1,.12):
                mesh.box((x+side*(w/2-.47),y+offset*d,.009),(.075,d*.34,.005),"marking")
            mesh.box((x+side*(w/2-.47),y-.04*d,.009),(.34,.07,.006),"yellow")
        if key=="hub":
            mesh.cylinder((x,y,.008),2.22,.005,"ink",32)
            for angle in range(0,360,18):
                a=math.radians(angle)
                mesh.box((x+2.27*math.cos(a),y+2.27*math.sin(a),.011),
                         (.24,.105,.006),"yellow",a+math.pi/2)
            label("UGV 00  /  CARGO",(x+4.9,y-2.36,.025),.32,rotation=(0,0,0))
    mesh.solid("registered_roads")
    central_pool(manifest)


def central_pool(manifest):
    """Fit a visual reflecting pool inside the original central traffic loop."""
    ring = next(road for road in manifest["roads"] if road["name"] == "main_ring")
    xs, ys = zip(*ring["points"])
    cx, cy = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
    setback = ring["width"]/2 + 4.75
    half_width = (max(xs)-min(xs))/2 - setback
    half_depth = (max(ys)-min(ys))/2 - setback
    corner = 4.75

    def perimeter(inset, height):
        w, d, r = half_width-inset, half_depth-inset, corner-inset
        points = []
        for quadrant, (x_sign,y_sign) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
            x, y = cx+x_sign*(w-r), cy+y_sign*(d-r)
            for step in range(13):
                angle = (quadrant+step/12)*math.pi/2
                points.append((x+r*math.cos(angle), y+r*math.sin(angle), height))
        return points

    pool = Mesh()
    # Outer wall, coping and inset waterline. Each surface shares an exact
    # boundary with the next one, avoiding overlapping camera-depth planes.
    contours = [perimeter(inset, height) for inset,height in
                ((0.,-.070),(0.,.20),(.40,.20),(.48,.067),(1.02,.067),(1.55,.067))]
    size = len(contours[0])
    strip = [(i,(i+1)%size,(i+1)%size+size,i+size) for i in range(size)]
    for outer, inner, color in zip(contours, contours[1:],
                                    ("pool_wall","pool_coping","pool_wall",
                                     "pool_shallows","pool_mid")):
        pool.face_set(outer+inner, strip, color)
    pool.face_set(contours[-1], [tuple(range(size))], "pool_water")
    # A few muted sky streaks give the large surface depth at oblique angles.
    for x,y,length,width in ((-16,2,5.5,.095),(-11,-4.2,7.0,.06),(-2,4.7,5.0,.073),
                              (3,-5,9.5,.085),(10,.8,7.2,.07),(16,4,4.8,.066),
                              (-7,.6,3.2,.045),(13,-3.6,4.0,.05)):
        paint(pool,(cx+x,cy+y,.079),length,width,0.03,"pool_glint")
    pool.solid("central_reflecting_pool")


def scenery(kind):
    m=Mesh()
    if kind in ("pine","shade_tree","palm"):
        heights={"pine":4.2,"shade_tree":3.7,"palm":4.65}
        h=heights[kind]
        m.cylinder((0,0,h*.45),.16,h*.9,"wood",9,.58)
        if kind=="pine":
            for i in range(4):
                m.cylinder((0,0,1.5+i*.69),1.1-i*.19,1.53,
                           "pine" if i%2==0 else "leaves",11,.05)
        elif kind=="shade_tree":
            for x,y,z,r in ((0,0,3.5,1),(.62,0,2.9,.83),(-.58,.42,3.05,.78),(.05,-.57,2.95,.83)):
                m.cylinder((x,y,z),r,1.38,"lime" if x>0 else "leaves",9,.47)
        else:
            for i in range(9):
                a=i*math.tau/9
                c,s=math.cos(a), math.sin(a)
                m.face_set([(0,0,h),(.73*c+.21*s,.73*s-.21*c,h+.19),
                            (1.45*c,1.45*s,h-.29),(.73*c-.21*s,.73*s+.21*c,h+.19)],
                           [(0,1,2,3),(3,2,1,0)], "lime" if i%3 else "leaves")
    elif kind=="planter":
        m.box((0,0,.13),(2.35,1.13,.26),"concrete")
        m.box((0,0,.27),(2.24,1.02,.075),"soil")
        for i in range(5):
            m.cylinder(((i-2)*.38,0,.47),.27,.42,"leaves" if i%2 else "lime",8,.44)
        for i in (-1,1):
            m.cylinder((i*.69,-.33,.47),.09,.21,"red",7,.52)
    elif kind=="lawn":
        m.box((0,0,.022),(6.0,4.0,.033),"grass")
    elif kind=="lamp":
        m.cylinder((0,0,1.68),.071,3.36,"metal",8)
        m.box((.22,0,3.34),(.56,.095,.095),"metal")
        m.box((.48,0,3.30),(.32,.23,.09),"ivory")
    elif kind=="bench":
        for x in (-.65,.65):
            m.box((x,0,.21),(.12,.48,.42),"metal")
            m.box((x,.19,.66),(.09,.10,.66),"metal")
        for i in range(4):
            m.box((0,-.16+i*.09,.48),(1.62,.075,.093),"wood")
        for z in (.66,.80):
            m.box((0,.23,z),(1.62,.075,.108),"wood")
    elif kind=="bin":
        m.cylinder((0,0,.38),.23,.76,"metal",12,1.12)
        m.cylinder((0,0,.80),.27,.105,"teal",12,.95)
        m.box((0,-.245,.66),(.22,.04,.10),"ink")
    elif kind in ("sign","signal"):
        m.cylinder((0,0,1.35),.066,2.70,"metal",10)
        if kind=="signal":
            m.box((0,0,2.65),(.31,.23,.72),"ink")
            for i,color in enumerate(("red","yellow","lime")):
                m.cylinder((0,-.13,2.87-i*.22),.083,.075,color,10,axis="y")
        else:
            m.box((0,0,2.18),(.88,.10,.40),"blue")
            label("CAMPUS",(0,-.065,2.13),.13)
    elif kind=="bike_rack":
        for i in range(5):
            x=(i-2)*.38
            for y in (-.21,.21):
                m.cylinder((x,y,.32),.025,.64,"metal",8)
            m.box((x,0,.648),(.05,.46,.05),"metal")
    elif kind=="dining_set":
        m.cylinder((0,0,.69),.53,.085,"wood",12)
        m.cylinder((0,0,.37),.055,.72,"metal",8)
        m.cylinder((0,0,2.09),.94,.33,"cream",12,.12)
        m.cylinder((0,0,1.3),.024,1.5,"metal",8)
        for angle in range(0,360,120):
            a=math.radians(angle); x,y=.76*math.cos(a),.76*math.sin(a)
            m.box((x,y,.45),(.38,.36,.08),"teal",a)
            for dx in (-.12,.12):
                m.box((x+dx,y,.22),(.045,.25,.44),"metal",a)
    elif kind=="cargo_rack":
        for x in (-.84,.84):
            for y in (-.33,.33):
                m.box((x,y,.91),(.08,.08,1.82),"metal")
        for i in range(3):
            z=.21+i*.58
            m.box((0,0,z),(1.76,.78,.08),"yellow")
            for j in (-1,1):
                m.box((j*.43,.04,z+.21),(.47,.54,.32),"cream")
                m.box((j*.43,.04,z+.374),(.074,.54,.015),"marking")
    elif kind=="court":
        m.box((0,0,.015),(11,6.5,.019),"teal")
        for x in (-5.35,0,5.35):
            m.box((x,0,.03),(.065,6.25,.01),"marking")
        for y in (-3.1,3.1):
            m.box((0,y,.03),(10.73,.065,.01),"marking")
        for x in (-4.98,4.98):
            sign=math.copysign(1,x)
            m.cylinder((x,0,1.37),.06,2.74,"metal",9)
            m.box((x-sign*.11,0,2.64),(.12,1.07,.64),"ivory")
            m.cylinder((x-sign*.39,0,2.48),.22,.055,"red",12)
    elif kind=="overhead_wire":
        for x in (-4.,4.):
            m.cylinder((x,0,3.5),.13,7.,"metal",10)
            m.box((x,0,6.68),(.10,1.20,.11),"metal")
        for y in (-.38,0,.38):
            m.box((0,y,6.67),(8.0,.037,.037),"ink")
    else:
        raise ValueError(kind)
    m.solid(kind)
