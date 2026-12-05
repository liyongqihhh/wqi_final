"""Batched Blender meshes with a compact project-owned material palette."""
import math

import bpy


PALETTE = {
    "concrete": (.67, .71, .73), "ivory": (.88, .87, .80),
    "terracotta": (.51, .24, .13), "glass": (.12, .33, .47),
    "sky_glass": (.28, .56, .66), "metal": (.21, .25, .28),
    "aluminium": (.52, .64, .68), "roof": (.29, .35, .39),
    "solar": (.026, .085, .20), "asphalt": (.16, .19, .21),
    "marking": (.93, .94, .87), "yellow": (.94, .68, .15),
    "grass": (.27, .39, .19), "soil": (.24, .15, .095),
    "leaves": (.10, .32, .17), "lime": (.35, .56, .22),
    "pine": (.075, .20, .15), "wood": (.38, .22, .12),
    "ink": (.055, .085, .10), "red": (.69, .15, .10),
    "blue": (.06, .31, .62), "teal": (.075, .48, .45),
    "skin": (.64, .40, .24), "cream": (.91, .77, .53),
    "pool_wall": (.27, .36, .38), "pool_coping": (.74, .77, .73),
    "pool_shallows": (.16, .52, .59), "pool_mid": (.073, .38, .51),
    "pool_water": (.035, .26, .40), "pool_glint": (.12, .40, .49),
}


def material(name):
    current = bpy.data.materials.get(name)
    if current:
        return current
    result = bpy.data.materials.new(name)
    result.diffuse_color = (*PALETTE[name], 1)
    result.use_nodes = True
    shader = result.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value = result.diffuse_color
    gloss = "glass" in name or name in ("solar", "pool_water", "pool_mid")
    shader.inputs["Roughness"].default_value = .23 if gloss else .68
    shader.inputs["Metallic"].default_value = .45 if name in ("aluminium", "metal") else 0.
    # Opaque tinted glass avoids sorting artifacts in Gazebo and extraneous rendering overdraw.
    return result


class Mesh:
    def __init__(self):
        self.vertices = []
        self.faces = []
        self.colors = []

    def face_set(self, vertices, faces, color):
        offset = len(self.vertices)
        self.vertices.extend(vertices)
        self.faces.extend(tuple(offset + i for i in face) for face in faces)
        self.colors.extend([color] * len(faces))

    def box(self, center, size, color, yaw=0.):
        x, y, z = center
        w, d, h = [v/2 for v in size]
        c, s = math.cos(yaw), math.sin(yaw)
        points = [(x+c*u-s*v, y+s*u+c*v, z+t) for t in (-h,h)
                  for u,v in ((-w,-d),(w,-d),(w,d),(-w,d))]
        self.face_set(points, ((3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),
                              (2,3,7,6),(3,0,4,7)), color)

    def segment(self, a, b, width, height, color):
        direction = tuple(y-x for x,y in zip(a,b))
        length = math.hypot(*direction[:2])
        if length > 1e-6:
            self.box(tuple((x+y)/2 for x,y in zip(a,b)), (length,width,height),
                     color, math.atan2(direction[1], direction[0]))

    def cylinder(self, center, radius, height, color, sides=10, top_scale=1., axis="z"):
        x,y,z = center
        points = []
        for upper in (False, True):
            r = radius * (top_scale if upper else 1.)
            for i in range(sides):
                a = 2*math.pi*i/sides
                u,v,w = r*math.cos(a), r*math.sin(a), height*(.5 if upper else -.5)
                points.append((x+u,y+v,z+w) if axis == "z" else (x+u,y-w,z+v))
        faces = [tuple(reversed(range(sides))), tuple(range(sides,2*sides))]
        faces += [(i,(i+1)%sides,(i+1)%sides+sides,i+sides) for i in range(sides)]
        self.face_set(points, faces, color)

    def solid(self, name):
        data = bpy.data.meshes.new(name)
        data.from_pydata(self.vertices, [], self.faces)
        data.update()
        obj = bpy.data.objects.new(name, data)
        bpy.context.collection.objects.link(obj)
        colors = list(dict.fromkeys(self.colors))
        for color in colors:
            data.materials.append(material(color))
        for polygon, color in zip(data.polygons, self.colors):
            polygon.material_index = colors.index(color)
        return obj


def label(text, location, size, color="marking", rotation=(math.pi/2,0,0)):
    curve = bpy.data.curves.new(text, "FONT")
    curve.body, curve.align_x, curve.size = text, "CENTER", size
    obj = bpy.data.objects.new(text, curve)
    bpy.context.collection.objects.link(obj)
    obj.location, obj.rotation_euler = location, rotation
    curve.materials.append(material(color))
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.convert(target="MESH")
    obj.select_set(False)
    return obj
