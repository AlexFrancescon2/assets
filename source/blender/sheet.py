"""
Contact sheet of GLBs side by side, drawn as the board draws them (width x2, height by scale).

  blender -b -P scripts/blender/sheet.py -- out.png a.glb b.glb ...
"""
import sys
import os
import math
import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:]
out, files = argv[0], argv[1:]
bpy.ops.wm.read_factory_settings(use_empty=True)
for i, f in enumerate(files):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=f)
    new = [o for o in bpy.data.objects if o not in before]
    root = [o for o in new if o.parent is None][0]
    root.scale = tuple(float(v) for v in os.environ.get("SHEET_SCALE", "2.0,3.06,2.0").split(","))  # trees: what the board does to an oak of 26ft
    root.location = (i * 3.4, 0, 0)
sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"
sh = sc.display.shading
sh.light = "STUDIO"
sh.color_type = "VERTEX"
sh.show_shadows = True
sh.shadow_intensity = 0.5
sc.render.resolution_x = 300 * len(files)
sc.render.resolution_y = 600
sc.world = bpy.data.worlds.new("w")
sc.world.color = (0.62, 0.74, 0.86)
cam = bpy.data.objects.new("c", bpy.data.cameras.new("c"))
sc.collection.objects.link(cam)
cam.data.type = "ORTHO"
n = len(files)
cam.data.ortho_scale = 3.4 * n + 0.4
mid = (n - 1) * 1.7
cam.location = (mid, -16, 6.2)
cam.rotation_euler = (math.radians(78), 0, 0)
sc.camera = cam
sc.render.filepath = out
bpy.ops.render.render(write_still=True)
