import numpy as np
def write_dae(path, parts):
    """parts: list of (name, trimesh.Trimesh in metres, (r,g,b) 0-1). Collada 1.4.1, Z up."""
    fx, mats, geoms, nodes = [], [], [], []
    for name, m, rgb in parts:
        r, g, b = rgb
        fx.append(f'<effect id="{name}-fx"><profile_COMMON><technique sid="common"><phong>'
                  f'<ambient><color>{r*.4:.4f} {g*.4:.4f} {b*.4:.4f} 1</color></ambient>'
                  f'<diffuse><color>{r:.4f} {g:.4f} {b:.4f} 1</color></diffuse>'
                  f'<specular><color>0.15 0.15 0.15 1</color></specular><shininess><float>20</float></shininess>'
                  f'</phong></technique></profile_COMMON></effect>')
        mats.append(f'<material id="{name}-mat" name="{name}"><instance_effect url="#{name}-fx"/></material>')
        v = m.vertices; n = m.face_normals; f = m.faces
        pos = " ".join(f"{x:.6f}" for x in v.ravel()); nor = " ".join(f"{x:.5f}" for x in n.ravel())
        idx = " ".join(f"{a} {i} {b2} {i} {c} {i}" for i, (a, b2, c) in enumerate(f))
        geoms.append(
            f'<geometry id="{name}-geo" name="{name}"><mesh>'
            f'<source id="{name}-pos"><float_array id="{name}-pos-a" count="{v.size}">{pos}</float_array>'
            f'<technique_common><accessor source="#{name}-pos-a" count="{len(v)}" stride="3">'
            f'<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>'
            f'<source id="{name}-nor"><float_array id="{name}-nor-a" count="{n.size}">{nor}</float_array>'
            f'<technique_common><accessor source="#{name}-nor-a" count="{len(n)}" stride="3">'
            f'<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>'
            f'<vertices id="{name}-vtx"><input semantic="POSITION" source="#{name}-pos"/></vertices>'
            f'<triangles material="{name}-sym" count="{len(f)}">'
            f'<input semantic="VERTEX" source="#{name}-vtx" offset="0"/><input semantic="NORMAL" source="#{name}-nor" offset="1"/>'
            f'<p>{idx}</p></triangles></mesh></geometry>')
        nodes.append(f'<node id="{name}" name="{name}"><instance_geometry url="#{name}-geo"><bind_material><technique_common>'
                     f'<instance_material symbol="{name}-sym" target="#{name}-mat"/></technique_common></bind_material></instance_geometry></node>')
    doc = ('<?xml version="1.0" encoding="utf-8"?>\n'
           '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
           '<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>'
           f'<library_effects>{"".join(fx)}</library_effects><library_materials>{"".join(mats)}</library_materials>'
           f'<library_geometries>{"".join(geoms)}</library_geometries>'
           f'<library_visual_scenes><visual_scene id="scene">{"".join(nodes)}</visual_scene></library_visual_scenes>'
           '<scene><instance_visual_scene url="#scene"/></scene></COLLADA>\n')
    open(path, "w").write(doc)
