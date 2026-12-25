"""Export the supplied Re-HackS LDraw assembly through Blender's Python API."""

import argparse
from contextlib import contextmanager
import hashlib
import json
import math
from pathlib import Path
import sys

import bpy
from mathutils import Matrix, Vector


# Imported assembly: front = -Y, left = +X, up = +Z. Webots uses +X, +Y, +Z.
WEBOTS_FRAME = Matrix(((0, -1, 0), (1, 0, 0), (0, 0, 1)))
ROOT = "00000_HackSPi.mpd"
REAR = "00001_ReHackSM6_RearChassis.ldr"
ARM = "00209_HackSPi_DachsM5_Arm.ldr"
UPPER_BODY = "00145_ReHackSM6_Body.ldr"
BALL = "00004_52629.dat"
LEFT_TIRE = "00123_39367p01.dat"
RIGHT_TIRE = "00096_39367p01.dat"


def vector_json(vector):
    return [round(value, 8) for value in vector]


def bpy_objects(root):
    return [obj for obj in root.children_recursive if obj.type == "MESH"]


def mesh_points(obj):
    return [obj.matrix_world @ vertex.co for vertex in obj.data.vertices]


def bounding_box(points):
    return [[round(fn(point[axis] for point in points), 8) for axis in range(3)] for fn in (min, max)]


def radial_extent(points, midpoint, axis):
    return max((point - midpoint).cross(axis).length for point in points)


def wheel_geometry(tire):
    center = tire.matrix_world.translation
    axis = (tire.matrix_world.to_3x3() @ Vector((0, 0, 1))).normalized()
    points = mesh_points(tire)
    projections = [(point - center).dot(axis) for point in points]
    return center, axis, radial_extent(points, center, axis), max(projections) - min(projections)


@contextmanager
def export_mesh(obj, depsgraph, lightweight):
    modifiers = []
    if lightweight:
        planar = obj.modifiers.new("Webots planar simplification", "DECIMATE")
        planar.decimate_type = "DISSOLVE"
        planar.angle_limit = math.radians(2)
        planar.delimit = {"MATERIAL", "SHARP"}
        modifiers.append(planar)
        if len(obj.data.polygons) > 400:
            collapse = obj.modifiers.new("Webots polygon reduction", "DECIMATE")
            collapse.ratio = 0.12
            modifiers.append(collapse)
        depsgraph.update()

    evaluated = obj.evaluated_get(depsgraph)
    mesh = evaluated.to_mesh()
    try:
        yield mesh, evaluated.matrix_world
    finally:
        evaluated.to_mesh_clear()
        for modifier in reversed(modifiers):
            obj.modifiers.remove(modifier)


def export_obj(path, objects, origin, meters_per_unit, depsgraph, lightweight=False):
    normal_indexes = {}
    materials = {}
    faces_by_material = {}
    vertex_index = 0
    face_count = 0
    with path.open("w", encoding="ascii", newline="\n") as stream:
        stream.write(f"# Re-HackS evaluated Blender mesh, local coordinates in metres\nmtllib {path.stem}.mtl\n")
        for obj in objects:
            with export_mesh(obj, depsgraph, lightweight) as (mesh, transform):
                if not mesh or not mesh.polygons:
                    continue
                mesh.calc_loop_triangles()
                if hasattr(mesh, "calc_normals_split"):
                    mesh.calc_normals_split()
                rotation = WEBOTS_FRAME @ transform.to_3x3()
                normal_matrix = rotation.inverted().transposed()
                mirrored = rotation.determinant() < 0
                indices = {}
                # LDraw の条件線など、面に使われない頂点は OBJ に含めない。
                for tri in mesh.loop_triangles:
                    for index in tri.vertices:
                        if index not in indices:
                            point = ((WEBOTS_FRAME @ (transform @ mesh.vertices[index].co))
                                     * meters_per_unit - origin)
                            vertex_index += 1
                            indices[index] = vertex_index
                            stream.write("v %.7f %.7f %.7f\n" % tuple(point))
                if not lightweight:
                    stream.write(f"o {obj.name}\n")
                last_material = None
                for tri in mesh.loop_triangles:
                    if tri.material_index >= len(mesh.materials) or mesh.materials[tri.material_index] is None:
                        raise ValueError(f"Missing material on {obj.name}")
                    material = mesh.materials[tri.material_index]
                    materials[material.name] = material
                    if not lightweight and material.name != last_material:
                        stream.write(f"usemtl {material.name}\n")
                        last_material = material.name
                    refs = []
                    for loop_index in tri.loops:
                        loop = mesh.loops[loop_index]
                        normal = (mesh.corner_normals[loop_index].vector
                                  if hasattr(mesh, "corner_normals") else loop.normal)
                        normal = (normal_matrix @ normal).normalized()
                        key = tuple(round(value, 5) + 0.0 for value in normal)
                        index = normal_indexes.get(key)
                        if index is None:
                            index = len(normal_indexes) + 1
                            normal_indexes[key] = index
                            stream.write("vn %.5f %.5f %.5f\n" % key)
                        refs.append(f"{indices[loop.vertex_index]}//{index}")
                    if mirrored:
                        refs.reverse()
                    face = "f " + " ".join(refs) + "\n"
                    if lightweight:
                        faces_by_material.setdefault(material.name, []).append(face)
                    else:
                        stream.write(face)
                    face_count += 1
        # 描画の呼び出し回数を減らすため、可動部ごとに同じ材質の面をまとめる。
        for name, faces in faces_by_material.items():
            stream.write(f"usemtl {name}\n")
            stream.writelines(faces)
    if not face_count:
        raise ValueError(f"No faces exported for {path.stem}")

    # ImportLDraw のパレット色（Blender の線形 RGB）を各面の材質に残す。
    with path.with_suffix(".mtl").open("w", encoding="ascii", newline="\n") as stream:
        for name, material in sorted(materials.items()):
            red, green, blue, opacity = material.diffuse_color
            stream.write(f"newmtl {name}\nKd {red:.7f} {green:.7f} {blue:.7f}\n"
                         f"Ks 0.12 0.12 0.12\nNs 40\nd {opacity:.6f}\nillum 2\n\n")
    return {"mesh_objects": len(objects), "vertices": vertex_index, "triangles": face_count,
            "materials": sorted(materials)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--light", action="store_true", help="simplify and batch the visual meshes")
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    args.output.mkdir(parents=True, exist_ok=True)
    scene = bpy.context.scene
    if scene.unit_settings.system != "METRIC":
        raise ValueError("ReHackS.blend must specify its metric unit scale")
    meters = scene.unit_settings.scale_length
    objects = scene.objects
    root = objects[ROOT]
    included = set(bpy_objects(root))
    left, right = objects[LEFT_TIRE], objects[RIGHT_TIRE]
    left_center, left_axis, left_radius, left_width = wheel_geometry(left)
    right_center, right_axis, right_radius, right_width = wheel_geometry(right)
    if not all(abs(radius * meters - 0.028) < 0.0001 for radius in (left_radius, right_radius)):
        raise ValueError("Wheel vertices do not match the documented 56 mm tyre diameter")
    if abs(left_axis.dot(right_axis)) < 0.99999 or abs(left_axis.x) < 0.99999:
        raise ValueError("The wheel axes do not match the imported assembly frame")

    wheel_midpoint = (left_center + right_center) / 2
    datum = WEBOTS_FRAME @ wheel_midpoint * meters
    datum.z -= (left_radius + right_radius) * meters / 2

    def relative_blender(point):
        return WEBOTS_FRAME @ point * meters - datum

    arm_origin = relative_blender(objects[ARM].matrix_world.translation)
    ball = objects[BALL]
    ball_origin = relative_blender(ball.matrix_world.translation)
    rear = set(bpy_objects(objects[REAR])) - {ball}
    arm = set(bpy_objects(objects[ARM]))
    outputs = {
        "left_wheel": ({objects[name] for name in (LEFT_TIRE, "00119_u9363p01.dat",
                                                    "00122_4519.dat", "00124_41669.dat")}, relative_blender(left_center)),
        "right_wheel": ({objects[name] for name in (RIGHT_TIRE, "00092_u9363p01.dat",
                                                     "00095_4519.dat", "00097_41669.dat")}, relative_blender(right_center)),
        "arm": (arm, arm_origin),
        "rear_frame": (rear, Vector((0, 0, 0))),
        "caster_ball": ({ball}, ball_origin),
        "upper_body": (set(bpy_objects(objects[UPPER_BODY])) - arm, Vector((0, 0, 0))),
    }
    fixed = set().union(*(group for group, _ in outputs.values()))
    if len(fixed) != sum(len(group) for group, _ in outputs.values()) or not fixed <= included:
        raise ValueError("Part groups overlap or contain non-assembly objects")
    outputs["chassis"] = (included - fixed, Vector((0, 0, 0)))

    probe = {}
    for name, source in (("hub", "00147_45601p02.dat"), ("distance_lens", "00187_u9465.dat"),
                         ("color_face", "00224_u9406.dat"), ("force_pad", "00027_15535.dat")):
        probe[name] = vector_json(relative_blender(objects[source].matrix_world.translation))
    probe["distance_lens"][1] = 0.0  # 中央1台の仮想距離計を二つの窓の中間に配置する。

    depsgraph = bpy.context.evaluated_depsgraph_get()
    components = {}
    for name, (group, origin) in outputs.items():
        ordered = sorted(group, key=lambda obj: obj.name)
        components[name] = export_obj(args.output / f"{name}.obj", ordered, datum + origin, meters,
                                      depsgraph, lightweight=args.light)
        components[name]["origin_m"] = vector_json(origin)
        components[name]["bounds_m"] = bounding_box([relative_blender(p) - origin for obj in ordered for p in mesh_points(obj)])
        print(f"{name}: {components[name]['mesh_objects']} parts, {components[name]['triangles']} triangles", flush=True)

    source = Path(bpy.data.filepath)
    report = {
        "source": source.name,
        "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "meters_per_blender_unit": meters,
        "axes": {"forward": "Blender -Y", "left": "Blender +X", "up": "Blender +Z"},
        "track_m": round((left_center - right_center).length * meters, 8),
        "tire_diameter_m": round((left_radius + right_radius) * meters, 8),
        "tire_width_m": round((left_width + right_width) * meters / 2, 8),
        "wheel_axis_webots": [0, 1, 0],
        "arm_axis_webots": vector_json(WEBOTS_FRAME @ (objects[ARM].matrix_world.to_3x3() @ Vector((1, 0, 0))).normalized()),
        "caster_radius_m": round(max((p - ball.matrix_world.translation).length for p in mesh_points(ball)) * meters, 8),
        "sensors_m": probe,
        "excluded_objects": sorted(obj.name for obj in objects if obj != root and obj not in root.children_recursive),
        "components": components,
    }
    if args.light:
        report["visual_profile"] = "light"
    (args.output / "geometry.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
