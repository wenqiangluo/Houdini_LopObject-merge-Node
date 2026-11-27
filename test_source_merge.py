import os
import tempfile
from pathlib import Path

import hou
from pxr import Sdf, Usd, UsdGeom


node_type = "objmergelop"
operator_type = hou.lopNodeTypeCategory().nodeType(node_type)
if operator_type is None:
    raise RuntimeError(
        "Node type was not registered. Add the built DSO directory to "
        "HOUDINI_DSO_PATH before starting Houdini."
    )

assert operator_type.minNumInputs() == 0
assert operator_type.maxNumInputs() == 0
assert operator_type.icon() == "LOP_objmergelop"

probe = hou.node("/stage").createNode(node_type, "ui_probe")
source_template = probe.parm("sourcelop").parmTemplate()
source_tags = source_template.tags()
primitives_template = probe.parm("primitives").parmTemplate()
primitives_tags = primitives_template.tags()

# Source: Houdini's native node-reference control with no operator filter.
assert source_template.label() == "Source LOP / SOP"
assert source_template.stringType() == hou.stringParmType.NodeReference
assert "opfilter" not in source_tags
assert source_tags["oprelative"] == "."
assert "script_action" not in source_tags
assert "script_action_icon" not in source_tags

# Primitives: native Configure Primitives button and pattern menu.
assert primitives_template.name() == "primitives"
assert primitives_template.label() == "Primitives"
assert primitives_template.menuType() == hou.menuType.StringToggle
assert primitives_tags.get("script_action_icon") == "BUTTONS_reselect"
assert primitives_tags.get("sidefx::usdpathtype") == "primlist"
select_script = primitives_tags["script_action"]
assert "loputils.selectPrimsInParm(kwargs, True" in select_script
assert "allowinstanceproxies=True" in select_script
assert "lopparmname='sourcelop'" in select_script
assert "forcepickerwindow" not in select_script
select_help = primitives_tags["script_action_help"]
assert "Ctrl-click" in select_help
assert "Shift-click" in select_help
assert "Alt-click" in select_help
assert "sidefx::usdpathinput" not in primitives_tags
assert "autoscope" not in primitives_tags
compile(select_script, "<primitive chooser>", "exec")

parameter_group = probe.parmTemplateGroup()
assert parameter_group.findFolder("Xr Toolkit") is None
native_sop_import = hou.node("/stage").createNode(
    "sopimport", "native_style_probe")
assert probe.parm("copycontents").menuItems() == \
    native_sop_import.parm("copycontents").menuItems()
assert probe.parm("copycontents").menuLabels() == \
    native_sop_import.parm("copycontents").menuLabels()
assert probe.parm("copycontents").menuItems() == ("off", "merge", "on")
assert probe.parm("copycontents").evalAsString() == \
    native_sop_import.parm("copycontents").evalAsString()
assert probe.parm("enable_pathprefix").evalAsInt() == 1
assert probe.parm("pathprefix").unexpandedString() == "/$OS"
assert probe.parm("pathprefix").evalAsString() == "/ui_probe"
assert not probe.parm("pathprefix").isDisabled()

native_pattern = hou.node("/stage").createNode(
    "configureprimitive", "native_pattern_probe").parm("primpattern")
assert probe.parm("primitives").menuItems() == native_pattern.menuItems()
assert probe.parm("primitives").menuLabels() == native_pattern.menuLabels()
assert len(native_pattern.menuItems()) == 11
assert "%type:Mesh" in native_pattern.menuItems()
dso_root = Path(os.environ["HOUDINI_DSO_PATH"].split(os.pathsep)[0])
icon_path = dso_root / "config" / "Icons" / "LOP_objmergelop.svg"
assert icon_path.is_file(), f"Missing UI icon at {icon_path}"
help_path = dso_root / "help" / "nodes" / "lop" / "objmergelop.txt"
assert help_path.is_file(), f"Missing Chinese help at {help_path}"
assert "#internal: objmergelop" in help_path.read_text(encoding="utf-8")

stage_network = hou.node("/stage")
obj_network = hou.node("/obj")


def cooked_stage(node):
    stage = node.stage()
    assert not node.errors(), "; ".join(node.errors())
    assert stage is not None
    return stage


def create_merge(name):
    node = stage_network.createNode(node_type, name)
    node.parm("enable_pathprefix").set(0)
    node.parm("copycontents").set("off")
    return node


def mesh_metrics(stage, path):
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(path))
    assert mesh
    points_attr = mesh.GetPointsAttr()
    samples = points_attr.GetTimeSamples()
    points = points_attr.Get(samples[0]) if samples else points_attr.Get()
    counts_attr = mesh.GetFaceVertexCountsAttr()
    counts_samples = counts_attr.GetTimeSamples()
    counts = counts_attr.Get(counts_samples[0]) if counts_samples else counts_attr.Get()
    indices_attr = mesh.GetFaceVertexIndicesAttr()
    indices_samples = indices_attr.GetTimeSamples()
    indices = indices_attr.Get(indices_samples[0]) if indices_samples else indices_attr.Get()
    assert points and counts and indices
    assert sum(counts) == len(indices)
    assert max(indices) < len(points)
    radius = max(abs(p[axis]) for p in points for axis in range(3))
    return len(points), len(counts), radius


def assert_world_transform(stage, path, source_object):
    prim = stage.GetPrimAtPath(path)
    assert prim, f"Missing transformable prim at {path}"
    assert UsdGeom.Xformable(prim), f"Prim is not Xformable at {path}"
    actual = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    expected = source_object.worldTransform()
    for row in range(4):
        for col in range(4):
            expected_value = expected.at(col, row)
            assert abs(actual[row][col] - expected_value) < 1e-4, (
                f"Unexpected transform at {path}[{row}][{col}]: "
                f"{actual[row][col]} != {expected_value}"
            )


source_sphere = stage_network.createNode("sphere", "source_sphere")
source_sphere.parm("primpath").set("/shared/sphere")
source_sphere.parm("radius").set(7.0)

source_cube = stage_network.createNode("cube", "source_cube")
source_cube.parm("primpath").set("/source/cube")

source_merge = stage_network.createNode("merge", "source_merge")
source_merge.setInput(0, source_sphere)
source_merge.setInput(1, source_cube)
source_merge.setDisplayFlag(True)

lop_merge = create_merge("lop_merge")
lop_merge.parm("sourcelop").set(source_merge.path())
lop_merge.setDisplayFlag(True)

stage = cooked_stage(lop_merge)
for path in ("/shared/sphere", "/source/cube"):
    assert stage.GetPrimAtPath(path), f"Missing output prim: {path}"
radius = UsdGeom.Sphere(stage.GetPrimAtPath("/shared/sphere")).GetRadiusAttr().Get()
assert radius == 7.0, f"Unexpected source radius {radius}"

source_sphere.parm("radius").set(9.0)
stage = cooked_stage(lop_merge)
radius = UsdGeom.Sphere(stage.GetPrimAtPath("/shared/sphere")).GetRadiusAttr().Get()
assert radius == 9.0, f"Source change did not trigger recook, got radius {radius}"

source_only = create_merge("source_only")
source_only.parm("sourcelop").set(source_merge.path())
source_only_stage = cooked_stage(source_only)
assert source_only_stage.GetPrimAtPath("/shared/sphere")
assert source_only_stage.GetPrimAtPath("/source/cube")

source_only.parm("primitives").set("/shared/sphere")
stage = cooked_stage(source_only)
assert stage.GetPrimAtPath("/shared/sphere")
assert not stage.GetPrimAtPath("/source/cube")

pig_face = stage_network.createNode("sphere", "pig_face")
pig_face.parm("primpath").set("/pig/geo/shape/PigFace")
pig_body = stage_network.createNode("cube", "pig_body")
pig_body.parm("primpath").set("/pig/geo/shape/PigBody")
pig_merge = stage_network.createNode("merge", "pig_merge")
pig_merge.setInput(0, pig_face)
pig_merge.setInput(1, pig_body)

source_only.parm("sourcelop").set(pig_merge.path())
source_only.parm("primitives").set("/pig/geo/shape/PigFace")
stage = cooked_stage(source_only)
assert stage.GetPrimAtPath("/pig/geo/shape/PigFace")
assert not stage.GetPrimAtPath("/pig/geo/shape/PigBody")

source_only.parm("primitives").set(
    "/pig/geo/shape/PigFace /pig/geo/shape/PigBody"
)
stage = cooked_stage(source_only)
assert stage.GetPrimAtPath("/pig/geo/shape/PigFace")
assert stage.GetPrimAtPath("/pig/geo/shape/PigBody")

source_only.parm("primitives").set("/pig/geo/shape/MissingPig")
source_only.stage()
assert source_only.errors(), "Missing absolute primitive path did not report an error"
assert any("No primitive exists" in message for message in source_only.errors())

source_only.parm("sourcelop").set(source_merge.path())
menu_items = source_only.parm("primitives").menuItems()
assert menu_items[:11] == native_pattern.menuItems()
assert source_only.parm("primitives").menuLabels()[:11] == \
    native_pattern.menuLabels()
source_only.parm("primitives").set("*")
stage = cooked_stage(source_only)
assert stage.GetPrimAtPath("/shared/sphere")
assert stage.GetPrimAtPath("/source/cube")

for preset in native_pattern.menuItems():
    if preset.startswith("`"):
        continue
    source_only.parm("primitives").set(preset)
    cooked_stage(source_only)

source_only.parm("primitives").set("")
stage = cooked_stage(source_only)
assert stage.GetPrimAtPath("/shared/sphere")
assert stage.GetPrimAtPath("/source/cube")

source_only.parm("primitives").set("%type:Mesh")
stage = cooked_stage(source_only)
assert not stage.GetPrimAtPath("/shared/sphere")
assert not stage.GetPrimAtPath("/source/cube")

sop_geo = obj_network.createNode("geo", "sop_geo")
sop_sphere = sop_geo.createNode("sphere", "source_sphere")
sop_sphere.parmTuple("rad").set((1.5, 1.5, 1.5))
sop_box = sop_geo.createNode("box", "source_box")
sop_box.parmTuple("size").set((1.0, 1.0, 1.0))
sop_box.setDisplayFlag(True)

default_merge = stage_network.createNode(node_type, "default_sop_import")
default_merge.parm("sourcelop").set(sop_box.path())
native_default = stage_network.createNode("sopimport", "native_default_probe")
native_default.parm("soppath").set(sop_box.path())
default_stage = cooked_stage(default_merge)
native_default_stage = native_default.stage()
assert not native_default.errors(), "; ".join(native_default.errors())

major_version = hou.applicationVersion()[0]
expected_style = "off" if major_version < 22 else "merge"
expected_sop_layers = 1 if expected_style == "off" else 0
assert default_merge.parm("copycontents").evalAsString() == expected_style
assert native_default.parm("copycontents").evalAsString() == expected_style
assert default_merge.parm("enable_pathprefix").evalAsInt() == 1
assert default_merge.parm("pathprefix").unexpandedString() == "/$OS"
custom_prefix = "/" + default_merge.name()
native_prefix = "/" + native_default.name()
assert default_merge.parm("pathprefix").evalAsString() == custom_prefix
assert native_default.parm("pathprefix").evalAsString() == native_prefix
assert default_stage.GetPrimAtPath(custom_prefix + "/mesh_0").GetTypeName() == "Mesh"
assert native_default_stage.GetPrimAtPath(native_prefix + "/mesh_0").GetTypeName() == "Mesh"

custom_sop_layers = [layer for layer in default_stage.GetUsedLayers()
                     if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
native_sop_layers = [layer for layer in native_default_stage.GetUsedLayers()
                     if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
assert len(custom_sop_layers) == expected_sop_layers
assert len(native_sop_layers) == expected_sop_layers
assert len(default_stage.GetRootLayer().subLayerPaths) == \
    len(native_default_stage.GetRootLayer().subLayerPaths)
assert sum(layer.GetPrimAtPath(custom_prefix) is not None
           for layer in default_stage.GetUsedLayers()) == 1
assert sum(layer.GetPrimAtPath(native_prefix) is not None
           for layer in native_default_stage.GetUsedLayers()) == 1
assert sum(layer.GetPrimAtPath(custom_prefix + "/mesh_0") is not None
           for layer in default_stage.GetUsedLayers()) == 1
assert sum(layer.GetPrimAtPath(native_prefix + "/mesh_0") is not None
           for layer in native_default_stage.GetUsedLayers()) == 1

sop_merge = create_merge("sop_merge")
sop_merge.parm("sourcelop").set(sop_box.path())
sop_merge.parm("primitives").set("/imports/direct_box")
stage = cooked_stage(sop_merge)
mesh_path = "/imports/direct_box/mesh_0"
assert stage.GetPrimAtPath(mesh_path).GetTypeName() == "Mesh"
point_count, face_count, radius = mesh_metrics(stage, mesh_path)
assert point_count == 8 and face_count == 6
sop_layers = [layer for layer in stage.GetUsedLayers()
              if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
assert len(sop_layers) == 1
assert "pathprefix=/imports/direct_box" in sop_layers[0].identifier

sop_merge.parm("enable_pathprefix").set(1)
sop_merge.parm("pathprefix").set("/prefix/direct_box")
assert not sop_merge.parm("pathprefix").isDisabled()
stage = cooked_stage(sop_merge)
assert stage.GetPrimAtPath("/prefix/direct_box/mesh_0").GetTypeName() == "Mesh"
assert not stage.GetPrimAtPath("/imports/direct_box")
for style in ("merge", "on"):
    sop_merge.parm("copycontents").set(style)
    stage = cooked_stage(sop_merge)
    assert stage.GetPrimAtPath(
        "/prefix/direct_box/mesh_0").GetTypeName() == "Mesh"
    assert not [layer for layer in stage.GetUsedLayers()
                if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
sop_merge.parm("enable_pathprefix").set(0)
sop_merge.parm("copycontents").set("off")
stage = cooked_stage(sop_merge)
assert stage.GetPrimAtPath(mesh_path).GetTypeName() == "Mesh"

analytic_merge = create_merge("analytic_sop_merge")
analytic_merge.parm("sourcelop").set(sop_sphere.path())
analytic_merge.parm("primitives").set("/imports/analytic_sphere")
analytic_stage = cooked_stage(analytic_merge)
analytic_sphere = UsdGeom.Sphere(
    analytic_stage.GetPrimAtPath("/imports/analytic_sphere/sphere_0"))
assert analytic_sphere
native_analytic = stage_network.createNode("sopimport", "native_analytic_probe")
native_analytic.parm("soppath").set(sop_sphere.path())
native_analytic.parm("pathprefix").set("/imports/analytic_sphere")
native_sphere = UsdGeom.Sphere(native_analytic.stage().GetPrimAtPath(
    "/imports/analytic_sphere/sphere_0"))
assert analytic_sphere.GetRadiusAttr().Get() == native_sphere.GetRadiusAttr().Get()

filter_source = stage_network.createNode("merge", "filter_source")
filter_source.setInput(0, source_merge)
filter_source.setInput(1, sop_merge)
mesh_filter = create_merge("mesh_filter")
mesh_filter.parm("sourcelop").set(filter_source.path())
mesh_filter.parm("primitives").set("%type:Mesh")
stage = cooked_stage(mesh_filter)
assert stage.GetPrimAtPath(mesh_path).GetTypeName() == "Mesh"
assert not stage.GetPrimAtPath("/shared/sphere")
assert not stage.GetPrimAtPath("/source/cube")

sop_box.parmTuple("size").set((2.0, 2.0, 2.0))
stage = cooked_stage(sop_merge)
new_radius = mesh_metrics(stage, mesh_path)[2]
assert abs(new_radius - radius * 2.0) < 1e-4, (
    f"SOP geometry change did not trigger recook: {radius} -> {new_radius}"
)
filtered_radius = mesh_metrics(cooked_stage(mesh_filter), mesh_path)[2]
assert abs(filtered_radius - radius * 2.0) < 1e-4

packed_geo = obj_network.createNode("geo", "packed_geo")
packed_box = packed_geo.createNode("box", "packed_box")
packed = packed_geo.createNode("pack", "packed_source")
packed.setInput(0, packed_box)
packed.parm("createpath").set(1)
packed.parm("path").set("/asset/box")
packed.setDisplayFlag(True)
packed_merge = create_merge("packed_sop_merge")
packed_merge.parm("sourcelop").set(packed.path())
packed_merge.parm("primitives").set("/packed_root")
packed_stage = cooked_stage(packed_merge)
packed_instance = packed_stage.GetPrimAtPath("/packed_root/asset/box")
assert packed_instance and packed_instance.GetTypeName() == "Xform"
assert packed_instance.IsInstanceable()
assert packed_stage.GetPrimAtPath(
    "/packed_root/asset/Prototypes/box/mesh_0").GetTypeName() == "Mesh"
packed_layers = [layer for layer in packed_stage.GetUsedLayers()
                 if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
assert len(packed_layers) == 1
assert "pathprefix=/packed_root" in packed_layers[0].identifier
for style in ("merge", "on"):
    packed_merge.parm("copycontents").set(style)
    merged_packed_stage = cooked_stage(packed_merge)
    merged_instance = merged_packed_stage.GetPrimAtPath(
        "/packed_root/asset/box")
    assert merged_instance and merged_instance.IsInstanceable()
    assert merged_packed_stage.GetPrimAtPath(
        "/packed_root/asset/Prototypes/box/mesh_0").GetTypeName() == "Mesh"
    assert not [layer for layer in merged_packed_stage.GetUsedLayers()
                if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
packed_merge.parm("copycontents").set("off")

packed_geo.parmTuple("t").set((7.0, 8.0, 9.0))
packed_obj_merge = create_merge("packed_obj_merge")
packed_obj_merge.parm("sourcelop").set(packed_geo.path())
packed_obj_merge.parm("primitives").set("/packed_obj")
packed_obj_stage = cooked_stage(packed_obj_merge)
packed_obj_instance = packed_obj_stage.GetPrimAtPath("/packed_obj/asset/box")
assert packed_obj_instance and packed_obj_instance.GetTypeName() == "Xform"
assert packed_obj_instance.IsInstanceable()
assert packed_obj_stage.GetPrimAtPath(
    "/packed_obj/asset/Prototypes/box/mesh_0").GetTypeName() == "Mesh"
packed_obj_layers = [layer for layer in packed_obj_stage.GetUsedLayers()
                     if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
assert len(packed_obj_layers) == 1
assert "pathprefix=/packed_obj" in packed_obj_layers[0].identifier
assert_world_transform(packed_obj_stage, "/packed_obj", packed_geo)
for style in ("merge", "on"):
    packed_obj_merge.parm("copycontents").set(style)
    merged_obj_stage = cooked_stage(packed_obj_merge)
    assert merged_obj_stage.GetPrimAtPath(
        "/packed_obj/asset/box").IsInstanceable()
    assert_world_transform(merged_obj_stage, "/packed_obj", packed_geo)
    assert not [layer for layer in merged_obj_stage.GetUsedLayers()
                if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
packed_obj_merge.parm("copycontents").set("off")

with tempfile.TemporaryDirectory() as temp_dir:
    proxy_layer_path = str(Path(temp_dir) / "instance_proxy.usda")
    proxy_layer = Sdf.Layer.CreateNew(proxy_layer_path)
    proxy_stage = Usd.Stage.Open(proxy_layer)
    asset = UsdGeom.Xform.Define(proxy_stage, "/Asset")
    asset.AddTranslateOp().Set((3.0, 4.0, 5.0))
    proxy_mesh = UsdGeom.Mesh.Define(proxy_stage, "/Asset/Body")
    proxy_mesh.CreatePointsAttr([(-1, -1, 0), (1, -1, 0), (0, 1, 0)])
    proxy_mesh.CreateFaceVertexCountsAttr([3])
    proxy_mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
    instance = UsdGeom.Xform.Define(proxy_stage, "/Instance")
    instance.GetPrim().GetReferences().AddInternalReference(asset.GetPath())
    instance.GetPrim().SetInstanceable(True)
    proxy_stage.GetRootLayer().Save()
    proxy_prim = proxy_stage.GetPrimAtPath("/Instance/Body")
    assert proxy_prim and proxy_prim.IsInstanceProxy()

    proxy_source = stage_network.createNode("sublayer", "proxy_source")
    proxy_source.parm("filepath1").set(proxy_layer_path)
    proxy_merge = create_merge("proxy_merge")
    proxy_merge.parm("sourcelop").set(proxy_source.path())
    proxy_merge.parm("primitives").set("/Instance/Body")
    proxy_output_stage = cooked_stage(proxy_merge)
    proxy_output = proxy_output_stage.GetPrimAtPath("/Instance/Body")
    assert proxy_output and proxy_output.GetTypeName() == "Mesh", (
        f"Instance Proxy content was not preserved: {proxy_output}, "
        f"type={proxy_output.GetTypeName() if proxy_output else None}, "
        f"errors={proxy_merge.errors()}"
    )
    assert proxy_output.GetAttribute("points").Get() == [
        (-1.0, -1.0, 0.0), (1.0, -1.0, 0.0), (0.0, 1.0, 0.0)]
    proxy_matrix = UsdGeom.XformCache().GetLocalToWorldTransform(proxy_output)
    assert tuple(proxy_matrix.ExtractTranslation()) == (3.0, 4.0, 5.0)
    assert not proxy_output_stage.GetPrimAtPath("/Asset")

subnet_geo = obj_network.createNode("geo", "subnet_geo")
subnet = subnet_geo.createNode("subnet", "geometry_subnet")
subnet_box = subnet.createNode("box", "subnet_box")
subnet_box.setDisplayFlag(True)

subnet_merge = create_merge("subnet_merge")
subnet_merge.parm("sourcelop").set(subnet.path())
stage = cooked_stage(subnet_merge)
assert stage.GetPrimAtPath("/geometry_subnet/mesh_0").GetTypeName() == "Mesh"
mesh_metrics(stage, "/geometry_subnet/mesh_0")

object_geo = obj_network.createNode("geo", "object_geo")
object_sphere = object_geo.createNode("sphere", "object_sphere")
object_sphere.setDisplayFlag(True)

object_merge = create_merge("object_merge")
object_merge.parm("sourcelop").set(object_geo.path())
stage = cooked_stage(object_merge)
assert stage.GetPrimAtPath("/object_geo/sphere_0").GetTypeName() == "Sphere"
object_layers = [layer for layer in stage.GetUsedLayers()
                 if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
assert len(object_layers) == 1
assert "pathprefix=/object_geo" in object_layers[0].identifier
for style in ("merge", "on"):
    object_merge.parm("copycontents").set(style)
    merged_object_stage = cooked_stage(object_merge)
    assert merged_object_stage.GetPrimAtPath(
        "/object_geo/sphere_0").GetTypeName() == "Sphere"
    assert not [layer for layer in merged_object_stage.GetUsedLayers()
                if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
object_merge.parm("copycontents").set("off")

transform_parent = obj_network.createNode("null", "transform_parent")
transform_parent.parmTuple("t").set((10.0, 20.0, 30.0))
transform_parent.parmTuple("s").set((2.0, 2.0, 2.0))
transform_geo = obj_network.createNode("geo", "transform_geo")
transform_geo.setInput(0, transform_parent)
transform_geo.parmTuple("t").set((1.0, 2.0, 3.0))
transform_geo.parmTuple("r").set((15.0, 30.0, 45.0))
transform_geo.parmTuple("s").set((3.0, 4.0, 5.0))
transform_sop = transform_geo.createNode("sphere", "transform_sphere")

sop_transform_merge = create_merge("sop_transform_merge")
sop_transform_merge.parm("sourcelop").set(transform_sop.path())
sop_transform_merge.parm("primitives").set("/hierarchy/sop")
stage = cooked_stage(sop_transform_merge)
assert_world_transform(stage, "/hierarchy/sop", transform_geo)

object_transform_merge = create_merge("object_transform_merge")
object_transform_merge.parm("sourcelop").set(transform_geo.path())
object_transform_merge.parm("primitives").set("/hierarchy/obj")
stage = cooked_stage(object_transform_merge)
assert_world_transform(stage, "/hierarchy/obj", transform_geo)
for style in ("merge", "on"):
    object_transform_merge.parm("copycontents").set(style)
    assert_world_transform(cooked_stage(object_transform_merge),
        "/hierarchy/obj", transform_geo)
object_transform_merge.parm("copycontents").set("off")

root_transform_merge = create_merge("root_transform_merge")
root_transform_merge.parm("sourcelop").set(transform_sop.path())
root_transform_merge.parm("primitives").set("/")
stage = cooked_stage(root_transform_merge)
assert_world_transform(stage, "/sphere_0", transform_geo)

root_object_merge = create_merge("root_object_merge")
root_object_merge.parm("sourcelop").set(transform_geo.path())
root_object_merge.parm("primitives").set("/")
stage = cooked_stage(root_object_merge)
assert stage.GetPrimAtPath("/sphere_0").GetTypeName() == "Sphere"
assert_world_transform(stage, "/sphere_0", transform_geo)
for style in ("merge", "on"):
    root_object_merge.parm("copycontents").set(style)
    root_merged_stage = cooked_stage(root_object_merge)
    assert root_merged_stage.GetPrimAtPath("/sphere_0").GetTypeName() == "Sphere"
    assert_world_transform(root_merged_stage, "/sphere_0", transform_geo)
root_object_merge.parm("copycontents").set("off")

transform_geo.parmTuple("t").set((4.0, 5.0, 6.0))
assert_world_transform(cooked_stage(sop_transform_merge), "/hierarchy/sop", transform_geo)
assert_world_transform(cooked_stage(object_transform_merge), "/hierarchy/obj", transform_geo)
assert_world_transform(cooked_stage(root_object_merge), "/sphere_0", transform_geo)

transform_parent.parmTuple("t").set((11.0, 22.0, 33.0))
assert_world_transform(cooked_stage(sop_transform_merge), "/hierarchy/sop", transform_geo)
assert_world_transform(cooked_stage(object_transform_merge), "/hierarchy/obj", transform_geo)
assert_world_transform(cooked_stage(root_object_merge), "/sphere_0", transform_geo)

obj_subnet = obj_network.createNode("subnet", "hierarchy_subnet")
obj_subnet.parmTuple("t").set((5.0, 0.0, 0.0))
hier_child_a = obj_subnet.createNode("geo", "hier_child_a")
hier_child_a.parmTuple("t").set((1.0, 0.0, 0.0))
hier_child_a_sphere = hier_child_a.createNode("sphere", "hier_child_a_sphere")
hier_child_a_sphere.setDisplayFlag(True)
hier_child_b = obj_subnet.createNode("geo", "hier_child_b")
hier_child_b.parmTuple("t").set((0.0, 2.0, 0.0))
hier_child_b_box = hier_child_b.createNode("box", "hier_child_b_box")
hier_child_b_box.setDisplayFlag(True)

hierarchy_merge = create_merge("hierarchy_import")
hierarchy_merge.parm("sourcelop").set(obj_subnet.path())
hierarchy_merge.parm("primitives").set("/imported_hierarchy")
stage = cooked_stage(hierarchy_merge)
assert stage.GetPrimAtPath("/imported_hierarchy"), "Subnet root Xform missing"
assert_world_transform(stage, "/imported_hierarchy", obj_subnet)
assert stage.GetPrimAtPath(
    "/imported_hierarchy/hier_child_a/sphere_0").GetTypeName() == "Sphere"
assert stage.GetPrimAtPath(
    "/imported_hierarchy/hier_child_b/mesh_0").GetTypeName() == "Mesh"
assert_world_transform(stage, "/imported_hierarchy/hier_child_a", hier_child_a)
assert_world_transform(stage, "/imported_hierarchy/hier_child_b", hier_child_b)
mesh_metrics(stage, "/imported_hierarchy/hier_child_b/mesh_0")
hierarchy_layers = [layer for layer in stage.GetUsedLayers()
                    if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
assert len(hierarchy_layers) == 2
for style in ("merge", "on"):
    hierarchy_merge.parm("copycontents").set(style)
    merged_hierarchy_stage = cooked_stage(hierarchy_merge)
    assert merged_hierarchy_stage.GetPrimAtPath(
        "/imported_hierarchy/hier_child_a/sphere_0").GetTypeName() == "Sphere"
    assert merged_hierarchy_stage.GetPrimAtPath(
        "/imported_hierarchy/hier_child_b/mesh_0").GetTypeName() == "Mesh"
    assert_world_transform(merged_hierarchy_stage,
        "/imported_hierarchy", obj_subnet)
    assert_world_transform(merged_hierarchy_stage,
        "/imported_hierarchy/hier_child_a", hier_child_a)
    assert_world_transform(merged_hierarchy_stage,
        "/imported_hierarchy/hier_child_b", hier_child_b)
    assert not [layer for layer in merged_hierarchy_stage.GetUsedLayers()
                if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
hierarchy_merge.parm("copycontents").set("off")

obj_network_merge = create_merge("obj_network_merge")
obj_network_merge.parm("sourcelop").set("/obj")
obj_network_merge.parm("primitives").set("/imported_obj_network")
stage = cooked_stage(obj_network_merge)
assert stage.GetPrimAtPath(
    "/imported_obj_network/object_geo/sphere_0").GetTypeName() == "Sphere"
assert stage.GetPrimAtPath(
    "/imported_obj_network/hierarchy_subnet/hier_child_a/sphere_0"
).GetTypeName() == "Sphere"
assert stage.GetPrimAtPath(
    "/imported_obj_network/hierarchy_subnet/hier_child_b/mesh_0"
).GetTypeName() == "Mesh"
assert_world_transform(stage, "/imported_obj_network/object_geo", object_geo)
assert_world_transform(
    stage, "/imported_obj_network/hierarchy_subnet/hier_child_a", hier_child_a)
obj_network_merge.parm("copycontents").set("on")
merged_network_stage = cooked_stage(obj_network_merge)
assert merged_network_stage.GetPrimAtPath(
    "/imported_obj_network/object_geo/sphere_0").GetTypeName() == "Sphere"
assert merged_network_stage.GetPrimAtPath(
    "/imported_obj_network/hierarchy_subnet/hier_child_b/mesh_0"
).GetTypeName() == "Mesh"
assert_world_transform(merged_network_stage,
    "/imported_obj_network/hierarchy_subnet/hier_child_a", hier_child_a)
assert not [layer for layer in merged_network_stage.GetUsedLayers()
            if ".sop:SDF_FORMAT_ARGS:" in layer.identifier]
obj_network_merge.parm("copycontents").set("off")

obj_network_default = create_merge("obj_network_default")
obj_network_default.parm("sourcelop").set("/obj")
stage = cooked_stage(obj_network_default)
assert stage.GetPrimAtPath("/obj/object_geo/sphere_0").GetTypeName() == "Sphere"
assert stage.GetPrimAtPath(
    "/obj/hierarchy_subnet/hier_child_b/mesh_0").GetTypeName() == "Mesh"

curve_geo = obj_network.createNode("geo", "curve_geo")
source_curve = curve_geo.createNode("circle", "source_curve")
curve = curve_geo.createNode("convert", "nurbs_curve")
curve.setInput(0, source_curve)
curve.parm("totype").set("nurbCurve")
curve_merge = create_merge("curve_merge")
curve_merge.parm("sourcelop").set(curve.path())
stage = cooked_stage(curve_merge)
curve_prim = UsdGeom.BasisCurves(stage.GetPrimAtPath("/nurbs_curve/curve_0"))
assert curve_prim
assert len(curve_prim.GetCurveVertexCountsAttr().Get(0)) == 1

lop_merge.parm("sourcelop").set("/obj/missing_lop")
lop_merge.stage()
assert lop_merge.errors(), "Missing source did not produce an error"

lop_merge.parm("sourcelop").set(lop_merge.path())
lop_merge.stage()
assert lop_merge.errors(), "Self-reference did not produce an error"

sop_merge.parm("primitives").set("relative/path")
sop_merge.stage()
assert sop_merge.errors(), "Relative primitive path did not produce an error"

empty_source = create_merge("empty_source")
empty_source.stage()
assert empty_source.errors(), "Empty source did not produce an error"

print("PASS: objmergelop registered under /stage with zero inputs and UI icon")
print("PASS: Source uses the original native dynamic-path control for LOP, SOP and geometry objects")
print("PASS: Primitives reselect button and preset menu match the native Configure Primitives LOP")
print("PASS: Xr Toolkit is reserved for node creation, with native Sublayer Style and Import Path Prefix controls")
print("PASS: all Sublayer Style modes preserve packed hierarchy, prototypes, OBJ hierarchy, and transforms")
print("PASS: Source LOP stage is output without an input stage")
print("PASS: Source dependencies trigger recook")
print("PASS: nested absolute paths, multi-selection, %type:Mesh patterns, and Instance Proxy paths filter output primitives")
print("PASS: direct SOP and OBJ imports use native analytic/mesh types in independent USD layers")
print("PASS: packed SOP and OBJ primitives preserve Xform hierarchy, prototypes, and instances")
print("PASS: SOP geometry changes trigger recook")
print("PASS: SOP subnet and OBJ display geometry use native USD structure")
print("PASS: direct SOP and OBJ imports preserve hierarchical object transforms")
print("PASS: OBJ subnet hierarchy imports native SOP structures with local transforms")
print("PASS: OBJ network roots import all child objects and their native SOP structure")
print("PASS: source object transform changes trigger recook")
print("PASS: SOP curves author USD BasisCurves")
print("PASS: invalid source, self-reference, relative path, and empty source report errors")
print(f"Houdini: {hou.applicationVersionString()}")
