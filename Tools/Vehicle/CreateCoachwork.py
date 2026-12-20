"""Rebuild the coachwork material with the UE Python commandlet.

Uses the Clear Coat shading model: a pigment/metallic base layer under a thin
glossy lacquer. Reflections come from Lumen hardware ray tracing (see
Config/DefaultEngine.ini), so nothing here fakes the environment.
"""
import unreal as u

lib = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
path = "/Game/Vehicle/M_Coachwork"
mat = assets.load_asset(path) if assets.does_asset_exist(path) else u.AssetToolsHelpers.get_asset_tools().create_asset(
    "M_Coachwork", "/Game/Vehicle", u.Material, u.MaterialFactoryNew())
lib.delete_all_material_expressions(mat)
mat.set_editor_property("two_sided", True)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)


def expression(kind, x, y, **kwargs):
    node = lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for name, value in kwargs.items():
        node.set_editor_property(name, value)
    return node


def scalar(name, default, x, y):
    return expression("ScalarParameter", x, y, parameter_name=name, default_value=default)


def output(node, slot, pin=""):
    assert lib.connect_material_property(node, pin, getattr(u.MaterialProperty, "MP_" + slot)), slot


def wire(a, b, pin, out=""):
    assert lib.connect_material_expressions(a, out, b, pin), pin


paint = expression("VectorParameter", -900, -500, parameter_name="Color", default_value=u.LinearColor(1, 1, 1, 1))
output(paint, "BASE_COLOR")
output(scalar("Metallic", .35, -900, -330), "METALLIC")
output(scalar("Roughness", .24, -900, -240), "ROUGHNESS")

# Lacquer is the per-finish coat weight (0 = bare rubber/plastic, ~1 = full
# clear coat). Values above 1 in the finish table only meant "glossier" for the
# old faked reflections, so clamp them to the physical range.
coat = expression("Saturate", -620, -120)
wire(scalar("Lacquer", 0., -900, -120), coat, "")
output(coat, "CUSTOM_DATA0")
output(scalar("CoatRoughness", .035, -900, 0), "CUSTOM_DATA1")

# Lamps keep their glow; brake lights raise Glow at runtime.
glow = expression("Multiply", -620, 160)
wire(scalar("Glow", 0., -900, 160), glow, "A")
wire(paint, glow, "B")
output(glow, "EMISSIVE_COLOR")

assert assets.save_loaded_asset(mat, False)
u.log("Coachwork material saved")
