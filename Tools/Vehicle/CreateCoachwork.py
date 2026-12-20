"""Rebuild the coachwork material with the UE Python commandlet.

Uses the Clear Coat shading model: a pigment/metallic base layer with subtle
view-angle metallic flop under a glossy automotive clear coat. Preserves all
existing runtime material parameters (Color, Metallic, Roughness, Lacquer,
CoatRoughness, Glow). Reflections come from Lumen hardware ray tracing with
hit lighting (see Config/DefaultEngine.ini and Config/DefaultScalability.ini).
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


def custom(x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = expression("Custom", x, y, description=label, code=code, inputs=inputs,
                   output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)))
    for name, source in sources.items():
        expr, ch = source if isinstance(source, tuple) else (source, "")
        wire(expr, n, name, ch)
    return n


paint = expression("VectorParameter", -1050, -520, parameter_name="Color", default_value=u.LinearColor(1, 1, 1, 1))
metallic = scalar("Metallic", .35, -1050, -340)
roughness = scalar("Roughness", .24, -1050, -220)
lacquer = scalar("Lacquer", 0., -1050, -100)
coat_rough_param = scalar("CoatRoughness", .038, -1050, 20)
glow_param = scalar("Glow", 0., -1050, 180)
cam_vec = expression("CameraVectorWS", -1050, -700)
normal_ws = expression("VertexNormalWS", -1050, -610)

# Map Lacquer smoothly into automotive clear-coat coverage:
# - Rubber/mesh/inlets (<=0.06) remain completely bare (0.0).
# - Satin carbon/gunmetal receive light satin coat.
# - Gloss livery stripes (0.29..0.36) receive continuous glossy clear coat.
# - Car paint (0.67) and polished alloy (0.88) reach full 1.0 clear coat.
coat = custom(-720, -100, "Automotive clear coat weight",
              "return smoothstep(0.06, 0.58, Lacquer);", 1, Lacquer=lacquer)

# Deepen metallic lacquered base color slightly at grazing angles (metallic flop)
# so the bright clear-coat sky/horizon reflection separates cleanly from the paint.
base_color = custom(-420, -520, "Metallic clear coat base flop", """
float ndv = saturate(dot(normalize(N), normalize(V)));
float grazing = pow(1.0 - ndv, 2.3);
float flop = Coat * saturate(Metal * 1.8) * 0.45;
return Paint * lerp(1.0, 1.0 - flop, grazing);
""", 3, Paint=(paint, ""), Coat=coat, Metal=metallic, N=normal_ws, V=cam_vec)
output(base_color, "BASE_COLOR")

output(metallic, "METALLIC")

# Urethane clear coat IOR (~1.56) raises dielectric specular slightly for crisp
# grazing reflection continuity without affecting matte rubber or inlets.
specular = custom(-420, -340, "Clear coat dielectric specular",
                  "return lerp(0.45, 0.62, Coat);", 1, Coat=coat)
output(specular, "SPECULAR")

# Separate the two specular lobes on lacquered paint: a slightly broader base
# metallic sheen sits underneath a razor-crisp clear-coat highlight.
base_rough = custom(-420, -220, "Dual-lobe base roughness", """
float paintBase = clamp(Rough * 1.28, 0.22, 0.36);
return lerp(Rough, paintBase, Coat * 0.85 * saturate(1.0 - max(0.0, Metal - 0.72) * 3.5));
""", 1, Rough=roughness, Coat=coat, Metal=metallic)
output(base_rough, "ROUGHNESS")

output(coat, "CUSTOM_DATA0")

# Satin finishes keep softer clear-coat roughness while full paint/glass-trim
# lacquer uses CoatRoughness (~0.025) for sharp sky and scenery ribbons.
coat_rough = custom(-420, 0, "Adaptive clear coat roughness",
                    "return lerp(0.16, CoatRough, Coat);", 1, CoatRough=coat_rough_param, Coat=coat)
output(coat_rough, "CUSTOM_DATA1")

# Lamps keep their glow; brake lights raise Glow at runtime.
glow = expression("Multiply", -620, 180)
wire(glow_param, glow, "A")
wire(paint, glow, "B")
output(glow, "EMISSIVE_COLOR")

assert assets.save_loaded_asset(mat, False)
u.log("Coachwork material saved")
