"""Rebuild the optical clear-coat material with the UE Python commandlet."""
import unreal as u

lib = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
path = "/Game/Vehicle/M_Coachwork"
mat = assets.load_asset(path) if assets.does_asset_exist(path) else u.AssetToolsHelpers.get_asset_tools().create_asset(
    "M_Coachwork", "/Game/Vehicle", u.Material, u.MaterialFactoryNew())
lib.delete_all_material_expressions(mat)
mat.set_editor_property("two_sided", True)


def expression(kind, x, y, **kwargs):
    node = lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for name, value in kwargs.items():
        node.set_editor_property(name, value)
    return node


def scalar(name, default, x, y):
    return expression("ScalarParameter", x, y, parameter_name=name, default_value=default)


def output(node, slot):
    assert lib.connect_material_property(node, "", getattr(u.MaterialProperty, "MP_" + slot)), slot


paint = expression("VectorParameter", -950, -600, parameter_name="Color", default_value=u.LinearColor(1, 1, 1, 1))
rough = scalar("Roughness", .24, -700, -300)
output(paint, "BASE_COLOR")
output(rough, "ROUGHNESS")
output(scalar("Metallic", .35, -380, -360), "METALLIC")

# A low-energy analytic horizon and overhead softbox fill missing offscreen
# reflections on a car travelling around an outdoor circuit without a capture.
nodes = {
    "Lacquer": scalar("Lacquer", 0., -950, -40),
    "Glow": scalar("Glow", 0., -950, 130),
    "Pigment": paint,
    "R": expression("ReflectionVectorWS", -950, 320),
    "Eye": expression("CameraVectorWS", -950, 470),
    "Blur": rough,
}
pins = []
for name in nodes:
    pin = u.CustomInput()
    pin.set_editor_property("input_name", name)
    pins.append(pin)

shade = expression("Custom", -330, -140, inputs=pins, description="Coachwork environment fill", code="""
float fres = pow(saturate(1.0-sqrt(saturate(.5+.5*dot(R,Eye)))),3.0);
float h = R.z - .025*cos(R.y*17) - .018*sin(R.x*24);
float sky = smoothstep(-.01,.12+Blur*.3,h);
float3 tint = lerp(float3(.20,.26,.34),float3(.044,.11,.22),saturate(h));
float3 coat = lerp(float3(.008,.009,.012),tint,sky);
coat += float3(1,.91,.78)*.28*exp(-abs(R.z-.27)*17.)*smoothstep(-.3,.94,R.x);
coat += float3(.74,.83,1.)*.12*exp(-abs(R.z-.55)*14.)*saturate(-R.x);
return Glow*Pigment.rgb + Lacquer*(.34+2.0*fres)*coat;
""")
for name, node in nodes.items():
    assert lib.connect_material_expressions(node, "", shade, name), name
output(shade, "EMISSIVE_COLOR")
assert assets.save_loaded_asset(mat, False)
u.log("Coachwork material saved")
