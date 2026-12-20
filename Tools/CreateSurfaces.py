"""Generate the shared surface materials in a UE Python commandlet."""
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
def material(name):
    path = "/Game/Surface/" + name
    m = assets.load_asset(path) if assets.does_asset_exist(path) else u.AssetToolsHelpers.get_asset_tools().create_asset(name, "/Game/Surface", u.Material, u.MaterialFactoryNew())
    edit.delete_all_material_expressions(m)
    m.set_editor_property("two_sided", True)
    m.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    m.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    return m

def node(kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression"+kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k,v)
    return n

def wire(a, b, key, out=""):
    if not edit.connect_material_expressions(a, out, b, key):
        raise ValueError("Bad connection: "+str(a)+" -> "+str(b)+" "+key)

def output(n, k):
    if not edit.connect_material_property(n, "", getattr(u.MaterialProperty, "MP_"+k)):
        raise ValueError(k)

def scalar(name, value, x, y):
    return node("ScalarParameter", x, y, parameter_name=name, default_value=value)

def custom(x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = node("Custom", x, y, description=label, code=code, inputs=inputs,
             output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)))
    for name, source in sources.items():
        expr, ch = source if isinstance(source, tuple) else (source, "")
        wire(expr, n, name, ch)
    return n

def save():
    assert assets.save_loaded_asset(mat, False)
    u.log("Tour surface saved " + mat.get_name())

mat = material("M_Car")
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)
paint = node("VectorParameter", -990,-320, parameter_name="Color", default_value=u.LinearColor(1,1,1,1))
tint = node("Multiply", -740, -80)
wire(paint,tint,"A")
wire(node("VertexColor",-990,0), tint, "B")
color = node("LinearInterpolate", -520, -180)
wire(paint,color,"A")
wire(tint,color,"B")
wire(scalar("VertexTint",0,-740,150), color,"Alpha")
output(color,"BASE_COLOR")
output(scalar("Roughness",.27,-300,40),"ROUGHNESS")
output(scalar("Metallic",.35,-300,180),"METALLIC")
output(scalar("Specular",.5,-300,260),"SPECULAR")
output(scalar("ClearCoat",0.,-300,340),"CUSTOM_DATA0")
output(scalar("CoatRoughness",.04,-300,420),"CUSTOM_DATA1")
emit = node("Multiply",-260,520)
wire(color,emit,"A")
wire(scalar("Glow",0,-540,560),emit,"B")
output(emit,"EMISSIVE_COLOR")
save()

# Physically based translucent automotive glazing preserving the existing
# TintColorAndOpacity RGBA parameter interface used by ATourCarBody.
mat = material("M_Glazing")
mat.set_editor_property("two_sided", False)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
mat.set_editor_property("translucency_lighting_mode", u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
mat.set_editor_property("allow_front_layer_translucency", True)
mat.set_editor_property("screen_space_reflections", True)

tint_param = node("VectorParameter", -960, -260, parameter_name="TintColorAndOpacity",
                  default_value=u.LinearColor(0.036, 0.074, 0.12, 0.50))
cam_vec = node("CameraVectorWS", -960, 120)
normal_ws = node("VertexNormalWS", -960, 260)
rough_param = scalar("Roughness", 0.045, -520, -40)
spec_param = scalar("Specular", 0.90, -520, 60)

base_dark = custom(-520, -280, "Dark glass substrate",
                   "return saturate(Tint * 0.18);", 3, Tint=(tint_param, ""))
output(base_dark, "BASE_COLOR")
output(node("Constant", -520, -140, r=0.0), "METALLIC")
output(spec_param, "SPECULAR")
output(rough_param, "ROUGHNESS")

opacity_expr = custom(-520, 180, "Fresnel laminated glass opacity", """
float ndv = saturate(dot(normalize(N), normalize(V)));
float fresnel = pow(1.0 - ndv, 3.0);
return saturate(lerp(Alpha * 0.52, 0.88, fresnel));
""", 1, Alpha=(tint_param, "A"), N=normal_ws, V=cam_vec)
output(opacity_expr, "OPACITY")
save()

mat = material("M_Track")
pos = node("WorldPosition",-2390,0)
base = node("VertexColor",-1300,-490)
noise = u.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq.Good64x64TilingNoiseHighFreq")
# Four non-aligned projections avoid obvious repetition along the main straight.
# Project Z into both texture axes so cut faces and vertical barriers retain detail.
for i,(period,angle,variation) in enumerate(((97.,.61,.28),(227.,-.42,.19),(768.,.21,.09),(3519.,1.16,.075))):
    import math
    x,y = -2070,i*450
    values=[]
    for j,vec in enumerate(((math.cos(angle),math.sin(angle),.4),(-math.sin(angle),math.cos(angle),.73))):
        axis=node("Constant3Vector",x-100,y+j*190,constant=u.LinearColor(*(s/period for s in vec),1))
        dot=node("DotProduct",x+130,y+j*190)
        wire(pos,dot,"A")
        wire(axis,dot,"B")
        values.append(dot)
    coord=node("AppendVector",x+320,y)
    wire(values[0],coord,"A")
    wire(values[1],coord,"B")
    tex=node("TextureSample",x+550,y,texture=noise)
    tex.set_editor_property("sampler_type", u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    wire(coord,tex,"UVs")
    grain=node("LinearInterpolate",x+840,y,const_a=1.-variation,const_b=1.+variation)
    wire(tex,grain,"Alpha","R")
    mul=node("Multiply",-940+i*192,-210)
    wire(base,mul,"A")
    wire(grain,mul,"B")
    if i==1:
        rough=node("LinearInterpolate",-410,210,const_a=.66,const_b=.88)
        wire(tex,rough,"Alpha","R")
        output(rough,"ROUGHNESS")
    base=mul
output(base,"BASE_COLOR")
save()
