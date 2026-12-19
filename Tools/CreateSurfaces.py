"""Generate the two shared surface materials in a UE Python commandlet."""
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
def material(name):
    path = "/Game/Surface/" + name
    m = assets.load_asset(path) if assets.does_asset_exist(path) else u.AssetToolsHelpers.get_asset_tools().create_asset(name, "/Game/Surface", u.Material, u.MaterialFactoryNew())
    edit.delete_all_material_expressions(m)
    m.set_editor_property("two_sided", True)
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

def save():
    assert assets.save_loaded_asset(mat, False)
    u.log("Tour surface saved " + mat.get_name())

mat = material("M_Car")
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
emit = node("Multiply",-260,410)
wire(color,emit,"A")
wire(scalar("Glow",0,-540,460),emit,"B")
output(emit,"EMISSIVE_COLOR")
save()

mat = material("M_Track")
pos = node("WorldPosition",-1480,0)
xy = node("ComponentMask",-1260,0,r=True,g=True,b=False,a=False)
wire(pos,xy,"")
base = node("VertexColor",-950,-420)
noise = u.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq.Good64x64TilingNoiseHighFreq")
for i, scale in enumerate((118.0,1850.0)):
    y = i*460
    coord = node("Multiply",-1020,y,const_b=1.0/scale)
    wire(xy,coord,"A")
    tex = node("TextureSample",-840,y,texture=noise)
    if hasattr(tex, "auto_set_sample_type"):
        tex.auto_set_sample_type()
    elif not noise.get_editor_property("srgb"):
        tex.set_editor_property("sampler_type", u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    wire(coord,tex,"UVs")
    grain = node("LinearInterpolate",-560,y,const_a=.82,const_b=1.18)
    wire(tex,grain,"Alpha","R")
    mul = node("Multiply",-430+i*185,-250)
    wire(base,mul,"A")
    wire(grain,mul,"B")
    base=mul
output(base,"BASE_COLOR")
output(scalar("Roughness",.78,-230,80),"ROUGHNESS")
save()
