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
