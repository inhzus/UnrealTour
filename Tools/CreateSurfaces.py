"""Generate the shared surface materials in a UE Python commandlet."""
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
def material(name):
    path = "/Game/Surface/" + name
    m = assets.load_asset(path) if assets.does_asset_exist(path) else u.AssetToolsHelpers.get_asset_tools().create_asset(name, "/Game/Surface", u.Material, u.MaterialFactoryNew())
    edit.delete_all_material_expressions(m)
    m.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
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

# Shared clear-coat surface used by trackside venue trim, architectural glass, and lights.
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
rough_car = scalar("Roughness",.27,-540,40)
metal_car = scalar("Metallic",.35,-540,140)
spec_car = scalar("Specular",.5,-540,240)
coat_car = scalar("ClearCoat",0.,-540,340)
coat_rough_car = scalar("CoatRoughness",.04,-540,440)
glass_mullions = scalar("GlassMullions", 0., -740, 260)
wpos_car = node("WorldPosition", -990, 260)
# Optional architectural curtain-wall mullions & subtle pane ripple (enabled only when GlassMullions > 0).
mullion_data = custom(-520, 260, "Architectural curtain-wall mullions and pane ripple", """
if (Enable < 0.5) return float4(0.0, 0.0, 0.0, 0.0);
float uCoord = (Pos.x + Pos.y) / 180.0;
float vCoord = Pos.z / 290.0;
float2 cell = float2(uCoord, vCoord);
float2 f = abs(frac(cell) - 0.5);
float2 aa = max(fwidth(cell), 0.002);
float fadeU = 1.0 - smoothstep(0.06, 0.30, aa.x);
float fadeV = 1.0 - smoothstep(0.06, 0.30, aa.y);
float barX = (1.0 - smoothstep(0.014, 0.024 + aa.x, f.x)) * fadeU;
float barY = (1.0 - smoothstep(0.010, 0.019 + aa.y, f.y)) * fadeV;
float mullion = saturate(max(barX, barY));
float2 pid = floor(cell);
float h1 = frac(sin(dot(pid, float2(127.1, 311.7))) * 43758.5453) - 0.5;
float h2 = frac(sin(dot(pid, float2(269.5, 183.3))) * 43758.5453) - 0.5;
float ripple = sin(uCoord * 6.283185) * cos(vCoord * 6.283185) * 0.004;
float nx = (h1 * 0.018 + ripple) * (1.0 - mullion) * min(fadeU, fadeV);
float ny = (h2 * 0.016 - ripple) * (1.0 - mullion) * min(fadeU, fadeV);
return float4(mullion, h1 * 0.12 * (1.0 - mullion), nx, ny);
""", 4, Pos=wpos_car, Enable=glass_mullions)
output(custom(-260, -180, "Base color with optional glass mullions", """
float3 c = Col * (1.0 + M.y);
return lerp(c, float3(0.022, 0.025, 0.030), M.x * 0.85);
""", 3, Col=color, M=mullion_data), "BASE_COLOR")
output(custom(-260, 40, "Clamped surface roughness", "return clamp(lerp(R, 0.42, M.x), 0.035, 0.96);", 1, R=rough_car, M=mullion_data), "ROUGHNESS")
output(metal_car, "METALLIC")
output(spec_car, "SPECULAR")
output(custom(-260, 340, "Clear coat masked at mullions", "return C * (1.0 - M.x);", 1, C=coat_car, M=mullion_data), "CUSTOM_DATA0")
output(custom(-260, 440, "Clamped clear coat roughness", "return clamp(CR, 0.02, 0.5);", 1, CR=coat_rough_car), "CUSTOM_DATA1")
output(custom(-260, 260, "Architectural pane normal", "return normalize(float3(M.z, M.w, 1.0));", 3, M=mullion_data), "NORMAL")
emit = node("Multiply",-260,540)
wire(color,emit,"A")
wire(scalar("Glow",0,-540,560),emit,"B")
output(emit,"EMISSIVE_COLOR")
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
save()

# Physically based translucent automotive glazing preserving the existing
# TintColorAndOpacity RGBA parameter interface used by ATourCarBody.
# Uses DefaultLit Surface Per-Pixel Lighting + Front-Layer Lumen reflections
# with crisp dielectric fresnel so sky/trees reflect cleanly while the cabin remains legible.
mat = material("M_Glazing")
mat.set_editor_property("two_sided", False)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
mat.set_editor_property("translucency_lighting_mode", u.TranslucencyLightingMode.TLM_SURFACE_PER_PIXEL_LIGHTING)
mat.set_editor_property("allow_front_layer_translucency", True)
mat.set_editor_property("screen_space_reflections", True)
mat.set_editor_property("output_translucent_velocity", True)

tint_param = node("VectorParameter", -960, -260, parameter_name="TintColorAndOpacity",
                  default_value=u.LinearColor(0.036, 0.074, 0.12, 0.50))
cam_vec = node("CameraVectorWS", -960, 120)
normal_ws = node("VertexNormalWS", -960, 260)
rough_param = scalar("Roughness", 0.010, -520, -40)
spec_param = scalar("Specular", 0.96, -520, 60)

# Deep, neutral-cool laminated glass substrate prevents milky washout at all sun angles.
base_dark = custom(-520, -280, "Dark laminated glass substrate",
                   "return saturate(Tint * float3(0.060, 0.075, 0.095));", 3, Tint=(tint_param, ""))
output(base_dark, "BASE_COLOR")
output(node("Constant", -520, -140, r=0.0), "METALLIC")
output(spec_param, "SPECULAR")
output(custom(-520, -30, "Clamped optical glass roughness", "return clamp(R, 0.004, 0.5);", 1, R=rough_param), "ROUGHNESS")

# Refined Schlick-style fresnel opacity: side windows read as sleek tinted glass
# even near normal incidence while grazing windscreens lock onto bright sky/scenery reflections.
opacity_expr = custom(-520, 180, "Fresnel laminated glass opacity", """
float ndv = saturate(dot(normalize(N), normalize(V)));
float fresnel = pow(1.0 - ndv, 2.8);
float normalTint = saturate(Alpha * 0.86);
return saturate(lerp(normalTint, 0.97, fresnel));
""", 1, Alpha=(tint_param, "A"), N=normal_ws, V=cam_vec)
output(opacity_expr, "OPACITY")
save()

# Under-chassis contact ambient occlusion & four-tire grounding shadow decal.
# Uses DBM_Stain (multiplicative GBuffer BaseColor darkening) so underlying asphalt
# aggregate, painted white lines, and kerbs remain crisp while grounding the car heavily.
# UV maps directly to car-local footprint: 580 cm length (U -> +X) x 300 cm width (V -> +Y)
# centered at car X = +2 cm, Y = 0 cm.
mat = material("M_ContactAO")
mat.set_editor_property("material_domain", u.MaterialDomain.MD_DEFERRED_DECAL)
mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MODULATE)
mat.set_editor_property("two_sided", False)

uv_ao = node("TextureCoordinate", -960, 0)
ao_strength = scalar("AOStrength", 1.0, -960, 220)
ao_tint = node("VectorParameter", -960, -220, parameter_name="ShadowTint",
               default_value=u.LinearColor(0.025, 0.028, 0.034, 1.0))

output(ao_tint, "BASE_COLOR")

ao_mask = custom(-520, 60, "Under-chassis and 4-tire contact AO SDF", """
// Car-local coordinates in cm relative to decal center (X=+2, Y=0)
float2 p = (UV - 0.5) * float2(580.0, 300.0);

// 1) Tight underbody floorpan/diffuser/splitter occlusion core (keeps sunlit edges clean)
float2 coreHalf = float2(194.0, 74.0);
float coreRad = 28.0;
float2 qc = abs(p) - (coreHalf - coreRad);
float dCore = length(max(qc, 0.0)) + min(max(qc.x, qc.y), 0.0) - coreRad;
float coreAO = (1.0 - smoothstep(-8.0, 20.0, dCore)) * 0.72;

// 2) Subtle hemispherical sky-occlusion skirt tucked close to sills and bumpers
float2 skirtHalf = float2(204.0, 81.0);
float skirtRad = 36.0;
float2 qs = abs(p) - (skirtHalf - skirtRad);
float dSkirt = length(max(qs, 0.0)) + min(max(qs.x, qs.y), 0.0) - skirtRad;
float skirtAO = (1.0 - smoothstep(-6.0, 32.0, dSkirt)) * 0.22;

// 3) Four tight tire contact patch crevices (Front X=+138, Rear X=-132, Track Y=+/-82)
float2 tFL = (p - float2( 138.0, -82.0)) / float2(30.0, 16.0);
float2 tFR = (p - float2( 138.0,  82.0)) / float2(30.0, 16.0);
float2 tRL = (p - float2(-132.0, -82.0)) / float2(32.0, 17.0);
float2 tRR = (p - float2(-132.0,  82.0)) / float2(32.0, 17.0);

float dTire = min(min(length(tFL), length(tFR)), min(length(tRL), length(tRR)));
float tireCore = (1.0 - smoothstep(0.24, 0.85, dTire)) * 0.82;
float tireSkirt = (1.0 - smoothstep(0.50, 1.40, dTire)) * 0.24;

// Combine occlusions physically via complementary transmission: 1 - prod(1 - ao_i)
float trans = (1.0 - coreAO) * (1.0 - skirtAO) * (1.0 - tireCore) * (1.0 - tireSkirt);
float combined = 1.0 - trans;

// Smooth fade to zero near decal box boundary to prevent any hard rectangular clipping
float2 edge = smoothstep(0.0, 0.12, UV) * smoothstep(0.0, 0.12, 1.0 - UV);
return saturate(combined * edge.x * edge.y * Strength) * 0.72;
""", 1, UV=uv_ao, Strength=ao_strength)
output(ao_mask, "OPACITY")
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
