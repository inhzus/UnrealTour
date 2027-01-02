"""
CreateRainV21Assets.py — Item 484 (Rain Visuals v2.1 Option C Ultra Wave 1)

UE 5.9 Editor Python script that creates & saves all non-Niagara-graph VFX assets under
Content/UnrealTour/VFX/ (/Game/UnrealTour/VFX/):
  1. T_RainRipple_4Ch      — 512x512 linear uncompressed 4-channel Lagarde wave-equation ripple texture
  2. M_TourRainDropParticle — Niagara GPU raindrop sprite material (bright water-bead head + fading tail,
                             MSM_UNLIT, BLEND_TRANSLUCENT, output_translucent_velocity=False)
  3. M_TourRainBokehParticle — Near-field (1..6 m) shallow-DOF optical bokeh water droplet disc material
  4. M_TourRainMicroSplash  — GPU SceneDepth collision micro-splash droplet material (replaces legacy white W cards)

Run via UE 5.9 Editor headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
      -ExecutePythonScript="Tools/VFX/CreateRainV21Assets.py"
"""

import os
import unreal as u

VFX_PKG_PATH = "/Game/UnrealTour/VFX"
WEATHER_MPC_PATH = "/Game/Rendering/MPC_TourWeather.MPC_TourWeather"

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()

project_dir = u.Paths.project_dir()
ripple_png_path = os.path.abspath(os.path.join(project_dir, "Saved", "VFX", "T_RainRipple_4Ch.png"))


def import_ripple_texture():
    tex_path = f"{VFX_PKG_PATH}/T_RainRipple_4Ch.T_RainRipple_4Ch"
    if not os.path.exists(ripple_png_path):
        existing = u.load_object(None, tex_path)
        if existing is not None:
            u.log(f"[RainV21] Reusing existing {tex_path} (source PNG not present locally)")
            return
        raise RuntimeError(
            f"Missing baked ripple PNG at {ripple_png_path}. "
            "Run: python Tools/VFX/BakeRainRippleTexture.py --out-png Saved/VFX/T_RainRipple_4Ch.png"
        )

    task = u.AssetImportTask()
    task.filename = ripple_png_path
    task.destination_path = VFX_PKG_PATH
    task.destination_name = "T_RainRipple_4Ch"
    task.automated = True
    task.replace_existing = True
    task.save = False
    tools.import_asset_tasks([task])

    tex_path = f"{VFX_PKG_PATH}/T_RainRipple_4Ch.T_RainRipple_4Ch"
    tex = u.load_object(None, tex_path)
    if tex is None:
        raise RuntimeError(f"Failed to import texture {tex_path}")

    # Linear uncompressed 4-channel RGBA8 (TC_VectorDisplacementmap -> PF_B8G8R8A8) with seamless wrap & mip filtering.
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_FROM_TEXTURE_GROUP)
    tex.set_editor_property("never_stream", True)
    assets.save_loaded_asset(tex)
    u.log(f"[RainV21] Imported & saved linear uncompressed 512x512 4ch ripple texture: {tex_path}")


def create_niagara_sprite_material(name: str):
    path = f"{VFX_PKG_PATH}/{name}"
    if assets.does_asset_exist(path):
        mat = u.load_asset(path)
        edit.delete_all_material_expressions(mat)
    else:
        mat = tools.create_asset(name, VFX_PKG_PATH, u.Material, u.MaterialFactoryNew())
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)
    mat.set_editor_property("used_with_niagara_sprites", True)
    return mat


def make_node(mat, kind: str, x: int, y: int, **props):
    expr = edit.create_material_expression(mat, getattr(u, f"MaterialExpression{kind}"), x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def make_custom(mat, x: int, y: int, desc: str, code: str, out_type: int, **inputs):
    out_enum = [
        u.CustomMaterialOutputType.CMOT_FLOAT1,
        u.CustomMaterialOutputType.CMOT_FLOAT2,
        u.CustomMaterialOutputType.CMOT_FLOAT3,
        u.CustomMaterialOutputType.CMOT_FLOAT4,
    ][out_type - 1]
    expr = make_node(mat, "Custom", x, y, description=desc, output_type=out_enum)
    expr.set_editor_property("code", code.strip())
    cin_list = []
    for name in inputs:
        ci = u.CustomInput()
        ci.set_editor_property("input_name", name)
        cin_list.append(ci)
    expr.set_editor_property("inputs", cin_list)
    for name, src in inputs.items():
        src_expr, src_pin = src if isinstance(src, tuple) else (src, "")
        assert edit.connect_material_expressions(src_expr, src_pin, expr, name), f"Failed wiring {name} on {desc}"
    return expr


def connect_out(mat, expr, prop_name: str, src_pin: str = ""):
    assert edit.connect_material_property(expr, src_pin, getattr(u.MaterialProperty, f"MP_{prop_name}"))


def save_material(mat, label: str):
    # Commandlet runs with -NullRHI (no renderer); save directly without recompile_material.
    assets.save_loaded_asset(mat, False)
    u.log(f"[RainV21] Saved Niagara sprite material: {label}")


def build_rain_drop_material(weather_mpc):
    """
    M_TourRainDropParticle:
    Velocity-aligned GPU raindrop sprite with realistic bright lower water-bead head
    and softly tapering upper motion-blur tail (zero rigid white bars).
    """
    mat = create_niagara_sprite_material("M_TourRainDropParticle")
    uv0 = make_node(mat, "TextureCoordinate", -900, -180, coordinate_index=0)
    pcol = make_node(mat, "ParticleColor", -900, -40)
    show = make_node(mat, "CollectionParameter", -900, 120, collection=weather_mpc, parameter_name="ShowroomMask")
    rain = make_node(mat, "CollectionParameter", -900, 240, collection=weather_mpc, parameter_name="RainIntensity")
    sky = make_node(mat, "CollectionParameter", -900, 360, collection=weather_mpc, parameter_name="SunAndSkyTint")
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -900, 420)
    head_pos = make_node(mat, "CollectionParameter", -900, 480, collection=weather_mpc, parameter_name="FocusHeadlightPos")
    head_dir = make_node(mat, "CollectionParameter", -900, 600, collection=weather_mpc, parameter_name="FocusHeadlightDir")
    wpos = make_node(mat, "WorldPosition", -900, 720)

    em = make_custom(mat, -360, -140, "Route B-v3 Dark-background-safe SkyDist rain needle radiance + headlight catchlight", """
float v = saturate(UV0.y);
float headCaustic = exp(-pow((v - 0.80) / 0.18, 2.0));
// Restrained SkyDist-calibrated radiance (never blows out into harsh white barcode dashes over dark pine hills!)
float3 physSky = clamp(SkyDist, float3(0.014, 0.018, 0.024), float3(0.95, 1.02, 1.12));
float3 dropColor = physSky * float3(0.94, 0.98, 1.04) * (0.54 + 0.26 * headCaustic);
float headGlint = 0.0;
float hs = saturate(HeadPos.w);
if (hs > 1e-3)
{
    float3 toDrop = WPos - HeadPos.xyz;
    float d = length(toDrop);
    float maxR = max(HeadDir.w, 1200.0);
    if (d > 60.0 && d < maxR)
    {
        float cone = smoothstep(0.8090, 0.9659, dot(toDrop / max(d, 1.0), normalize(HeadDir.xyz + float3(1e-5, 0.0, 0.0))));
        float atten = exp(-d * 0.00050) * (1.0 - smoothstep(maxR * 0.72, maxR, d));
        headGlint = hs * cone * atten * (0.85 + 1.45 * headCaustic);
    }
}
float3 catchlight = float3(0.94, 0.97, 1.00) * headGlint * 1.30;
return (dropColor + catchlight) * saturate(Showroom);
""", 3, UV0=uv0, ParticleRGB=(pcol, ""), SkyDist=(sky_dist, ""), Showroom=show, HeadPos=(head_pos, ""), HeadDir=(head_dir, ""), WPos=wpos)
    connect_out(mat, em, "EMISSIVE_COLOR")

    op = make_custom(mat, -360, 120, "Route B-v3 Single cubic-Hermite anti-aliased water filament (zero 3-stripe TAA dot-shatter!)", """
float active = saturate(Showroom) * saturate(RainInt * 1.30);
if (active <= 1e-4) return 0.0;
float uDist = abs(UV0.x - 0.5) * 2.0;
float v = saturate(UV0.y);
// Smooth single cubic-Hermite ribbon profile eliminates TAA dotted triple-track banding cleanly!
float widthEnv = pow(saturate(1.0 - uDist * uDist * (3.0 - 2.0 * uDist)), 1.75);
float lenEnv = smoothstep(0.02, 0.32, v) * (1.0 - smoothstep(0.76, 0.99, v));
return saturate(widthEnv * lenEnv * ParticleA * active * 0.36);
""", 1, UV0=uv0, ParticleA=(pcol, "A"), Showroom=show, RainInt=rain)
    connect_out(mat, op, "OPACITY")
    save_material(mat, f"{VFX_PKG_PATH}/M_TourRainDropParticle")


def build_rain_bokeh_material(weather_mpc):
    """
    M_TourRainBokehParticle:
    Near-lens (1..6 m) shallow depth-of-field optical bokeh water droplet disc.
    Produces soft luminous circular bokeh rings with subtle Fresnel rim highlight.
    """
    mat = create_niagara_sprite_material("M_TourRainBokehParticle")
    uv0 = make_node(mat, "TextureCoordinate", -900, -180, coordinate_index=0)
    pcol = make_node(mat, "ParticleColor", -900, -40)
    show = make_node(mat, "CollectionParameter", -900, 120, collection=weather_mpc, parameter_name="ShowroomMask")
    rain = make_node(mat, "CollectionParameter", -900, 240, collection=weather_mpc, parameter_name="RainIntensity")
    sky = make_node(mat, "CollectionParameter", -900, 360, collection=weather_mpc, parameter_name="SunAndSkyTint")
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -900, 420)
    head_pos = make_node(mat, "CollectionParameter", -900, 480, collection=weather_mpc, parameter_name="FocusHeadlightPos")
    head_dir = make_node(mat, "CollectionParameter", -900, 600, collection=weather_mpc, parameter_name="FocusHeadlightDir")
    wpos = make_node(mat, "WorldPosition", -900, 720)

    em = make_custom(mat, -360, -140, "Contender A SkyDist-calibrated near-field streak wisp radiance (zero white snowballs)", """
float v = saturate(UV0.y);
float uDist = abs(UV0.x - 0.5) * 2.0;
float core = exp(-uDist * uDist * 8.0);
float3 physSky = clamp(SkyDist, float3(0.015, 0.020, 0.028), float3(1.10, 1.18, 1.28));
float headGlint = 0.0;
float hs = saturate(HeadPos.w);
if (hs > 1e-3)
{
    float3 toDrop = WPos - HeadPos.xyz;
    float d = length(toDrop);
    float maxR = max(HeadDir.w, 1200.0);
    if (d > 60.0 && d < maxR)
    {
        float cone = smoothstep(0.8090, 0.9659, dot(toDrop / max(d, 1.0), normalize(HeadDir.xyz + float3(1e-5, 0.0, 0.0))));
        float atten = exp(-d * 0.00050) * (1.0 - smoothstep(maxR * 0.72, maxR, d));
        headGlint = hs * cone * atten * (0.65 + 0.45 * core);
    }
}
float3 baseCol = physSky * float3(0.95, 0.98, 1.04) * (0.76 + 0.36 * core);
return (baseCol + float3(0.94, 0.97, 1.00) * headGlint * 0.95) * saturate(Showroom);
""", 3, UV0=uv0, ParticleRGB=(pcol, ""), SkyDist=(sky_dist, ""), Showroom=show, HeadPos=(head_pos, ""), HeadDir=(head_dir, ""), WPos=wpos)
    connect_out(mat, em, "EMISSIVE_COLOR")

    op = make_custom(mat, -360, 120, "Contender A Radial velocity-blurred near-field streak wisp opacity", """
float active = saturate(Showroom) * saturate(RainInt);
if (active <= 1e-4) return 0.0;
float u = abs(UV0.x - 0.5) * 2.0;
float v = saturate(UV0.y);
// Softly defocused translucent velocity-blurred rain wisp (never an opaque white circle!)
float widthEnv = pow(saturate(1.0 - smoothstep(0.0, 0.85, u)), 2.1);
float lenEnv = smoothstep(0.0, 0.35, v) * (1.0 - smoothstep(0.72, 1.0, v));
return saturate(widthEnv * lenEnv * ParticleA * active);
""", 1, UV0=uv0, ParticleA=(pcol, "A"), Showroom=show, RainInt=rain)
    connect_out(mat, op, "OPACITY")
    save_material(mat, f"{VFX_PKG_PATH}/M_TourRainBokehParticle")


def build_micro_splash_material(weather_mpc):
    """
    M_TourRainMicroSplash:
    Delicate GPU SceneDepth collision micro-splash water bead + mist puff (replaces legacy white W cards).
    Uses DepthFade so surface impacts blend organically into wet asphalt, car roofs & rear wings.
    """
    mat = create_niagara_sprite_material("M_TourRainMicroSplash")
    uv0 = make_node(mat, "TextureCoordinate", -960, -180, coordinate_index=0)
    pcol = make_node(mat, "ParticleColor", -960, -40)
    show = make_node(mat, "CollectionParameter", -960, 120, collection=weather_mpc, parameter_name="ShowroomMask")
    rain = make_node(mat, "CollectionParameter", -960, 240, collection=weather_mpc, parameter_name="RainIntensity")
    sky = make_node(mat, "CollectionParameter", -960, 360, collection=weather_mpc, parameter_name="SunAndSkyTint")
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -960, 420)
    df_dist = make_node(mat, "ScalarParameter", -720, 480, parameter_name="DepthFadeCm", default_value=2.5)
    one = make_node(mat, "Constant", -720, 580, r=1.0)
    df = make_node(mat, "DepthFade", -520, 500, fade_distance_default=2.5)
    assert edit.connect_material_expressions(one, "", df, "Opacity")
    assert edit.connect_material_expressions(df_dist, "", df, "FadeDistance")

    em = make_custom(mat, -320, -140, "Route B-v3 SkyDist-matched jewel-crisp rebound splash crown radiance", """
float3 physSky = clamp(SkyDist, float3(0.014, 0.018, 0.024), float3(0.95, 1.02, 1.12));
return physSky * lerp(0.58, 0.96, saturate(1.0 - UV0.y)) * saturate(Showroom);
""", 3, UV0=uv0, ParticleRGB=(pcol, ""), SkyDist=(sky_dist, ""), Showroom=show)
    connect_out(mat, em, "EMISSIVE_COLOR")

    op = make_custom(mat, -320, 140, "Route B-v3 Crisp sparkling pin-point splash crown (zero blurry grey confetti)", """
float active = saturate(Showroom) * saturate(RainInt);
if (active <= 1e-4) return 0.0;
float yUp = saturate(1.0 - UV0.y);
float xOff = (UV0.x - 0.5) * 2.0;
float fanWidth = lerp(0.28, 0.88, yUp);
float xNorm = abs(xOff) / max(fanWidth, 0.16);
float crownRing = (1.0 - smoothstep(0.08, 0.88, xNorm)) * smoothstep(0.0, 0.14, yUp) * (1.0 - smoothstep(0.52, 0.96, yUp));
float crownSpikes = pow(saturate(sin(xOff * 13.0) * 0.5 + 0.5), 2.8) * smoothstep(0.06, 0.28, yUp) * (1.0 - smoothstep(0.50, 0.88, yUp)) * (1.0 - smoothstep(0.24, 0.86, xNorm));
return saturate((crownRing * 0.42 + crownSpikes * 0.78) * ParticleA * active * saturate(DepthFadeVal));
""", 1, UV0=uv0, ParticleA=(pcol, "A"), Showroom=show, RainInt=rain, DepthFadeVal=df)
    connect_out(mat, op, "OPACITY")
    save_material(mat, f"{VFX_PKG_PATH}/M_TourRainMicroSplash")


def build_spray_droplet_material(weather_mpc):
    """
    Route B-v3: M_TourSprayDropletParticle
    Dedicated GPU Niagara sprite material for NS_TourSprayDropletsGPU (10,500 ballistic liquid micro-droplets
    & lateral puddle bow-waves, MSM_UNLIT, BLEND_TRANSLUCENT, output_translucent_velocity=False).
    Consumes 32-bit float ParticleColor:
      R = live 3D analytical ruby taillight/strobe scatter power (0..4.0, ZERO 8-bit clamping!)
      G = specular liquid glint factor
      B = puddle bow-wave flag [0..1]
      A = particle opacity
    """
    mat = create_niagara_sprite_material("M_TourSprayDropletParticle")
    uv0 = make_node(mat, "TextureCoordinate", -960, -240, coordinate_index=0)
    pcol = make_node(mat, "ParticleColor", -960, -100)
    show = make_node(mat, "CollectionParameter", -960, 40, collection=weather_mpc, parameter_name="ShowroomMask")
    sky_dist = make_node(mat, "SkyAtmosphereDistantLightScatteredLuminance", -960, 160)
    head_pos = make_node(mat, "CollectionParameter", -960, 280, collection=weather_mpc, parameter_name="FocusHeadlightPos")
    head_dir = make_node(mat, "CollectionParameter", -960, 400, collection=weather_mpc, parameter_name="FocusHeadlightDir")
    wpos = make_node(mat, "WorldPosition", -960, 520)

    em = make_custom(mat, -340, -140, "Route B-v3 Glittering liquid spray droplet & bow-wave radiance + live 32-bit ruby backlight", """
float showM = saturate(Showroom);
if (showM <= 1e-4) return float3(0.0, 0.0, 0.0);
float2 p = (UV0 - 0.5) * 2.0;
float beadHead = exp(-pow((UV0.y - 0.78) / 0.22, 2.0)) * exp(-p.x * p.x * 5.0);
float3 physSky = clamp(SkyDist, float3(0.012, 0.016, 0.022), float3(1.15, 1.22, 1.32));
float skyLuma = dot(physSky, float3(0.2126, 0.7152, 0.0722));
float3 coolMist = lerp(float3(skyLuma, skyLuma, skyLuma), physSky, 0.55) * float3(0.88, 0.94, 1.02);

float glint = saturate(ParticleRGB.g);
float isBowWave = saturate(ParticleRGB.b);
float3 liquidBase = coolMist * (lerp(0.55, 0.88, isBowWave) + beadHead * (0.48 + 0.52 * glint));

// Forward headlight cone catchlight on spray droplets
float3 headCol = float3(0.0, 0.0, 0.0);
float hs = saturate(HeadPos.w);
if (hs > 1e-3)
{
    float3 toDrop = WPos - HeadPos.xyz;
    float d = length(toDrop);
    float maxR = max(HeadDir.w, 1200.0);
    if (d > 80.0 && d < maxR)
    {
        float cone = smoothstep(0.8090, 0.9659, dot(toDrop / max(d, 1.0), normalize(HeadDir.xyz + float3(1e-5, 0.0, 0.0))));
        float atten = exp(-d * 0.00050) * (1.0 - smoothstep(maxR * 0.72, maxR, d));
        headCol = float3(0.92, 0.96, 1.00) * (hs * cone * atten * (0.65 + 0.95 * beadHead));
    }
}

// Live 32-bit float analytical ruby taillight / 4 Hz FIA rain-light backscatter (zero 8-bit clamping!)
float rubyDrive = max(ParticleRGB.r, 0.0);
float redExp = clamp(0.45 + skyLuma * 2.1, 0.48, 1.55);
float3 rubyCol = float3(1.18, 0.0, 0.024) * (rubyDrive * redExp * (0.65 + 0.85 * beadHead));

return (liquidBase + headCol + rubyCol) * showM;
""", 3, UV0=uv0, ParticleRGB=(pcol, ""), SkyDist=(sky_dist, ""), Showroom=show, HeadPos=(head_pos, ""), HeadDir=(head_dir, ""), WPos=wpos)
    connect_out(mat, em, "EMISSIVE_COLOR")

    op = make_custom(mat, -340, 140, "Route B-v3 Atomized teardrop streak & liquid bow-wave filament opacity", """
float showM = saturate(Showroom);
if (showM <= 1e-4) return 0.0;
float u = abs(UV0.x - 0.5) * 2.0;
float v = saturate(UV0.y);
// Sharp liquid droplet head with softly tapering velocity streak (zero blurry cotton spheres!)
float widthEnv = pow(saturate(1.0 - u * u * (3.0 - 2.0 * u)), 1.8);
float lenEnv = smoothstep(0.04, 0.36, v) * (1.0 - smoothstep(0.80, 0.99, v));
float isBowWave = saturate(ParticleRGB.b);
float peakCap = lerp(0.56, 0.68, isBowWave);
return min(peakCap, saturate(widthEnv * lenEnv * ParticleA * showM));
""", 1, UV0=uv0, ParticleRGB=(pcol, ""), ParticleA=(pcol, "A"), Showroom=show)
    connect_out(mat, op, "OPACITY")
    save_material(mat, f"{VFX_PKG_PATH}/M_TourSprayDropletParticle")


def main():
    weather_mpc = u.load_object(None, WEATHER_MPC_PATH)
    if weather_mpc is None:
        raise RuntimeError(f"Missing weather MPC: {WEATHER_MPC_PATH}")

    import_ripple_texture()
    build_rain_drop_material(weather_mpc)
    build_rain_bokeh_material(weather_mpc)
    build_micro_splash_material(weather_mpc)
    build_spray_droplet_material(weather_mpc)
    u.log("[RainV21] All Wave 1 + Route B-v3 GPU Spray texture & Niagara sprite material assets saved successfully.")


if __name__ == "__main__":
    main()
