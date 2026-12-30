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
    head_pos = make_node(mat, "CollectionParameter", -900, 480, collection=weather_mpc, parameter_name="FocusHeadlightPos")
    head_dir = make_node(mat, "CollectionParameter", -900, 600, collection=weather_mpc, parameter_name="FocusHeadlightDir")
    wpos = make_node(mat, "WorldPosition", -900, 720)

    em = make_custom(mat, -360, -140, "Raindrop bead-head + fading tail radiance + Wave 4 headlight cone catchlight", """
float v = saturate(UV0.y);
// VelocityAligned Niagara sprite: v near 0.78..0.92 is leading droplet head; v -> 0 is trailing blur tail.
float headCaustic = exp(-pow((v - 0.80) / 0.14, 2.0));
float uDist = abs(UV0.x - 0.5) * 2.0;
float coreSpec = exp(-uDist * uDist * 5.2) * (0.55 + 0.85 * headCaustic);
float3 skyBase = max(SunSky.rgb, float3(0.28, 0.33, 0.40));
float3 dropColor = ParticleRGB * lerp(skyBase, float3(0.92, 0.96, 1.00), 0.35 + 0.45 * headCaustic);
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
        float atten = exp(-d * 0.00052) * (1.0 - smoothstep(maxR * 0.72, maxR, d));
        headGlint = hs * cone * atten * (0.65 + 1.15 * headCaustic);
    }
}
float3 catchlight = float3(0.94, 0.97, 1.00) * headGlint * 1.45;
return (dropColor * (0.72 + 0.88 * coreSpec) + catchlight) * saturate(Showroom);
""", 3, UV0=uv0, ParticleRGB=(pcol, ""), SunSky=(sky, ""), Showroom=show, HeadPos=(head_pos, ""), HeadDir=(head_dir, ""), WPos=wpos)
    connect_out(mat, em, "EMISSIVE_COLOR")

    op = make_custom(mat, -360, 120, "Raindrop teardrop bead-head + tapered tail opacity", """
float active = saturate(Showroom) * saturate(RainInt * 1.25);
if (active <= 1e-4) return 0.0;
float u = (UV0.x - 0.5) * 2.0;
float v = saturate(UV0.y);
// Taper width gently from wider droplet head (v ~ 0.82) to fine motion-blur tail (v -> 0.0)
float halfWidthAtV = lerp(0.46, 0.96, smoothstep(0.05, 0.82, v));
float radial = 1.0 - smoothstep(0.0, halfWidthAtV, abs(u));
radial = pow(saturate(radial), 1.85);
// Soft upper tail fade + bright rounded leading bead head
float tailRamp = smoothstep(0.0, 0.62, v);
float headCap = 1.0 - smoothstep(0.84, 1.0, v);
float headBoost = 0.55 + 0.65 * exp(-pow((v - 0.80) / 0.16, 2.0));
float shape = radial * tailRamp * headCap * headBoost;
return saturate(shape * ParticleA * active);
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
    head_pos = make_node(mat, "CollectionParameter", -900, 480, collection=weather_mpc, parameter_name="FocusHeadlightPos")
    head_dir = make_node(mat, "CollectionParameter", -900, 600, collection=weather_mpc, parameter_name="FocusHeadlightDir")
    wpos = make_node(mat, "WorldPosition", -900, 720)

    em = make_custom(mat, -360, -140, "Near-lens optical bokeh droplet radiance + Wave 4 headlight catchlight", """
float2 p = (UV0 - 0.5) * 2.0;
float r = length(p);
// Photographic lens bokeh: soft luminous disc with faint bright optical rim around r ~ 0.68
float rim = exp(-pow((r - 0.66) / 0.18, 2.0)) * 0.42;
float topGlint = saturate(-p.y * 0.5 + 0.5) * 0.22;
float3 skyBase = max(SunSky.rgb, float3(0.32, 0.37, 0.44));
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
        float atten = exp(-d * 0.00052) * (1.0 - smoothstep(maxR * 0.72, maxR, d));
        headGlint = hs * cone * atten * (0.75 + rim);
    }
}
float3 baseCol = ParticleRGB * lerp(skyBase, float3(0.95, 0.98, 1.0), 0.45) * (0.78 + rim + topGlint);
return (baseCol + float3(0.94, 0.97, 1.00) * headGlint * 1.15) * saturate(Showroom);
""", 3, UV0=uv0, ParticleRGB=(pcol, ""), SunSky=(sky, ""), Showroom=show, HeadPos=(head_pos, ""), HeadDir=(head_dir, ""), WPos=wpos)
    connect_out(mat, em, "EMISSIVE_COLOR")

    op = make_custom(mat, -360, 120, "Near-lens optical bokeh droplet opacity", """
float active = saturate(Showroom) * saturate(RainInt);
if (active <= 1e-4) return 0.0;
float2 p = (UV0 - 0.5) * 2.0;
float r = length(p);
float disc = 1.0 - smoothstep(0.45, 0.98, r);
float rim = exp(-pow((r - 0.68) / 0.16, 2.0)) * 0.35;
float bokeh = saturate(disc * 0.72 + rim * disc);
return saturate(bokeh * ParticleA * active);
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
    df_dist = make_node(mat, "ScalarParameter", -720, 480, parameter_name="DepthFadeCm", default_value=6.0)
    one = make_node(mat, "Constant", -720, 580, r=1.0)
    df = make_node(mat, "DepthFade", -520, 500, fade_distance_default=6.0)
    assert edit.connect_material_expressions(one, "", df, "Opacity")
    assert edit.connect_material_expressions(df_dist, "", df, "FadeDistance")

    em = make_custom(mat, -320, -140, "Collision micro-splash droplet radiance", """
float2 p = (UV0 - 0.5) * 2.0;
float r = length(p);
float bead = exp(-r * r * 7.5);
float3 skyBase = max(SunSky.rgb, float3(0.30, 0.35, 0.42));
return ParticleRGB * lerp(skyBase, float3(0.92, 0.96, 1.0), 0.32 + 0.40 * bead) * (0.75 + 0.55 * bead) * saturate(Showroom);
""", 3, UV0=uv0, ParticleRGB=(pcol, ""), SunSky=(sky, ""), Showroom=show)
    connect_out(mat, em, "EMISSIVE_COLOR")

    op = make_custom(mat, -320, 140, "Collision micro-splash droplet opacity", """
float active = saturate(Showroom) * saturate(RainInt);
if (active <= 1e-4) return 0.0;
float2 p = (UV0 - 0.5) * 2.0;
float r = length(p);
float bead = exp(-r * r * 5.2) * (1.0 - smoothstep(0.65, 1.0, r));
float mist = exp(-r * r * 2.2) * 0.28 * (1.0 - smoothstep(0.75, 1.0, r));
return saturate((bead + mist) * ParticleA * active * saturate(DepthFadeVal));
""", 1, UV0=uv0, ParticleA=(pcol, "A"), Showroom=show, RainInt=rain, DepthFadeVal=df)
    connect_out(mat, op, "OPACITY")
    save_material(mat, f"{VFX_PKG_PATH}/M_TourRainMicroSplash")


def main():
    weather_mpc = u.load_object(None, WEATHER_MPC_PATH)
    if weather_mpc is None:
        raise RuntimeError(f"Missing weather MPC: {WEATHER_MPC_PATH}")

    import_ripple_texture()
    build_rain_drop_material(weather_mpc)
    build_rain_bokeh_material(weather_mpc)
    build_micro_splash_material(weather_mpc)
    u.log("[RainV21] All Wave 1 texture & Niagara sprite material assets saved successfully.")


if __name__ == "__main__":
    main()
