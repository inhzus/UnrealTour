"""Create /Game/Vehicle/M_WheelRadialBlur for Visuals 3.0 Wave 3 rotating wheel-blur discs.

Run strictly headless via UE 5.9 Python commandlet:
  UnrealEditor-Cmd.exe UnrealTour.uproject -NullRHI -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/Vehicle/CreateWheelRadialBlurMaterial.py

Design contract:
  - Non-spinning annular rim-blur disc mounted on the steered/cambered wheel upright.
  - BLEND_TRANSLUCENT, MSM_DEFAULT_LIT, TLM_SURFACE, output_translucent_velocity=False
    (zero linear spoke smear; car-relative translational velocity only).
  - Concentric azimuthal blurred forged-spoke bands + anisotropic brushed metallic specular
    + semi-transparent inter-spoke windows keeping stationary brake calipers & glowing
    rotors crisp behind spinning spokes.
  - Driven by BlurAlpha [0..1], SpinSpeed [0..1], BrakeDiscTempNorm [0..1], BrakeDust01 [0..1].
"""
import unreal as u

DEST = "/Game/Vehicle"
MAT_NAME = "M_WheelRadialBlur"
MAT_PATH = f"{DEST}/{MAT_NAME}"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def node(mat, kind: str, x: int, y: int, **props):
    n = edit.create_material_expression(mat, getattr(u, f"MaterialExpression{kind}"), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(src, dst, pin: str, src_pin: str = ""):
    assert edit.connect_material_expressions(src, src_pin, dst, pin), f"wire failed -> {pin}"


def out_prop(mat, expr, prop_name: str, src_pin: str = ""):
    assert edit.connect_material_property(expr, src_pin, getattr(u.MaterialProperty, f"MP_{prop_name}"))


def custom(mat, x: int, y: int, label: str, code: str, size: int, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = node(
        mat,
        "Custom",
        x,
        y,
        description=label,
        code=code.strip(),
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
    )
    for name, src in sources.items():
        expr, ch = src if isinstance(src, tuple) else (src, "")
        wire(expr, n, name, ch)
    return n


def main():
    if assets.does_asset_exist(MAT_PATH):
        mat = assets.load_asset(MAT_PATH)
    else:
        mat = tools.create_asset(MAT_NAME, DEST, u.Material, u.MaterialFactoryNew())
    edit.delete_all_material_expressions(mat)

    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("translucency_lighting_mode", u.TranslucencyLightingMode.TLM_SURFACE)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    uv0 = node(mat, "TextureCoordinate", -1100, -240, coordinate_index=0)
    blur_alpha = node(mat, "ScalarParameter", -1100, -80, parameter_name="BlurAlpha", default_value=0.0)
    spin_speed = node(mat, "ScalarParameter", -1100, 40, parameter_name="SpinSpeed", default_value=0.0)
    disc_temp = node(mat, "ScalarParameter", -1100, 160, parameter_name="BrakeDiscTempNorm", default_value=0.0)
    brake_dust = node(mat, "ScalarParameter", -1100, 280, parameter_name="BrakeDust01", default_value=0.0)
    spoke_count = node(mat, "ScalarParameter", -1100, 380, parameter_name="SpokeCount", default_value=10.0)
    rim_lip = node(mat, "ScalarParameter", -1100, 480, parameter_name="RimLipHighlight", default_value=0.28)
    spoke_density = node(mat, "ScalarParameter", -1100, 580, parameter_name="SpokeDensity", default_value=0.44)
    rim_tint = node(
        mat,
        "VectorParameter",
        -1100,
        700,
        parameter_name="RimTint",
        default_value=u.LinearColor(0.14, 0.15, 0.17, 1.0),
    )

    # Polar radial-blur spoke ring profile (Visuals 3.1B: per-car SpokeCount, RimTint & machined lip):
    # UV0.x = radial [0 = hub inner, 1 = outer rim lip], UV0.y = azimuth [0..1]
    base_col = custom(
        mat,
        -460,
        -260,
        "Visuals 3.1B Per-car spoke-matched anisotropic radial motion-blurred forged rim albedo + brake dust",
        """
float r = saturate(UV0.x);
float ang = UV0.y * 6.2831853;
float spk = clamp(Spokes, 5.0, 16.0);
float spin = saturate(Spin);
// Concentric machined spoke-shoulder rings + anisotropic metallic highlight sweep
float innerHubRing = 1.0 - smoothstep(0.0, 0.20, r);
float midSpokeShoulder = exp(-pow((r - 0.50) / 0.22, 2.0));
float outerSpokeFork = exp(-pow((r - 0.78) / 0.11, 2.0));
float outerLipRing = smoothstep(0.84, 0.97, r);
float anisoSheen = 0.82 + 0.34 * pow(abs(sin(ang * 2.0 + 0.35)), 1.65);
// Per-car spoke cadence harmonics flatten smoothly as wheel RPM climbs from 30 -> 120+ km/h
float beatAmp = lerp(0.14, 0.015, spin);
float streakBeat = beatAmp * (0.68 * sin(ang * spk + r * 2.4) + 0.32 * cos(ang * spk * 2.0 - r * 3.6));
float lipBoost = clamp(LipHi, 0.10, 0.60) * outerLipRing;
float bandLuma = saturate(0.56 + 0.24 * midSpokeShoulder + 0.16 * outerSpokeFork + lipBoost + 0.20 * innerHubRing + streakBeat);
float3 dustDark = lerp(float3(1.0, 1.0, 1.0), float3(0.68, 0.65, 0.63), saturate(Dust));
return saturate(Tint * bandLuma * anisoSheen * dustDark);
""",
        3,
        UV0=uv0,
        Spin=spin_speed,
        Dust=brake_dust,
        Tint=(rim_tint, ""),
        Spokes=spoke_count,
        LipHi=rim_lip,
    )
    out_prop(mat, base_col, "BASE_COLOR")

    metallic = custom(
        mat,
        -460,
        -60,
        "Forged metallic rim sheen attenuated by brake dust",
        "return saturate(lerp(0.82, 0.52, saturate(Dust)));",
        1,
        Dust=brake_dust,
    )
    out_prop(mat, metallic, "METALLIC")

    roughness = custom(
        mat,
        -460,
        80,
        "Radial-blurred brushed alloy roughness + brake dust",
        """
float r = saturate(UV0.x);
float baseR = lerp(0.24, 0.34, saturate(Spin));
// Outer rim lip stays crisply machined
baseR = lerp(baseR, 0.19, smoothstep(0.85, 0.97, r));
return clamp(baseR + saturate(Dust) * 0.14, 0.12, 0.62);
""",
        1,
        UV0=uv0,
        Spin=spin_speed,
        Dust=brake_dust,
    )
    out_prop(mat, roughness, "ROUGHNESS")

    # Wave 4: Analytic warm orange-crimson brake-disc thermal reflection inside blurred spokes
    rim_glow = custom(
        mat,
        -460,
        240,
        "Analytic glowing brake-disc bounce reflected inside spinning wheel spokes",
        """
float t = saturate(TempNorm);
float alpha = saturate(BlurA);
if (t <= 1e-4 || alpha <= 1e-4) return float3(0.0, 0.0, 0.0);
float r = saturate(UV0.x);
// Strongest on the inner spoke half adjacent to the 800 C rotor, decaying cleanly toward outer lip
float radialBounce = (1.0 - smoothstep(0.18, 0.88, r)) * smoothstep(0.02, 0.16, r);
float3 cCherry = float3(1.00, 0.020, 0.003);
float3 cOrange = float3(1.00, 0.160, 0.010);
float3 bb = lerp(cCherry, cOrange, pow(t, 0.85));
float bounceInt = lerp(0.08, 0.72, pow(t, 1.55)) * radialBounce * alpha;
return bb * bounceInt;
""",
        3,
        UV0=uv0,
        TempNorm=disc_temp,
        BlurA=blur_alpha,
    )
    out_prop(mat, rim_glow, "EMISSIVE_COLOR")

    # Semi-transparent blurred spoke envelope:
    # Dense near hub & outer lip, cleanly semi-open across mid-spokes so stationary caliper & glowing rotor stay crisp
    # while fully replacing the attenuated underlying static spokes (zero double-exposure).
    opacity = custom(
        mat,
        -460,
        420,
        "Visuals 3.1B Per-car spoke-matched radial blur opacity preserving caliper & rotor legibility",
        """
float a = saturate(BlurA);
if (a <= 1e-4) return 0.0;
float r = saturate(UV0.x);
float ang = UV0.y * 6.2831853;
float spk = clamp(Spokes, 5.0, 16.0);
float dens = clamp(Density, 0.32, 0.62);
float innerFade = smoothstep(0.0, 0.09, r);
float outerFade = 1.0 - smoothstep(0.92, 1.0, r);
float subtleWave = lerp(0.08, 0.01, saturate(Spin)) * sin(ang * spk);
// Higher forged-metal coverage at hub/outer rim shoulder, semi-open mid-window for stationary caliper/rotor
float spokeCoverage = lerp(dens + 0.24, dens, sin(r * 3.14159265)) + 0.26 * smoothstep(0.78, 0.94, r) + subtleWave;
return saturate(a * 0.90 * spokeCoverage * innerFade * outerFade);
""",
        1,
        UV0=uv0,
        BlurA=blur_alpha,
        Spin=spin_speed,
        Spokes=spoke_count,
        Density=spoke_density,
    )
    out_prop(mat, opacity, "OPACITY")

    assert assets.save_loaded_asset(mat, False), f"Failed saving {MAT_PATH}"
    u.log(f"[WheelBlur] Saved {MAT_PATH} (BLEND_TRANSLUCENT, MSM_DEFAULT_LIT, output_translucent_velocity=False)")


if __name__ == "__main__":
    main()
