"""Shared P0-3 Zero-RT-Pool Hybrid On-Track Automotive Glass Reflection Helper.

Restores crisp mirror-like sky, horizon-break, cloud-band, and sun-glint Fresnel reflections
on curved GT3 automotive glazing (windshields, side windows, rear glass) when on-track Epic
disables global FrontLayer translucency reflections (0 MB RT pool overhead, ~0.02 ms GPU),
while leaving Showroom (ShowroomMask == 0, where FrontLayer=1 is active), metallic mirror
regions (M >= 0.5), and active headlight/brake emitters 100% untouched.
"""
import unreal as u

lib = u.MaterialEditingLibrary


def _expr(mat, kind, x, y, **kwargs):
    node = lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in kwargs.items():
        node.set_editor_property(k, v)
    return node


def _wire(a, b, pin, out=""):
    assert lib.connect_material_expressions(a, out, b, pin), f"wire {a}->{b}:{pin}"
    return b


def build_outdoor_glass_reflection_nodes(
    mat,
    weather_mpc,
    norm_ws,
    cam_vec,
    metallic_node,
    use_dual_node,
    emis_tex_node,
    wet_node,
    base_emissive_node,
    x: int = 80,
    y: int = 480,
):
    """Add crisp live-atmosphere Schlick Fresnel + horizon-break + GGX sun-glint reflections
    onto outdoor non-metallic GT3 glass emissive output (strictly 0 in Showroom)."""
    mpc_show = _expr(mat, "CollectionParameter", x - 520, y + 180, collection=weather_mpc, parameter_name="ShowroomMask")
    mpc_sky = _expr(mat, "CollectionParameter", x - 520, y + 270, collection=weather_mpc, parameter_name="SunAndSkyTint")
    sun_dir = _expr(mat, "SkyAtmosphereLightDirection", x - 520, y + 360)
    sun_illum = _expr(mat, "SkyAtmosphereLightIlluminance", x - 520, y + 450)
    sky_dist = _expr(mat, "SkyAtmosphereDistantLightScatteredLuminance", x - 520, y + 540)

    inputs = []
    for pname in ("BaseEmis", "EmisTex", "N", "V", "M", "UseDual", "Showroom", "SkyTint", "SunDir", "SunIllum", "SkyDist", "Wet"):
        ci = u.CustomInput()
        ci.set_editor_property("input_name", pname)
        inputs.append(ci)

    node = _expr(
        mat, "Custom", x, y,
        description="P0-3 Zero-RT-Pool Hybrid On-Track Automotive Glass Sky/Horizon/Sun Fresnel Reflection",
        inputs=inputs,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
float outdoor = saturate(Showroom);
if (outdoor <= 0.01 || M >= 0.45)
{
    return BaseEmis;
}

// Suppress sky reflection on lit headlight/taillight emitter pixels so lamps stay crisp
float emisPeak = max(EmisTex.r, max(EmisTex.g, EmisTex.b));
float glassMask = 1.0 - smoothstep(0.08, 0.35, emisPeak);
// Allow a gentle clear-polycarbonate outer sheen on dark rear lens housings (0.35x) vs full 1.0x on cabin glass
float lensWeight = (UseDual >= 0.5) ? 0.32 : 1.0;
float weight = outdoor * glassMask * lensWeight;
if (weight <= 1e-4)
{
    return BaseEmis;
}

float3 v = normalize(V);
float3 n = normalize(N);
// Two-sided glass: orient normal toward camera so inner/outer grazing reflections never invert
if (dot(n, v) < 0.0) n = -n;

// Contender A P1-3: Perturb reflection normal with windscreen water beads & meniscus ridge!
// Inside freshly swept wiper arc Wet.xy & Wet.z drop near zero -> razor-smooth crystal reflection;
// outside wiper arc & along meniscus ridge, water beads visibly refract & sparkle against overcast sky!
float wetAmt = saturate(Wet.w);
float beadMask = saturate(Wet.z);
float3 nRefl = n;
if (wetAmt > 1e-4 && (dot(Wet.xy, Wet.xy) > 1e-6 || beadMask > 1e-4))
{
    float3 refAxis = (abs(n.z) < 0.92) ? float3(0.0, 0.0, 1.0) : float3(1.0, 0.0, 0.0);
    float3 t1 = normalize(cross(refAxis, n));
    float3 t2 = normalize(cross(n, t1));
    nRefl = normalize(n + (t1 * Wet.x + t2 * Wet.y) * (1.55 * wetAmt));
}
float ndv = saturate(dot(nRefl, v));

// Physical soda-lime automotive glass Schlick Fresnel (IOR ~1.52 -> F0=0.043, lifted slightly for curved clarity)
float fresnel = 0.055 + 0.945 * pow(1.0 - ndv, 4.2);
// Curved windshields & rear windows at 35-65 deg incidence still show clear bright sky reflections
float reflVis = saturate(fresnel * 1.15 + 0.045);

float3 r = reflect(-v, nRefl);
float3 sDir = normalize(SunDir);

// Live atmospheric zenith / horizon / ground reflection dome (100% synced with Noon, Dusk, Morning & Rain)
float3 liveSky = max(SkyDist, float3(0.06, 0.08, 0.11));
float3 tint = max(SkyTint.rgb, float3(0.10, 0.12, 0.15));
float tintLuma = max(dot(tint, float3(0.2126, 0.7152, 0.0722)), 0.08);
float3 tintChroma = tint / tintLuma;

// Upper hemisphere: deep crisp azure zenith -> luminous Rayleigh/Mie horizon glow band
float up = saturate(r.z);
float3 zenithCol = liveSky * lerp(float3(0.42, 0.62, 1.08), tintChroma * 0.78, 0.45);
float3 horizonCol = liveSky * lerp(float3(1.22, 1.24, 1.28), tintChroma * 1.32, 0.55);
float3 upperSky = lerp(horizonCol, zenithCol, pow(up, 0.52));

// Subtle reflected cumulus-band luminosity in upper mid-sky for crisp automotive glass curvature readout
float cloudWave = sin(r.x * 5.2 + r.y * 3.7) * cos(r.y * 4.4 - r.x * 2.9);
float cloudBand = smoothstep(0.10, 0.34, r.z) * (1.0 - smoothstep(0.42, 0.78, r.z)) * smoothstep(0.15, 0.85, cloudWave * 0.5 + 0.5);
upperSky += liveSky * (cloudBand * 0.34);

// Mie solar aureole on sky side when reflecting toward sun (rich golden sheen at Dusk!)
float rDotS = saturate(dot(r, sDir));
float3 sunCol = max(SunIllum, float3(0.0, 0.0, 0.0));
upperSky += sunCol * (pow(rDotS, 14.0) * 0.065);

// Lower hemisphere: dark tarmac & trackside tree-line reflection creating a razor-sharp horizon break!
float3 groundCol = liveSky * float3(0.10, 0.11, 0.125);
float horizonBreak = smoothstep(-0.045, 0.045, r.z);
float3 envRefl = lerp(groundCol, upperSky, horizonBreak);

// Sharp analytical GGX sun-disc specular glint (clamped for zero TSR fireflies)
float3 hVec = normalize(v + sDir);
float ndh = saturate(dot(nRefl, hVec));
float a = 0.036;
float a2 = a * a;
float denom = ndh * ndh * (a2 - 1.0) + 1.0;
float ggxD = a2 / max(3.14159265 * denom * denom, 1e-4);
float sunGlint = min(ggxD * 0.012, 3.2) * smoothstep(-0.02, 0.08, sDir.z);
float3 glintCol = sunCol * sunGlint * 0.16;

// Contender A P1-3: Crisp water-bead top-crescent sky catchlight & wiper meniscus ridge visibility!
// Makes beads outside the swept wiper arc pop unmistakably on transparent glass in close-ups & Onboard!
float beadSlope = length(Wet.xy);
float beadRimGlint = smoothstep(0.05, 0.32, beadSlope) * beadMask * wetAmt;
float3 beadCatchlight = liveSky * (beadRimGlint * 1.45 + beadMask * wetAmt * 0.24);

// Gently damp flat sky reflection slightly in heavy rain while preserving razor-sharp bead catchlights
float wetDamp = lerp(1.0, 0.78, wetAmt);
float3 glassRefl = (envRefl * reflVis * wetDamp + glintCol * saturate(fresnel * 1.4 + 0.08) + beadCatchlight) * (weight * 0.88);
glassRefl = all(isfinite(glassRefl)) ? clamp(glassRefl, 0.0, 5.5) : float3(0.0, 0.0, 0.0);
return BaseEmis + glassRefl;
""",
    )
    _wire(base_emissive_node, node, "BaseEmis")
    _wire(emis_tex_node, node, "EmisTex", "RGB")
    _wire(norm_ws, node, "N")
    _wire(cam_vec, node, "V")
    if isinstance(metallic_node, tuple):
        _wire(metallic_node[0], node, "M", metallic_node[1])
    else:
        _wire(metallic_node, node, "M")
    _wire(use_dual_node, node, "UseDual")
    _wire(mpc_show, node, "Showroom")
    _wire(mpc_sky, node, "SkyTint")
    _wire(sun_dir, node, "SunDir")
    _wire(sun_illum, node, "SunIllum")
    _wire(sky_dist, node, "SkyDist")
    _wire(wet_node, node, "Wet")
    return node
