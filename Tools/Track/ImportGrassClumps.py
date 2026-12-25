"""Import 3D sculpted Nanite grass clumps and create M_GrassTuft material.

Run after BuildGrassClumps.py:
    & 'C:\\Program Files\\Epic Games\\UE_5.9\\Engine\\Binaries\\Win64\\UnrealEditor-Cmd.exe' "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportGrassClumps.py"
"""
from pathlib import Path
import unreal as u

FOLDER = '/Game/Track'
ASSETS = u.EditorAssetLibrary
TOOLS = u.AssetToolsHelpers.get_asset_tools()
EDIT = u.MaterialEditingLibrary
SRC_DIR = Path(__file__).resolve().parents[2] / 'Saved' / 'GrassClumps'


def build_grass_tuft_material():
    path = FOLDER + '/M_GrassTuft'
    mat = ASSETS.load_asset(path) if ASSETS.does_asset_exist(path) else TOOLS.create_asset(
        'M_GrassTuft', FOLDER, u.Material, u.MaterialFactoryNew())
    EDIT.delete_all_material_expressions(mat)
    mat.set_editor_property('two_sided', True)
    mat.set_editor_property('shading_model', u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)

    uv = EDIT.create_material_expression(mat, u.MaterialExpressionTextureCoordinate, -1100, -180)
    pos = EDIT.create_material_expression(mat, u.MaterialExpressionWorldPosition, -1100, 120)
    cam = EDIT.create_material_expression(mat, u.MaterialExpressionCameraPositionWS, -1100, 680)

    def make_custom(x, y, desc, code, out_size):
        node = EDIT.create_material_expression(mat, u.MaterialExpressionCustom, x, y)
        pins = []
        for name in ('BladeUV', 'WorldPos'):
            pin = u.CustomInput()
            pin.set_editor_property('input_name', name)
            pins.append(pin)
        node.set_editor_property('description', desc)
        node.set_editor_property('inputs', pins)
        node.set_editor_property('output_type', getattr(u.CustomMaterialOutputType, f'CMOT_FLOAT{out_size}'))
        node.set_editor_property('code', code)
        assert EDIT.connect_material_expressions(uv, '', node, 'BladeUV')
        assert EDIT.connect_material_expressions(pos, '', node, 'WorldPos')
        return node

    base_color = make_custom(-560, -240, '3D grass blades synchronized with M_Verge mown turf', """
struct GrassHash {
    float H21(float2 p) {
        p = frac(p * float2(127.1, 311.7));
        p += dot(p, p + 34.7);
        return frac(p.x * p.y);
    }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p);
        f = f * f * (3. - 2. * f);
        return lerp(lerp(H21(i), H21(i + float2(1., 0.)), f.x),
                    lerp(H21(i + float2(0., 1.)), H21(i + float2(1., 1.)), f.x), f.y);
    }
    float FBM(float2 p) {
        return 0.55 * VN(p) + 0.30 * VN(p * 2.03 + 13.1) + 0.15 * VN(p * 4.07 + 5.3);
    }
};
GrassHash n;
float2 m = WorldPos.xy * 0.01; // metres
float h = saturate(BladeUV.x);
float pal = saturate(BladeUV.y);

// Synchronized macro meadow tone + parallel 5.5 m Silverstone mowing stripes.
float macro = n.FBM(m * 0.014 + 4.1);
float dry = smoothstep(0.48, 0.80, n.FBM(m * 0.0095 + 21.3));
float clump = n.FBM(m * 0.11 + 7.7);
float stripeWave = sin(dot(m, float2(0.89, 0.456)) * 0.5712); // ~5.5 m band width
float stripe = 1.0 + 0.085 * smoothstep(-0.65, 0.65, stripeWave) - 0.0425;

// Authentic Northamptonshire mown grass palette harmonized with darkened M_Verge & Voronoi parkland turf.
float3 lush = float3(0.056, 0.092, 0.026);
float3 olive = float3(0.082, 0.108, 0.034);
float3 warmTip = float3(0.116, 0.128, 0.045);
float3 straw = float3(0.154, 0.132, 0.066);
float3 clover = float3(0.048, 0.084, 0.024);
float3 floret = float3(0.42, 0.40, 0.34);

float3 blade = lerp(lush, olive, smoothstep(0.20, 0.68, pal));
blade = lerp(blade, warmTip, smoothstep(0.45, 1.0, h) * 0.34);
blade = lerp(blade, clover, (1.0 - smoothstep(0.12, 0.30, pal)) * 0.35);
blade = lerp(blade, straw, smoothstep(0.76, 0.90, pal) * 0.62);
blade = lerp(blade, floret, smoothstep(0.92, 0.97, pal));

// Blend macro meadow dry patches and mown stripes seamlessly with ground M_Verge.
blade *= (0.85 + 0.30 * macro) * (0.90 + 0.20 * clump) * stripe;
blade = lerp(blade, blade * float3(1.18, 1.05, 0.74), dry * 0.44 * (1.0 - step(0.92, pal)));

// Soft sunlit root-to-tip shading (no dark charcoal bases) so blades fuse smoothly into turf.
float rootAO = lerp(0.76, 1.08, pow(h, 0.65));
float3 rootTurf = float3(0.052, 0.078, 0.025) * stripe;
float3 col = lerp(rootTurf, blade * rootAO, smoothstep(0.0, 0.24, h));
return max(col, 0.0);
""", 3)
    assert EDIT.connect_material_property(base_color, '', u.MaterialProperty.MP_BASE_COLOR)

    rough = make_custom(-560, 80, 'Blade height roughness variation', """
float h = saturate(BladeUV.x);
float pal = saturate(BladeUV.y);
return clamp(lerp(0.92, 0.64, h) + smoothstep(0.76, 0.90, pal) * 0.12, 0.56, 0.96);
""", 1)
    assert EDIT.connect_material_property(rough, '', u.MaterialProperty.MP_ROUGHNESS)

    spec = EDIT.create_material_expression(mat, u.MaterialExpressionConstant, -560, 260)
    spec.set_editor_property('r', 0.18)
    assert EDIT.connect_material_property(spec, '', u.MaterialProperty.MP_SPECULAR)

    # Cancel UE's automatic TwoSidedSign flip on backfaces so 50% of grass blades
    # keep their sculpted upward-pointing vertex normals instead of flipping downward
    # into dark/charcoal ground-bounce lighting.
    two_sided_sign = EDIT.create_material_expression(mat, u.MaterialExpressionTwoSidedSign, -1100, 340)
    normal_fix = EDIT.create_material_expression(mat, u.MaterialExpressionCustom, -560, 340)
    sign_pin = u.CustomInput()
    sign_pin.set_editor_property('input_name', 'Sign')
    normal_fix.set_editor_property('description', 'Preserve upright foliage vertex normals on both blade faces')
    normal_fix.set_editor_property('inputs', [sign_pin])
    normal_fix.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT3)
    normal_fix.set_editor_property('code', 'return float3(0.0, 0.0, Sign < 0.0 ? -1.0 : 1.0);')
    assert EDIT.connect_material_expressions(two_sided_sign, '', normal_fix, 'Sign')
    assert EDIT.connect_material_property(normal_fix, '', u.MaterialProperty.MP_NORMAL)

    sss = make_custom(-560, 520, 'Sunlit translucent grass tip glow', """
float h = saturate(BladeUV.x);
return float3(0.11, 0.19, 0.042) * smoothstep(0.20, 0.95, h);
""", 3)
    assert EDIT.connect_material_property(sss, '', u.MaterialProperty.MP_SUBSURFACE_COLOR)

    # P1.3 Seamless Mid-Field Grass Fade: smoothly taper blade height down into the 2K M_Verge turf
    # between 38 m and 86 m from camera so the ISM cull boundary (94-118 m) is 100% invisible!
    pos_no_wpo = EDIT.create_material_expression(mat, u.MaterialExpressionWorldPosition, -1100, 560)
    pos_no_wpo.set_editor_property(
        'world_position_shader_offset',
        u.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS,
    )
    wpo = EDIT.create_material_expression(mat, u.MaterialExpressionCustom, -560, 680)
    wpo_pins = []
    for name in ('BladeUV', 'WorldPos', 'CamPos'):
        pin = u.CustomInput()
        pin.set_editor_property('input_name', name)
        wpo_pins.append(pin)
    wpo.set_editor_property('description', 'Seamless mid-field distance height-taper into 2K M_Verge')
    wpo.set_editor_property('inputs', wpo_pins)
    wpo.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT3)
    wpo.set_editor_property('code', """
float dist = length(WorldPos - CamPos);
float fade = smoothstep(3800.0, 8800.0, dist);
// Smoothly sink blade tips (BladeUV.x in [0..1]) flush into turf before EndCullCm
float sink = fade * saturate(BladeUV.x) * 24.0;
return float3(0.0, 0.0, -sink);
""")
    assert EDIT.connect_material_expressions(uv, '', wpo, 'BladeUV')
    assert EDIT.connect_material_expressions(pos_no_wpo, '', wpo, 'WorldPos')
    assert EDIT.connect_material_expressions(cam, '', wpo, 'CamPos')
    assert EDIT.connect_material_property(wpo, '', u.MaterialProperty.MP_WORLD_POSITION_OFFSET)

    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert ASSETS.save_loaded_asset(mat, False)
    u.log('Created /Game/Track/M_GrassTuft')
    return mat


def import_clumps(mat):
    for name in ('SM_GrassTuftShort', 'SM_GrassTuftVerge', 'SM_CloverWeedPatch'):
        fbx = SRC_DIR / f'{name}.fbx'
        assert fbx.exists(), f'Missing {fbx}'
        opts = u.FbxImportUI()
        opts.import_materials = False
        opts.import_textures = False
        opts.automated_import_should_detect_type = False
        opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
        data = opts.static_mesh_import_data
        data.auto_generate_collision = False
        data.generate_lightmap_u_vs = False
        data.build_nanite = True
        data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
        task = u.AssetImportTask()
        task.filename = str(fbx)
        task.destination_path = FOLDER
        task.destination_name = name
        task.replace_existing = True
        task.automated = True
        task.save = True
        task.options = opts
        TOOLS.import_asset_tasks([task])

        mesh = ASSETS.load_asset(f'{FOLDER}/{name}')
        assert mesh is not None, f'Failed to load {name}'
        mesh.set_material(0, mat)
        settings = mesh.get_editor_property('nanite_settings')
        settings.enabled = True
        settings.fallback_relative_error = 1.2
        mesh.set_editor_property('nanite_settings', settings)
        assert mesh.get_editor_property('nanite_settings').enabled
        box = mesh.get_bounding_box()
        u.log(f'Imported Nanite {name} bounds=({box.min.x:.1f}..{box.max.x:.1f}, {box.min.y:.1f}..{box.max.y:.1f}, {box.min.z:.1f}..{box.max.z:.1f}) cm')
        assert 5.0 < box.max.z < 45.0, f'Unexpected grass height for {name}: {box.max.z}'
        assert ASSETS.save_loaded_asset(mesh, False)


def main():
    import os
    mat = build_grass_tuft_material()
    if os.getenv('GRASS_MATERIAL_ONLY') == '1':
        return
    import_clumps(mat)


if __name__ == '__main__':
    main()
