"""Import Wave 1 dense 3D opaque Nanite grass clumps, rebuild static zero-shimmer M_GrassTuft,
and author 3 circuit biome Material Instances:
  - /Game/Track/MI_GrassTuft_Silverstone
  - /Game/Track/MI_GrassTuft_Spa
  - /Game/Track/MI_GrassTuft_Suzuka

Run after BuildGrassClumps.py:
    & 'C:\\Program Files\\Epic Games\\UE_5.9\\Engine\\Binaries\\Win64\\UnrealEditor-Cmd.exe' "$PWD/UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportGrassClumps.py"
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

    uv = EDIT.create_material_expression(mat, u.MaterialExpressionTextureCoordinate, -1240, -260)
    vcol = EDIT.create_material_expression(mat, u.MaterialExpressionVertexColor, -1240, -80)
    pos = EDIT.create_material_expression(mat, u.MaterialExpressionWorldPosition, -1240, 100)
    cam = EDIT.create_material_expression(mat, u.MaterialExpressionCameraPositionWS, -1240, 680)

    # Biome parameters for per-circuit Material Instances (Silverstone / Spa / Suzuka)
    p_lush = EDIT.create_material_expression(mat, u.MaterialExpressionVectorParameter, -1240, -680)
    p_lush.set_editor_property('parameter_name', 'LushColor')
    p_lush.set_editor_property('default_value', u.LinearColor(0.048, 0.074, 0.025, 1.0))

    p_olive = EDIT.create_material_expression(mat, u.MaterialExpressionVectorParameter, -1240, -540)
    p_olive.set_editor_property('parameter_name', 'OliveColor')
    p_olive.set_editor_property('default_value', u.LinearColor(0.074, 0.096, 0.035, 1.0))

    p_dry = EDIT.create_material_expression(mat, u.MaterialExpressionVectorParameter, -1240, -400)
    p_dry.set_editor_property('parameter_name', 'DryColor')
    p_dry.set_editor_property('default_value', u.LinearColor(0.138, 0.118, 0.054, 1.0))

    p_root = EDIT.create_material_expression(mat, u.MaterialExpressionVectorParameter, -980, -680)
    p_root.set_editor_property('parameter_name', 'RootColor')
    p_root.set_editor_property('default_value', u.LinearColor(0.032, 0.036, 0.016, 1.0))

    p_stripe = EDIT.create_material_expression(mat, u.MaterialExpressionVectorParameter, -980, -520)
    p_stripe.set_editor_property('parameter_name', 'StripeParams')
    # R,G = stripe unit direction XY; B = spatial frequency; A = albedo stripe amplitude
    p_stripe.set_editor_property('default_value', u.LinearColor(0.89, 0.456, 0.5712, 0.14))
    p_stripe4 = EDIT.create_material_expression(mat, u.MaterialExpressionAppendVector, -760, -520)
    assert EDIT.connect_material_expressions(p_stripe, '', p_stripe4, 'A')
    assert EDIT.connect_material_expressions(p_stripe, 'A', p_stripe4, 'B')

    p_dry_bias = EDIT.create_material_expression(mat, u.MaterialExpressionScalarParameter, -980, -360)
    p_dry_bias.set_editor_property('parameter_name', 'DryBias')
    p_dry_bias.set_editor_property('default_value', 0.34)

    p_sss_col = EDIT.create_material_expression(mat, u.MaterialExpressionVectorParameter, -980, 440)
    p_sss_col.set_editor_property('parameter_name', 'SSSColor')
    p_sss_col.set_editor_property('default_value', u.LinearColor(0.095, 0.135, 0.036, 1.0))

    def make_custom(x, y, desc, code, out_size, sources):
        node = EDIT.create_material_expression(mat, u.MaterialExpressionCustom, x, y)
        pins = []
        for name in sources:
            pin = u.CustomInput()
            pin.set_editor_property('input_name', name)
            pins.append(pin)
        node.set_editor_property('description', desc)
        node.set_editor_property('inputs', pins)
        node.set_editor_property('output_type', getattr(u.CustomMaterialOutputType, f'CMOT_FLOAT{out_size}'))
        node.set_editor_property('code', code)
        for name, src in sources.items():
            expr, ch = src if isinstance(src, tuple) else (src, '')
            assert EDIT.connect_material_expressions(expr, ch, node, name)
        return node

    base_color = make_custom(
        -460, -280, 'Wave 1 parameterized biome 3D grass blades with strong root-to-tip AO (0.36->1.06)',
        """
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
float vcAO = saturate(VCol.r);
float kind = saturate(VCol.b); // 0=blade, 0.5=broad clover/dock leaf, 1.0=seed stalk

// World-space macro meadow variation & biome mowing stripes matching M_Verge/M_SpaTerrain/M_SuzukaTerrain
float macro = n.FBM(m * 0.022 + 4.1);
float dryPatch = smoothstep(0.42, 0.82, n.FBM(m * 0.011 + 21.3));
float clump = n.VN(m * 0.14 + 13.7);
float stripeWave = sin(dot(m, StripeParams.xy) * StripeParams.z);
float stripe = 1.0 + (smoothstep(-0.62, 0.62, stripeWave) - 0.5) * StripeParams.w;

float3 blade = lerp(LushCol, OliveCol, smoothstep(0.18, 0.68, pal));
float3 warmTip = lerp(OliveCol, DryCol, 0.42) * 1.12;
blade = lerp(blade, warmTip, smoothstep(0.45, 1.0, h) * 0.36);

// Broad dock/clover leaves sit slightly deeper green; seed stalks lean golden-ochre
float isBroad = 1.0 - smoothstep(0.15, 0.35, abs(kind - 0.5));
float isStalk = smoothstep(0.75, 0.95, kind);
blade = lerp(blade, LushCol * float3(0.86, 1.04, 0.88), isBroad * 0.45);
blade = lerp(blade, DryCol * 1.06, saturate(smoothstep(0.72, 0.92, pal) * 0.72 + isStalk * 0.85));

// Macro dry-stress & meadow luminance modulation
blade *= lerp(0.78, 1.20, macro) * lerp(0.88, 1.12, clump) * stripe;
blade = lerp(blade, blade * float3(1.24, 1.06, 0.76), dryPatch * DryBias * (1.0 - isStalk));

// Wave 1 strong root-to-tip contact AO (0.36 -> 1.06) grounding tufts cleanly onto terrain with 0 shadow cost!
// Avoid double-squaring vcAO so backlit blades stay rich living olive-green instead of dark grey.
float rootAO = lerp(0.36, 1.06, pow(h, 0.55));
float combinedAO = rootAO * lerp(0.92, 1.04, vcAO);
float3 col = lerp(RootCol * stripe, blade * combinedAO, smoothstep(0.0, 0.24, h));
return max(col, 0.0);
""",
        3,
        {
            'BladeUV': uv,
            'VCol': (vcol, 'RGB'),
            'WorldPos': pos,
            'LushCol': (p_lush, 'RGB'),
            'OliveCol': (p_olive, 'RGB'),
            'DryCol': (p_dry, 'RGB'),
            'RootCol': (p_root, 'RGB'),
            'StripeParams': p_stripe4,
            'DryBias': p_dry_bias,
        },
    )
    assert EDIT.connect_material_property(base_color, '', u.MaterialProperty.MP_BASE_COLOR)

    rough = make_custom(
        -460, 80, 'Wave 1 matte fibrous grass roughness (0.85-0.95)',
        """
float h = saturate(BladeUV.x);
float pal = saturate(BladeUV.y);
return clamp(lerp(0.95, 0.85, h) + smoothstep(0.72, 0.92, pal) * 0.04, 0.85, 0.95);
""",
        1,
        {'BladeUV': uv},
    )
    assert EDIT.connect_material_property(rough, '', u.MaterialProperty.MP_ROUGHNESS)

    spec = EDIT.create_material_expression(mat, u.MaterialExpressionConstant, -460, 240)
    spec.set_editor_property('r', 0.045)
    assert EDIT.connect_material_property(spec, '', u.MaterialProperty.MP_SPECULAR)

    # Preserve sculpted radial-blended upward normals on both sides of each blade
    two_sided_sign = EDIT.create_material_expression(mat, u.MaterialExpressionTwoSidedSign, -1240, 340)
    normal_fix = make_custom(
        -460, 340, 'Preserve radial-blended foliage vertex normals on both blade faces',
        'return float3(0.0, 0.0, Sign < 0.0 ? -1.0 : 1.0);',
        3,
        {'Sign': two_sided_sign},
    )
    assert EDIT.connect_material_property(normal_fix, '', u.MaterialProperty.MP_NORMAL)

    sss = make_custom(
        -460, 480, 'Subtle backlit grass tip translucency',
        """
float h = saturate(BladeUV.x);
return SSSCol * smoothstep(0.28, 0.96, h);
""",
        3,
        {'BladeUV': uv, 'SSSCol': (p_sss_col, 'RGB')},
    )
    assert EDIT.connect_material_property(sss, '', u.MaterialProperty.MP_SUBSURFACE_COLOR)

    # Wave 1 ZERO-WIND static WPO: smooth distance ground-sink fade from 45 m to 78 m
    # so ISM cull at 82-95 m is completely invisible AND TSR stability stays rock-solid (<= 1.40)!
    pos_no_wpo = EDIT.create_material_expression(mat, u.MaterialExpressionWorldPosition, -1240, 560)
    pos_no_wpo.set_editor_property(
        'world_position_shader_offset',
        u.WorldPositionIncludedOffsets.WPT_EXCLUDE_ALL_SHADER_OFFSETS,
    )
    wpo = make_custom(
        -460, 680, 'Static zero-wind WPO ground-sink fade (45-78 m)',
        """
float dist = length(WorldPos - CamPos);
float fade = smoothstep(4500.0, 7800.0, dist);
// Strictly static (zero time/wind oscillation) -> zero TSR shimmer; smoothly sink blades flush into turf before 82-95 m cull
float sink = fade * saturate(BladeUV.x) * 28.0;
return float3(0.0, 0.0, -sink);
""",
        3,
        {'BladeUV': uv, 'WorldPos': pos_no_wpo, 'CamPos': cam},
    )
    assert EDIT.connect_material_property(wpo, '', u.MaterialProperty.MP_WORLD_POSITION_OFFSET)

    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert ASSETS.save_loaded_asset(mat, False)
    u.log('Created /Game/Track/M_GrassTuft (Wave 1 static zero-shimmer, 45-78 m sink)')
    return mat


def create_biome_mi(parent_mat, name, lush, olive, dry, root, stripe_params, dry_bias, sss_col):
    path = f'{FOLDER}/{name}'
    mi = ASSETS.load_asset(path) if ASSETS.does_asset_exist(path) else TOOLS.create_asset(
        name, FOLDER, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    assert mi is not None, f'Failed to create {path}'
    EDIT.set_material_instance_parent(mi, parent_mat)
    EDIT.set_material_instance_vector_parameter_value(mi, 'LushColor', u.LinearColor(*lush))
    EDIT.set_material_instance_vector_parameter_value(mi, 'OliveColor', u.LinearColor(*olive))
    EDIT.set_material_instance_vector_parameter_value(mi, 'DryColor', u.LinearColor(*dry))
    EDIT.set_material_instance_vector_parameter_value(mi, 'RootColor', u.LinearColor(*root))
    EDIT.set_material_instance_vector_parameter_value(mi, 'StripeParams', u.LinearColor(*stripe_params))
    EDIT.set_material_instance_scalar_parameter_value(mi, 'DryBias', float(dry_bias))
    EDIT.set_material_instance_vector_parameter_value(mi, 'SSSColor', u.LinearColor(*sss_col))
    EDIT.update_material_instance(mi)
    assert ASSETS.save_loaded_asset(mi, False)
    u.log(f'Created {path}')
    return mi


def import_clumps(default_mat):
    for name in ('SM_GrassSwardDense', 'SM_VergeTussockWild', 'SM_WeedCloverCluster'):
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
        data.vertex_color_import_option = u.VertexColorImportOption.REPLACE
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
        mesh.set_material(0, default_mat)
        settings = mesh.get_editor_property('nanite_settings')
        settings.enabled = True
        settings.fallback_relative_error = 1.0
        mesh.set_editor_property('nanite_settings', settings)
        assert mesh.get_editor_property('nanite_settings').enabled
        box = mesh.get_bounding_box()
        u.log(
            f'Imported Nanite {name} bounds='
            f'({box.min.x:.1f}..{box.max.x:.1f}, {box.min.y:.1f}..{box.max.y:.1f}, {box.min.z:.1f}..{box.max.z:.1f}) cm'
        )
        assert 5.0 < box.max.z < 35.0, f'Unexpected grass height for {name}: {box.max.z}'
        assert ASSETS.save_loaded_asset(mesh, False)


def main():
    import os
    mat = build_grass_tuft_material()
    mi_silverstone = create_biome_mi(
        mat, 'MI_GrassTuft_Silverstone',
        lush=(0.058, 0.092, 0.028, 1.0),
        olive=(0.086, 0.116, 0.038, 1.0),
        dry=(0.148, 0.126, 0.056, 1.0),
        root=(0.038, 0.048, 0.018, 1.0),
        stripe_params=(0.89, 0.456, 0.5712, 0.15),
        dry_bias=0.32,
        sss_col=(0.145, 0.215, 0.048, 1.0),
    )
    create_biome_mi(
        mat, 'MI_GrassTuft_Spa',
        lush=(0.040, 0.068, 0.023, 1.0),
        olive=(0.064, 0.092, 0.032, 1.0),
        dry=(0.104, 0.078, 0.036, 1.0),
        root=(0.026, 0.034, 0.015, 1.0),
        stripe_params=(0.84, 0.54, 0.56, 0.12),
        dry_bias=0.22,
        sss_col=(0.105, 0.168, 0.040, 1.0),
    )
    create_biome_mi(
        mat, 'MI_GrassTuft_Suzuka',
        lush=(0.068, 0.092, 0.032, 1.0),
        olive=(0.096, 0.108, 0.040, 1.0),
        dry=(0.172, 0.132, 0.048, 1.0),
        root=(0.052, 0.044, 0.021, 1.0),
        stripe_params=(0.78, 0.62, 0.54, 0.12),
        dry_bias=0.52,
        sss_col=(0.165, 0.180, 0.048, 1.0),
    )
    if os.getenv('GRASS_MATERIAL_ONLY') == '1':
        return
    import_clumps(mi_silverstone)


if __name__ == '__main__':
    main()
