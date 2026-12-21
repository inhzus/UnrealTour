"""Run after BuildRoadside.py and BuildSchist.py. Set -SchistOnly for rocks only."""
from pathlib import Path
import unreal as u


folder = '/Game/Track'
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
if '-SchistOnly' not in u.SystemLibrary.get_command_line():
    path = folder+'/M_Roadside'
    mat = assets.load_asset(path) if assets.does_asset_exist(path) else tools.create_asset(
        'M_Roadside',folder,u.Material,u.MaterialFactoryNew())
    edit.delete_all_material_expressions(mat)
    uv = edit.create_material_expression(mat,u.MaterialExpressionTextureCoordinate,-830,0)
    node = edit.create_material_expression(mat,u.MaterialExpressionCustom,-460,0)
    pins = []
    for key in ('Data','Position'):
        pin = u.CustomInput()
        pin.set_editor_property('input_name',key)
        pins.append(pin)
    node.set_editor_property('inputs',pins)
    node.set_editor_property('output_type',u.CustomMaterialOutputType.CMOT_FLOAT3)
    node.set_editor_property('code', """
    float3 color = Data.y < .2 ? float3(.116,.067,.029) :
                   Data.y < .46 ? float3(.032,.106,.046) :
                   Data.y < .72 ? float3(.067,.151,.034) : float3(.112,.205,.052);
    // Stationary speckling breaks up the solid leaf sprays. Filter each
    // frequency separately as the pixel footprint grows.
    float3 p = Position*.096;
    float2 q = float2(p.x+.7*p.z,p.y-.57*p.z);
    float fine = frac(52.982*frac(dot(floor(q*2.7),float2(.06711,.00584))));
    float coarse = frac(52.982*frac(dot(floor(q),float2(.06711,.00584))));
    float size = length(fwidth(q));
    return color*Data.x*(1.+(coarse-.5)*.9*(1.-smoothstep(.45,1.4,size))
                           +(fine-.5)*.7*(1.-smoothstep(.12,.65,size)));
    """)
    assert edit.connect_material_expressions(uv,'',node,'Data')
    position = edit.create_material_expression(mat,u.MaterialExpressionWorldPosition,-830,170)
    assert edit.connect_material_expressions(position,'',node,'Position')
    assert edit.connect_material_property(node,'',u.MaterialProperty.MP_BASE_COLOR)
    for prop,value in ((u.MaterialProperty.MP_ROUGHNESS,.86),(u.MaterialProperty.MP_SPECULAR,.22)):
        scalar = edit.create_material_expression(mat,u.MaterialExpressionConstant,-460,300)
        scalar.set_editor_property('r',value)
        assert edit.connect_material_property(scalar,'',prop)
    edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat,False)
    plants = ('SM_AlpineFir','SM_ValleyMaple','SM_VergeShrub')
else:
    plants = ()

root = Path(__file__).resolve().parents[2]/'Saved'
for name in plants + ('SM_SchistLedge','SM_SchistFold'):
    stone = name.startswith('SM_Schist')
    source = root/('Schist' if stone else 'Roadside')
    opts = u.FbxImportUI()
    opts.import_materials = opts.import_textures = False
    opts.automated_import_should_detect_type = False
    opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    data = opts.static_mesh_import_data
    data.auto_generate_collision = data.generate_lightmap_u_vs = False
    data.build_nanite = True
    data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
    task = u.AssetImportTask()
    task.filename = str(source/(name+'.fbx'))
    task.destination_path = folder
    task.destination_name = name
    task.replace_existing = task.automated = task.save = True
    task.options = opts
    tools.import_asset_tasks([task])
    mesh = assets.load_asset(folder+'/'+name)
    mesh.set_material(0,assets.load_asset(folder+'/M_Schist') if stone else mat)
    settings = mesh.get_editor_property('nanite_settings')
    settings.enabled = True
    settings.fallback_relative_error = 1.8
    mesh.set_editor_property('nanite_settings',settings)
    assert mesh.get_editor_property('nanite_settings').enabled
    if stone:
        assert 300 < mesh.get_bounding_box().max.x < 600
    else:
        assert 750 < mesh.get_bounding_box().max.z < 1200
    assert assets.save_loaded_asset(mesh,False)
    u.log(f'Roadside Nanite {name} height={mesh.get_bounding_box().max.z}')
