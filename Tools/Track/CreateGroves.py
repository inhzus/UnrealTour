"""Run with UnrealEditor-Cmd -run=pythonscript -script=<absolute path to this file>.
Generate the original layered pine and maple cards used by CircuitLandscape.cpp.
Only uses the standard library and editor Python support.
"""
from math import cos, sin, sqrt
from pathlib import Path
from random import Random
import struct
import zlib
import unreal as u

rng = Random(4265)
rand = rng.uniform
size = 1024
rows = [bytearray(8 * size) for _ in range(2 * size)]


def dab(x, y, radius, rgb):
    # Leave a clear gutter between sprites down the mip chain.
    x, y, radius = round(x), round(y), max(1, round(radius))
    if not (14 + radius < x < 1010 - radius and 14 + radius < y < 1010 - radius):
        return
    pixel = bytes((*[min(255, int(channel)) for channel in rgb], 255))
    for j in range(-radius, radius + 1):
        dx = int(sqrt(radius * radius - j * j))
        rows[y0 + y + j][(x0 + x - dx) * 4:(x0 + x + dx + 1) * 4] = pixel * (2 * dx + 1)


def stroke(x, y, a, b, r):
    count = 1 + int(max(abs(a - x), abs(b - y)) / max(1, r * .8))
    for i in range(count + 1):
        t = i / count
        dab(x + t * (a - x), y + t * (b - y), r * (1 - .54*t), (65, 51, 38))


def leaves(x, y, scale, tint, light):
    # A shaded centre and sunlit outer sprays. Retain holes between sprays.
    for i in range(28):
        phase = rand(-3.14, 3.14)
        distance = rand(.15, 1.6)
        offset = sin(phase) * distance
        brightness = light * rand(.73, 1.22) * (1 - offset * .25)
        dab(x + distance * cos(phase) * scale, y + offset * scale * .78,
            scale * rand(.18, .65), tuple(c * brightness for c in tint))


def fork(x, y, length, angle, rank):
    a, b = x + sin(angle) * length, y - cos(angle) * length
    stroke(x, y, a, b, length * .036)
    if rank == 0:
        leaves(a, b, rand(11, 24), color, rand(.68, 1.17) * (1.28 - .00067*b))
        return
    for direction in (-1, 1, 0):
        t = 1 if direction == 0 else rand(.39, .92)
        fork(x + (a-x) * t, y + (b-y) * t, length * rand(.48, .75),
             angle * .78 + direction * rand(.4, 1.2) + rand(-.22, .22), rank-1)


def maple():
    stroke(512, 990, 512, 540, 17)
    for i in range(11):
        y = rand(566, 758)
        angle = rand(.56, 1.22) * (1 if i % 2 else -1)
        fork(512, y, rand(140, 201), angle, 4)
    for angle in (-.36, .05, .36):
        fork(512, 618, rand(176, 224), angle, 4)


def pine(style):
    stroke(512, 990, 512, 88, 17)
    for i in range(70):
        t = i / 70
        y = 879 - 805*t
        width = 362 * rand(.41, 1.20) * (1 - t) ** (.65 + style*.24)
        direction = 1 if i % 2 else -1
        fall = rand(.09, .45) - t*.35
        x = 512 + width * direction
        stroke(512, y, x, y + width * fall, 4)
        value = rand(.66, 1.05) * (.72 + t*.48)
        for j in range(int(width / 10) + 3):
            d = rand(0, width)
            for k in range(3):
                leaves(512 + direction*d, y + d*fall + rand(-32, 31), rand(8, 19),
                       color, value * (.82 + d*.00135))


for index, color in enumerate(((64, 93, 57), (53, 84, 62), (95, 117, 52), (78, 107, 47))):
    x0, y0 = index % 2 * size, index // 2 * size
    if index < 2:
        pine(index)
    else:
        maple()


def chunk(name, data):
    return struct.pack('>I', len(data)) + name + data + struct.pack('>I', zlib.crc32(name + data))


path = Path(u.Paths.convert_relative_path_to_full(u.Paths.project_saved_dir())) / 'T_Grove.png'
header = struct.pack('>IIBBBBB', 2*size, 2*size, 8, 6, 0, 0, 0)
path.write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header) +
                 chunk(b'IDAT', zlib.compress(b''.join(b'\x00' + row for row in rows))) +
                 chunk(b'IEND', b''))

tools = u.AssetToolsHelpers.get_asset_tools()
task = u.AssetImportTask()
for key, value in dict(automated=True, replace_existing=True, save=True,
                       filename=str(path), destination_path='/Game/Track').items():
    task.set_editor_property(key, value)
tools.import_asset_tasks([task])
editor = u.EditorAssetLibrary
atlas = editor.load_asset('/Game/Track/T_Grove')
assert atlas
name = '/Game/Track/M_Grove'
mat = editor.load_asset(name) if editor.does_asset_exist(name) else tools.create_asset(
    'M_Grove', '/Game/Track', u.Material, u.MaterialFactoryNew())
lib = u.MaterialEditingLibrary
lib.delete_all_material_expressions(mat)
mat.set_editor_property('two_sided', True)
tex = lib.create_material_expression(mat, u.MaterialExpressionTextureSample, -720, 60)
tex.set_editor_property('texture', atlas)
tint = lib.create_material_expression(mat, u.MaterialExpressionVertexColor, -720, -200)
color = lib.create_material_expression(mat, u.MaterialExpressionMultiply, -380, -150)
assert lib.connect_material_expressions(tint, '', color, 'A')
assert lib.connect_material_expressions(tex, 'RGB', color, 'B')
assert lib.connect_material_property(color, '', u.MaterialProperty.MP_BASE_COLOR)
assert lib.connect_material_property(tex, 'A', u.MaterialProperty.MP_OPACITY_MASK)
rough = lib.create_material_expression(mat, u.MaterialExpressionConstant, -280, 90)
rough.set_editor_property('r', .86)
assert lib.connect_material_property(rough, '', u.MaterialProperty.MP_ROUGHNESS)
# UE caches whether a masked material can be drawn opaque during PostEditChange.
# Apply the blend settings only once the alpha pin is actually connected.
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_MASKED)
mat.set_editor_property('opacity_mask_clip_value', .36)
assert editor.save_loaded_asset(mat, False)
u.log('Created T_Grove and M_Grove')
