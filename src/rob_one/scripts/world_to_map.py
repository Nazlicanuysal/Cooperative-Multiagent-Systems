#!/usr/bin/env python3
"""
Gazebo SDF dünyasındaki çarpışma geometrisinden Nav2 haritası (pgm + yaml) üretir.

deneme.world'deki 'custom_arena' modelinin kutu/silindir collision'ları (yaw
destekli) 0.05 m çözünürlükte rasterize edilir. SLAM'e gerek kalmadan
tekrarlanabilir, gerçek dünyayla birebir (ground-truth) bir harita verir.

Kullanım:
  python3 world_to_map.py <world.sdf> <çıktı_öneki> [model_adı]
  ör. python3 world_to_map.py worlds/deneme.world maps/deneme_world
"""

import math
import os
import sys
import xml.etree.ElementTree as ET

RES, XMIN, YMIN, SIZE = 0.05, -10.5, -10.5, 21.0


def read_shapes(world, model_name):
    shapes = []
    root = ET.parse(world).getroot()
    for model in root.iter('model'):
        if model.get('name') != model_name:
            continue
        mp = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        for col in model.iter('collision'):
            p = [float(v) for v in (col.findtext('pose') or '0 0 0 0 0 0').split()]
            g = col.find('geometry')
            x, y, yaw = mp[0] + p[0], mp[1] + p[1], mp[5] + p[5]
            if g.find('box') is not None:
                sx, sy, _ = [float(v) for v in g.find('box').findtext('size').split()]
                shapes.append(('box', x, y, yaw, sx, sy))
            elif g.find('cylinder') is not None:
                r = float(g.find('cylinder').findtext('radius'))
                shapes.append(('cyl', x, y, 0.0, r, 0.0))
    return shapes


def occupied(shapes, xc, yc):
    for kind, x, y, yaw, a, b in shapes:
        dx, dy = xc - x, yc - y
        if kind == 'cyl':
            if math.hypot(dx, dy) <= a:
                return True
        else:
            lx = math.cos(yaw) * dx + math.sin(yaw) * dy
            ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
            if abs(lx) <= a / 2 + 1e-9 and abs(ly) <= b / 2 + 1e-9:
                return True
    return False


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    world, prefix = sys.argv[1], sys.argv[2]
    model = sys.argv[3] if len(sys.argv) > 3 else 'custom_arena'
    shapes = read_shapes(world, model)
    n = int(round(SIZE / RES))
    img = bytearray([254]) * (n * n)          # 254 = boş, 0 = dolu
    for r in range(n):
        yc = YMIN + (n - 1 - r + 0.5) * RES   # pgm satır 0 = en büyük y
        for c in range(n):
            if occupied(shapes, XMIN + (c + 0.5) * RES, yc):
                img[r * n + c] = 0
    with open(prefix + '.pgm', 'wb') as f:
        f.write(f'P5\n{n} {n}\n255\n'.encode() + bytes(img))
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'# {os.path.basename(world)} çarpışma geometrisinden üretildi '
                f'(scripts/world_to_map.py)\n'
                f'image: {os.path.basename(prefix)}.pgm\nmode: trinary\nresolution: {RES}\n'
                f'origin: [{XMIN}, {YMIN}, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                f'free_thresh: 0.25\n')
    print(f'{len(shapes)} şekil, {img.count(0)} dolu hücre -> {prefix}.pgm/.yaml')


if __name__ == '__main__':
    main()
