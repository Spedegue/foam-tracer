#!/usr/bin/env python3
"""Build a ready-to-print Bambu Studio 3MF for both blocks from an existing A1 project.

Usage: python make_bambu_3mf.py <unzipped-template-dir> <out.3mf> [two_part_dir]
Unzip any Bambu Studio .3mf saved for your printer into a folder first; its printer and
filament settings are kept. Body parts use filament slot 1, tops slot 4 (edit BLACK/WHITE)."""
import sys, uuid, zipfile, re, numpy as np, trimesh
from pathlib import Path
x = Path(sys.argv[1]); out = Path(sys.argv[2]); parts = Path(sys.argv[3] if len(sys.argv) > 3 else 'blocks/two_part')
NS = 'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" requiredextensions="p"'
def mesh_xml(oid, stl):
    m = trimesh.load(stl, process=True)
    v = m.vertices - [16, 16, 25]
    s = [f'  <object id="{oid}" p:UUID="{uuid.uuid4()}" type="model">\n   <mesh>\n    <vertices>']
    s += [f'     <vertex x="{a:.6g}" y="{b:.6g}" z="{c:.6g}"/>' for a, b, c in v]
    s.append('    </vertices>\n    <triangles>')
    s += [f'     <triangle v1="{i}" v2="{j}" v3="{k}"/>' for i, j, k in m.faces]
    s.append('    </triangles>\n   </mesh>\n  </object>')
    return '\n'.join(s), len(m.faces)
BLACK, WHITE = 1, 4   # Andy's slots: 1 = Bambu PLA Matte black, 4 = Bambu PLA Matte white
blocks = [(4, 5, 1, 2, 'object_1.model', 100.0), (5, 6, 3, 4, 'object_2.model', 156.0)]
faces = {}
for bid, obj, body, top, fn, X in blocks:
    a, fa = mesh_xml(body, parts / f'ref_block_{bid}_black_body.stl')
    b, fb = mesh_xml(top, parts / f'ref_block_{bid}_white_top.stl')
    faces[obj] = (fa, fb)
    (x / '3D/Objects' / fn).write_text(f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" {NS}>\n <metadata name="BambuStudio:3mfVersion">1</metadata>\n <resources>\n{a}\n{b}\n </resources>\n <build/>\n</model>\n')
# main model
mm = (x / '3D/3dmodel.model').read_text()
res = ' <resources>\n' + ''.join(
    f'  <object id="{obj}" p:UUID="{uuid.uuid4()}" type="model">\n   <components>\n'
    f'    <component p:path="/3D/Objects/{fn}" objectid="{body}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
    f'    <component p:path="/3D/Objects/{fn}" objectid="{top}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
    f'   </components>\n  </object>\n' for bid, obj, body, top, fn, X in blocks) + ' </resources>\n'
build = f' <build p:UUID="{uuid.uuid4()}">\n' + ''.join(
    f'  <item objectid="{obj}" p:UUID="{uuid.uuid4()}" transform="1 0 0 0 1 0 0 0 1 {X} 128 25" printable="1"/>\n' for bid, obj, body, top, fn, X in blocks) + ' </build>\n'
mm = re.sub(r'<metadata name="DesignerUserId">[^<]*</metadata>', '<metadata name="DesignerUserId"></metadata>', mm)
mm = re.sub(r' <resources>.*</resources>\n', res, mm, flags=re.S)
mm = re.sub(r' <build .*</build>\n', build, mm, flags=re.S)
(x / '3D/3dmodel.model').write_text(mm)
(x / '3D/_rels/3dmodel.model.rels').write_text('<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n' + ''.join(
    f' <Relationship Target="/3D/Objects/{fn}" Id="rel-{i+1}" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n' for i, (bid, obj, body, top, fn, X) in enumerate(blocks)) + '</Relationships>\n')
# model settings
def part(pid, name, ext, fc):
    return (f'    <part id="{pid}" subtype="normal_part" uuid="{uuid.uuid4()}">\n'
            f'      <metadata key="name" value="{name}"/>\n      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
            f'      <metadata key="extruder" value="{ext}"/>\n'
            f'      <mesh_stat face_count="{fc}" edges_fixed="0" degenerate_facets="0" facets_removed="0" facets_reversed="0" backwards_edges="0"/>\n    </part>\n')
ms = '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
for bid, obj, body, top, fn, X in blocks:
    fa, fb = faces[obj]
    ms += (f'  <object id="{obj}">\n    <metadata key="name" value="ref_block_{bid}"/>\n    <metadata key="extruder" value="{BLACK}"/>\n'
           f'    <metadata face_count="{fa+fb}"/>\n' + part(body, f'block_{bid}_black_body', BLACK, fa) + part(top, f'block_{bid}_white_top', WHITE, fb) + '  </object>\n')
ms += ('  <plate>\n    <metadata key="plater_id" value="1"/>\n    <metadata key="plater_name" value=""/>\n    <metadata key="locked" value="false"/>\n'
       '    <metadata key="filament_map_mode" value="Auto For Flush"/>\n')
for i, (bid, obj, *_ ) in enumerate(blocks):
    pass
ms += ('    <metadata key="thumbnail_file" value="Metadata/plate_1.png"/>\n    <metadata key="thumbnail_no_light_file" value="Metadata/plate_no_light_1.png"/>\n'
       '    <metadata key="top_file" value="Metadata/top_1.png"/>\n    <metadata key="pick_file" value="Metadata/pick_1.png"/>\n')
for i, (bid, obj, *_ ) in enumerate(blocks):
    ms += f'    <model_instance>\n      <metadata key="object_id" value="{obj}"/>\n      <metadata key="instance_id" value="0"/>\n      <metadata key="identify_id" value="{100+i}"/>\n    </model_instance>\n'
ms += '  </plate>\n  <assemble>\n' + ''.join(f'   <assemble_item object_id="{obj}" instance_id="0" transform="1 0 0 0 1 0 0 0 1 {X} 128 25" offset="0 0 0" />\n' for bid, obj, body, top, fn, X in blocks) + '  </assemble>\n</config>\n'
(x / 'Metadata/model_settings.config').write_text(ms)
# drop stale thumbnails (Bambu regenerates them)
(x / 'Metadata/cut_information.xml').write_text('<?xml version="1.0" encoding="utf-8"?>\n<objects>\n' + ''.join(
    f' <object id="{i+1}">\n  <cut_id id="0" check_sum="1" connectors_cnt="0"/>\n </object>\n' for i in range(len(blocks))) + '</objects>\n')
with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as z:
    for name in ['[Content_Types].xml', '_rels/.rels'] + sorted(str(p.relative_to(x)) for p in x.rglob('*') if p.is_file() and str(p.relative_to(x)) not in ('[Content_Types].xml', '_rels/.rels')):
        z.write(x / name, name)
print('ok', out)
