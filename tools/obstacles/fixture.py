"""Generate only simulation inputs. Never write a map or a bypass."""
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

MATRIX = json.loads(Path(__file__).with_name('matrix.json').read_text())


def case(name):
    if name == 'polo_privado':
        with open(os.environ['SALUS_POLO_LOCAL']) as stream:
            local = json.load(stream)
        return dict(case('polo'), id=name, boxes=local['boxes'], route=local['route'],
                    source='Recorte local de 116 celdas de Polo. Aproximación de entrada')
    c = dict({k: v for k, v in MATRIX.items() if k != 'cases'},
             **MATRIX['cases'][name], id=name)
    if c.get('reentry'):
        from reentry import geometry
        c.update(geometry())
        if 'limit_s' in MATRIX['cases'][name]:
            c['limit_s'] = MATRIX['cases'][name]['limit_s']
    return c


def model(name, box):
    x, y, length, width = box
    shape = f'<geometry><box><size>{length} {width} 2</size></box></geometry>'
    return (f"<model name='{name}'><static>true</static><pose>{x} {y} 1 0 0 0</pose>"
            f"<link name='body'><collision name='solid'>{shape}</collision>"
            f"<visual name='visible'>{shape}</visual></link></model>")


def prepare(c, out):
    tree = ET.parse('src/salus_simulation/worlds/empty.world')
    world = tree.find('world')
    world.find('physics/real_time_factor').text = str(c['rtf'])
    for m in world.findall('model'):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for i, box in enumerate(c['edges'] + ([] if c.get('trigger') == 'x12' else c['boxes'])):
        world.append(ET.fromstring(model(f'box{i}', box)))
    # Use the existing simulation datum, not field coordinates.
    lat, lon = [float(world.findtext('.//' + k + '_deg')) for k in ('latitude', 'longitude')]
    a = math.radians(lat)
    f = 1 - .00669437999 * math.sin(a)**2
    east = math.pi / 180 * 6378137 * math.cos(a) / math.sqrt(f)
    north = math.pi / 180 * 6335439.327 / f**1.5
    pts = [dict(x=lat+y/north, y=lon+x/east) for x, y in c['route']]
    tree.write(out/'replay.world', encoding='utf-8', xml_declaration=True)
    (out/'launch.txt').write_text(
        'world:=/polo/replay.world\nspawn_x:=0\nspawn_y:=0\nspawn_yaw:=0\n'
        f'datum_lat:={lat}\ndatum_lon:={lon}\ndatum_yaw_deg:=0.0\n'
        f"sim_sensor_seed:={c['seed']}\nweb_waypoints_file:=/polo/waypoints_private.yaml\n")
    (out/'waypoints_private.yaml').write_text('waypoints: []\n')
    (out/'patrol_mission_private.json').write_text(json.dumps(
        {'PatrullaSencillaPolo': {'waypoints': pts}}))
    (out/'case.json').write_text(json.dumps(c, indent=2))


if __name__ == '__main__':
    if len(sys.argv) == 1:
        print(*MATRIX['cases'])
    else:
        spec = case(sys.argv[1])
        factor = os.environ.get('SALUS_TEST_RTF', str(spec['rtf']))
        if factor not in ('1', '2'):
            raise ValueError('SALUS_TEST_RTF debe ser 1 o 2')
        spec['rtf'] = int(factor)
        prepare(spec, Path(sys.argv[2]))
