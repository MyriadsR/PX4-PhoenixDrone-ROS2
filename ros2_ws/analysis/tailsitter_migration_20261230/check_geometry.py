"""Probe actual Gazebo contacts. All sensors and cameras exist only in a temporary world."""
from collections import defaultdict
from copy import deepcopy
from pathlib import Path
import json
import math
import os
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node
from PIL import Image as RGB

HERE = Path(__file__).resolve().parent
MODEL = HERE.parents[2] / 'Tools/simulation/gz/models/phoenixdrone_alpha'
os.environ['GZ_PARTITION'] = 'phoenix_contact_' + str(os.getpid())
os.environ['GZ_IP'] = '127.0.0.1'
gz = Node()
scene = ET.parse(MODEL / 'worlds/stars_ts.sdf')
scene.getroot().set('version', '1.10')
world = scene.find('world')
# Space the test articles well outside the camera frustum. No PX4 or controller.
poses = {'upright': (0, 0, .001, 0, 0, 0),
         'right_tip': (0, 5, .4, math.pi/2, 0, 0),
         'left_tip': (0, 8, .4, -math.pi/2, 0, 0),
         'nose': (0, 11, .46, 0, math.pi, 0)}
hits = {k: defaultdict(list) for k in poses}
frames = []
samples = []
def contact(m, key, part):
    for point in m.contact:
        if any('ground_plane' in c.name for c in (point.collision1, point.collision2)):
            hits[key][part].append(m.header.stamp.sec + 1e-9*m.header.stamp.nsec)

def dynamic(m):
    for p in m.pose:
        if p.name == 'upright':
            q = p.orientation
            samples.append((m.header.stamp.sec + 1e-9*m.header.stamp.nsec,
                            p.position.z, math.degrees(2*math.asin(min(1., math.hypot(q.x, q.y))))))
gz.subscribe(Pose_V, '/world/stars_ts/dynamic_pose/info', dynamic)
for key, pose in poses.items():
    model = ET.parse(MODEL / 'model.tailsitter.sdf').find('model')
    model.set('name', key)
    ET.SubElement(model, 'pose').text = ' '.join(map(str, pose))
    for link in model.findall('link'):
        for shape in link.findall('collision'):
            part = shape.get('name')
            topic = f"/world/stars_ts/model/{key}/link/{link.get('name')}/sensor/touch_{part}/contact"
            sensor = ET.SubElement(link, 'sensor', name='touch_'+part, type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            ET.SubElement(sensor, 'update_rate').text = '500'
            ET.SubElement(ET.SubElement(sensor,'contact'), 'collision').text = part
            gz.subscribe(Contacts, topic, lambda m,k=key,p=part: contact(m,k,p))
    world.append(model)

def camera(m):
    if m.width == 1500 and len(m.data) == m.width*m.height*3:
        frames[:] = [(m.width, m.height, m.data)]
gz.subscribe(Image, '/check/image', camera)
cam = ET.SubElement(world,'model',name='inspection_camera')
ET.SubElement(cam,'static').text = 'true'
x,y,z = -1.00,-.51,.74
yaw = math.atan2(-y,-x)
pitch = math.atan2(z-.219, math.hypot(x,y))
ET.SubElement(cam, 'pose').text = f'{x} {y} {z} 0 {pitch} {yaw}'
link = ET.SubElement(cam, 'link',name='camera_link')
link.append(ET.fromstring("""
<sensor name="camera" type="camera">
 <topic>/check/image</topic><update_rate>4</update_rate><always_on>1</always_on>
 <camera>
   <horizontal_fov>0.84</horizontal_fov>
   <image><width>1500</width><height>1050</height><format>R8G8B8</format></image>
   <clip><near>0.03</near><far>100</far></clip>
 </camera>
</sensor>"""))
# A separate static display at Y=-4 renders exact collision geometries with
# distinct materials. No collision, mass or sensor is added to the aircraft.
proxy = ET.SubElement(world, 'model', name='illustrated_collisions')
ET.SubElement(proxy, 'static').text = 'true'
ET.SubElement(proxy, 'pose').text = '0 -4 0 0 0 0'
for original in ET.parse(MODEL/'model.tailsitter.sdf').findall('model/link'):
    display = ET.SubElement(proxy, 'link', name=original.get('name'))
    display.append(deepcopy(original.find('pose')))
    for part in original.findall('collision'):
        name = part.get('name')
        visual = ET.SubElement(display,'visual',name=name+'_display')
        visual.append(deepcopy(part.find('pose')))
        visual.append(deepcopy(part.find('geometry')))
        if 'rotor' in name:
            colour = '0.18 0.11 0.46 1'
            ET.SubElement(visual,'transparency').text = '0.30'
        elif 'elevon' in name:
            colour = '0.02 0.15 0.46 1'
        elif 'foot' in name:
            colour = '0.95 0.07 0.02 1'
        elif 'support' in name:
            colour = '1.0 0.38 0.03 1'
        elif 'motor' in name:
            colour = '0.12 0.15 0.22 1'
        else:
            colour = '0.02 0.45 0.47 1' if name[-1] in '13579' else '0.03 0.33 0.42 1'
        mat = ET.SubElement(visual,'material')
        for tag in ('ambient','diffuse'):
            ET.SubElement(mat,tag).text = colour
second = deepcopy(cam)
second.set('name','collision_camera')
second.find('pose').text = f'{x} {y-4} {z} 0 {pitch} {yaw}'
second.find('link/sensor/topic').text = '/check/collisions'
world.append(second)
proxies = []
def collision_picture(m):
    if m.width == 1500 and len(m.data) == m.width*m.height*3:
        proxies[:] = [(m.width,m.height,m.data)]
gz.subscribe(Image,'/check/collisions',collision_picture)
with tempfile.TemporaryDirectory() as tmp, (HERE/'contacts.log').open('w') as log:
    url = Path(tmp)/'contact_world.sdf'
    scene.write(url, encoding='utf-8', xml_declaration=True)
    subprocess.run(['gz','sim','-s','-r','--iterations','2100',url], check=True,
                   stdout=log,stderr=subprocess.STDOUT, timeout=50)
result = {k:{name:dict(count=len(v),first_s=min(v),last_s=max(v)) for name,v in h.items()}
          for k,h in hits.items()}
if samples:
    settled = [v for v in samples if v[0] > .5]
    result['standing'] = dict(last_s=samples[-1][0], max_tilt_deg=max(s[2] for s in settled),
                              max_abs_z_m=max(abs(s[1]) for s in settled))
if frames:
    width,height,raw = frames[-1]
    RGB.frombytes('RGB',(width,height),raw).save(HERE/'aircraft.png')
if proxies:
    width,height,raw = proxies[-1]
    RGB.frombytes('RGB',(width,height),raw).save(HERE/'collisions.png')
result['camera'] = bool(frames)
result['collision_preview'] = bool(proxies)
(HERE/'contacts.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,indent=2))
assert set(hits['upright']) == {'dorsal_foot','ventral_foot'}
assert min(max(v) for v in hits['upright'].values()) > 3.5
assert result['standing']['max_tilt_deg'] < .1 and result['standing']['max_abs_z_m'] < 1e-4
for key,expected in [('left_tip','cad_12'), ('right_tip','cad_13'), ('nose','cad_03')]:
    assert min(hits[key], key=lambda part: min(hits[key][part])) == expected, (key, expected)
assert frames and proxies
