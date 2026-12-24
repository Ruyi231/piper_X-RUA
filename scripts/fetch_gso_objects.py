"""Fetch only the pinned GSO folders. Run from D: after dot-sourcing env.ps1."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import time
from urllib.request import urlopen
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1] / 'assets/objects/gso'
REPO = 'kevinzakka/mujoco_scanned_objects'
COMMIT = '6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c'
RAW = f'https://raw.githubusercontent.com/{REPO}/{COMMIT}'
# Local id -> upstream directory and its immutable Git tree.
SOURCES = {
    'blue_mug': ('Cole_Hardware_Mug_Classic_Blue', '375e9c3c7271a97bcf5baf1fcaee38271e9b7f6b'),
    'cocoa': ('Nestle_Nesquik_Chocolate_Powder_Flavored_Milk_Additive_109_Oz_Canister',
              '969d12f50a75b175e13c39c2dd95137549d1ef17'),
    'chocolates': ('KS_Chocolate_Cube_Box_Assortment_By_Neuhaus_2010_Ounces',
                   '59dab231ef131aa48be561758d420c0589c39dbb'),
    'orange_figure': ('Android_Figure_Orange', 'fbf8cb11f01b55f15fe12b94e8ee3ace39140368'),
    'teal_bowl': ('Room_Essentials_Bowl_Turquiose', '64b4cfa0921543c971fbd921ba7462ddda6a8dae'),
}
FILES = ['model.xml', 'model.obj', 'texture.png', *(f'model_collision_{i}.obj' for i in range(32))]


def get(url):
    for attempt in range(4):
        try:
            with urlopen(url, timeout=30) as response:
                return response.read()
        except OSError:
            if attempt == 3:
                raise
            time.sleep(2**attempt)


def fetch(path, source, sha):
    def valid(data):
        return hashlib.sha1(f'blob {len(data)}\0'.encode()+data).hexdigest() == sha

    if path.is_file() and valid(path.read_bytes()):
        return
    data = get(f'{RAW}/{source}')
    if not valid(data):
        raise ValueError(f'Upstream checksum mismatch: {source}')
    path.write_bytes(data)


def download():
    ROOT.mkdir(parents=True, exist_ok=True)
    fetch(ROOT/'LICENSE', 'LICENSE', '8b0f63620cda7740205fff341b099ddaf82a50da')
    for key, (folder, tree) in SOURCES.items():
        dst = ROOT/key
        dst.mkdir(exist_ok=True)
        index = json.loads(get(f'https://api.github.com/repos/{REPO}/git/trees/{tree}'))
        blobs = {item['path']: item['sha'] for item in index['tree']}
        with ThreadPoolExecutor(max_workers=5) as pool:
            tasks = [pool.submit(fetch, dst/('upstream.xml' if name == 'model.xml' else name),
                                 f'models/{folder}/{name}', blobs[name]) for name in FILES]
            for task in tasks:
                task.result()
        print('Verified', key, flush=True)


# Nominal grasp width across world Y (mm), mass (kg), and display yaw (deg).
SPECS = {'blue_mug': (63, .115, 0), 'cocoa': (37, .09, 90),
         'chocolates': (49, .08, 4), 'orange_figure': (43, .085, 0),
         'teal_bowl': (74, .09, 0)}


def vec(values):
    return ' '.join(f'{x:.10g}' for x in values)


def vertices(path):
    return np.array([line.split()[1:4] for line in path.read_text(encoding='utf8').splitlines()
                     if line.startswith('v ')], dtype=float)


def wrap(key):
    folder = ROOT/key
    meshes = [name for name in FILES if name.endswith('.obj')]
    source = ET.parse(folder/'upstream.xml')
    if {m.get('file') for m in source.findall('asset/mesh')} != set(meshes):
        raise ValueError(f'Unexpected mesh set: {key}')
    width, mass, yaw = SPECS[key]
    # Level the mug's slightly oblique scanned base before computing clearance.
    pitch = 2.23 if key == 'blue_mug' else 0
    rotation = Rotation.from_euler('yz', [pitch, yaw], degrees=True)
    points = rotation.apply(np.concatenate([vertices(folder/f) for f in meshes]))
    scale = width / (1000 * np.ptp(points[:, 1]))
    lo, hi = points.min(axis=0)*scale, points.max(axis=0)*scale
    extent = hi-lo
    # Center the body frame. Include V-HACD protrusions when setting table clearance.
    offset = -(lo+hi)/2
    z = extent[2]/2 + .002
    root = ET.Element('mujoco', model=key)
    add = ET.SubElement
    assets = add(root, 'asset')
    add(assets, 'texture', type='2d', name=key, file='texture.png')
    add(assets, 'material', name=key, texture=key, specular='.22', shininess='.28')
    body = add(add(root, 'worldbody'), 'body', name=key, pos=vec((0, 0, z)))
    add(body, 'freejoint', name=key+'_free')
    # Box approximation avoids counting overlapping convex pieces as extra mass.
    inertia = mass * (extent @ extent - extent**2) / 12
    add(body, 'inertial', pos='0 0 0', mass=str(mass), diaginertia=vec(inertia))
    for i, filename in enumerate(meshes):
        name = f'{key}_{Path(filename).stem}'
        add(assets, 'mesh', name=name, file=filename, scale=vec([scale]*3), inertia='convex')
        attrs = (dict(material=key, contype='0', conaffinity='0', group='2') if not i else
                 dict(group='3', rgba='0 0 0 0', condim='4', friction='1.0 0.01 0.002'))
        add(body, 'geom', name=name, type='mesh', mesh=name, pos=vec(offset),
            quat=vec(rotation.as_quat(scalar_first=True)), **attrs)
    ET.indent(root)
    (folder/'model.xml').write_bytes(ET.tostring(root, encoding='utf-8'))
    hashes = {name: hashlib.sha256((folder/name).read_bytes()).hexdigest()
              for name in [*FILES, 'upstream.xml']}
    return dict(source=f'models/{SOURCES[key][0]}', tree=SOURCES[key][1], scale=float(scale),
                size_mm=np.round(extent*1000, 3).tolist(), yaw_deg=yaw, pitch_deg=pitch, mass_kg=mass, sha256=hashes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offline', action='store_true', help='Rewrap existing verified assets')
    args = parser.parse_args()
    manifest = ROOT/'PROVENANCE.json'
    if args.offline:
        previous = json.loads(manifest.read_text(encoding='utf8'))
        for key in SOURCES:
            for name, sha in previous['objects'][key]['sha256'].items():
                if name != 'model.xml' and hashlib.sha256((ROOT/key/name).read_bytes()).hexdigest() != sha:
                    raise ValueError(f'Checksum mismatch: {key}/{name}')
    else:
        download()
    info = dict(repository=f'https://github.com/{REPO}', commit=COMMIT,
                attribution='Google Scanned Objects (Downs et al., 2022); MJCF by Kevin Zakka',
                mesh_texture_license='CC BY 4.0 https://creativecommons.org/licenses/by/4.0/',
                mjcf_license='MIT (see LICENSE)',
                changes='Original OBJ/PNG and upstream.xml retained. model.xml adds transforms, inertia, free joint and contact settings.',
                objects={key: wrap(key) for key in SOURCES})
    manifest.write_bytes((json.dumps(info, indent=2)+'\n').encode())


if __name__ == '__main__':
    main()
