"""Bake a downloaded car (GLB) into a plain one for the viewer: one mesh in
the car frame (forward -Z, up +Y, origin on the ground under the middle),
one primitive per material, interior left out. Arguments: in out front-regex rear-regex
"""
import json, struct, sys, re, io
import numpy as np
src, dst, front, rear, length = sys.argv[1:6]
fre = re.escape(front) if front in '+-' else front
b = open(src, 'rb').read()
n = struct.unpack('<I', b[12:16])[0]
j = json.loads(b[20:20 + n]); buf = b[20 + n + 8:]
CT = {5126: ('<f4', 4), 5125: ('<u4', 4), 5123: ('<u2', 2), 5121: ('u1', 1)}
NC = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}
def acc(i):
    a = j['accessors'][i]; v = j['bufferViews'][a['bufferView']]
    dt, sz = CT[a['componentType']]; k = NC[a['type']]
    o = v.get('byteOffset', 0) + a.get('byteOffset', 0); st = v.get('byteStride') or sz * k
    raw = np.frombuffer(buf, 'u1', count=st * (a['count'] - 1) + sz * k, offset=o)
    idx = np.arange(a['count'])[:, None] * st + np.arange(sz * k)[None]
    return raw[idx].copy().view(dt).reshape(a['count'], k)
def local(nd):
    if 'matrix' in nd: return np.array(nd['matrix'], float).reshape(4, 4).T
    m = np.eye(4)
    if 'rotation' in nd:
        x, y, z, w = nd['rotation']
        m[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    if 'scale' in nd: m[:3, :3] = m[:3, :3] * np.array(nd['scale'])
    if 'translation' in nd: m[:3, 3] = nd['translation']
    return m
parts = {}; where = {'f': [], 'r': []}
def walk(i, m):
    nd = j['nodes'][i]; m = m @ local(nd)
    if 'mesh' in nd:
        me = j['meshes'][nd['mesh']]; name = me.get('name', '') + ' ' + nd.get('name', '')
        for p in me['primitives']:
            at = p['attributes']; pos = acc(at['POSITION']).astype(float)
            nm = acc(at['NORMAL']).astype(float) if 'NORMAL' in at else np.zeros_like(pos)
            uv = acc(at['TEXCOORD_0']).astype('f4') if 'TEXCOORD_0' in at else np.zeros((len(pos), 2), 'f4')
            ix = acc(p['indices']).ravel().astype('u4')
            pos = pos @ m[:3, :3].T + m[:3, 3]
            nm = nm @ np.linalg.inv(m[:3, :3]); nm /= np.maximum(np.linalg.norm(nm, axis=1, keepdims=True), 1e-9)
            if np.linalg.det(m[:3, :3]) < 0: ix = ix.reshape(-1, 3)[:, ::-1].ravel()
            if re.search(fre, name, re.I): where['f'].append(pos.mean(0))
            if re.search(rear, name, re.I): where['r'].append(pos.mean(0))
            parts.setdefault(p['material'], []).append((pos, nm, uv, ix, name))
    for c in nd.get('children', []): walk(c, m)
for r in j['scenes'][j.get('scene', 0)]['nodes']: walk(r, np.eye(4))
allp = np.concatenate([x[0] for v in parts.values() for x in v])
lo, hi = allp.min(0), allp.max(0); ext = hi - lo
L = 0 if ext[0] > ext[2] else 2
d = (np.array([1., 1, 1]) * (1 if front == '+' else -1)) if front in '+-' else np.mean(where['f'], 0) - (np.mean(where['r'], 0) if where['r'] else (lo + hi) / 2)
fwd = np.zeros(3); fwd[L] = np.sign(d[L]); up = np.array([0, 1., 0]); right = np.cross(fwd, up)
R = np.stack([right, up, -fwd])
c = (lo + hi) / 2; c[1] = lo[1]; sc = float(length) / ext[L]
out = bytearray(); views = []; accs = []; prims = []; mats = []
def add(arr, target, ct, ty):
    while len(out) % 4: out.append(0)
    views.append(dict(buffer=0, byteOffset=len(out), byteLength=arr.nbytes, target=target)); out.extend(arr.tobytes())
    a = dict(bufferView=len(views) - 1, componentType=ct, count=len(arr), type=ty)
    if ty == 'VEC3': a['min'] = arr.min(0).tolist(); a['max'] = arr.max(0).tolist()
    accs.append(a); return len(accs) - 1
imgs = {}; texs = []; images = []
for mi, ps in parts.items():
    ps = [p for p in ps if not re.search('interior|engine_bay|rollcage', p[4], re.I)]
    if not ps: continue
    off = 0; P = []; N = []; U = []; I = []
    for pos, nm, uv, ix, _ in ps:
        P.append((pos - c) @ R.T * sc); N.append(nm @ R.T); U.append(uv); I.append(ix + off); off += len(pos)
    m = j['materials'][mi]; pb = m.get('pbrMetallicRoughness', {}); q = {}
    for k in ('baseColorFactor', 'metallicFactor', 'roughnessFactor'):
        if k in pb: q[k] = pb[k]
    t = pb.get('baseColorTexture')
    if t:
        im = j['textures'][t['index']]['source']
        if im not in imgs:
            v = j['bufferViews'][j['images'][im]['bufferView']]
            raw = buf[v.get('byteOffset', 0):v.get('byteOffset', 0) + v['byteLength']]
            from PIL import Image
            pic = Image.open(io.BytesIO(raw)).convert('RGBA'); side = 1024 if max(pic.size) > 512 else 512
            bio = io.BytesIO(); pic.resize((side, side), Image.LANCZOS).save(bio, 'PNG'); raw = bio.getvalue()
            while len(out) % 4: out.append(0)
            views.append(dict(buffer=0, byteOffset=len(out), byteLength=len(raw))); out.extend(raw)
            images.append(dict(bufferView=len(views) - 1, mimeType='image/png')); texs.append(dict(source=len(images) - 1)); imgs[im] = len(texs) - 1
        q['baseColorTexture'] = dict(index=imgs[im])
    mats.append(dict(name=m.get('name', ''), pbrMetallicRoughness=q, doubleSided=True, **({'alphaMode': m['alphaMode']} if 'alphaMode' in m else {})))
    prims.append(dict(material=len(mats) - 1, indices=add(np.concatenate(I).astype('<u4'), 34963, 5125, 'SCALAR'), attributes=dict(POSITION=add(np.concatenate(P).astype('<f4'), 34962, 5126, 'VEC3'), NORMAL=add(np.concatenate(N).astype('<f4'), 34962, 5126, 'VEC3'), TEXCOORD_0=add(np.concatenate(U).astype('<f4'), 34962, 5126, 'VEC2'))))
while len(out) % 4: out.append(0)
g = dict(asset=dict(version='2.0'), scene=0, scenes=[dict(nodes=[0])], nodes=[dict(mesh=0)], meshes=[dict(primitives=prims)], materials=mats, accessors=accs, bufferViews=views, buffers=[dict(byteLength=len(out))])
if images: g['images'] = images; g['textures'] = texs
js = json.dumps(g).encode(); js += b' ' * (-len(js) % 4)
open(dst, 'wb').write(struct.pack('<4sII', b'glTF', 2, 12 + 8 + len(js) + 8 + len(out)) + struct.pack('<I4s', len(js), b'JSON') + js + struct.pack('<I4s', len(out), b'BIN\0') + out)
e = np.abs(R @ ext) * sc; print(dst, 'w/h/l %.2f %.2f %.2f' % tuple(e), 'fwd', fwd, 'front', len(where['f']), 'rear', len(where['r']), len(open(dst, 'rb').read()) // 1024, 'KB', [m['name'] for m in mats])
