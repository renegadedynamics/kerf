import sys, glob, os, struct, zlib
import xml.etree.ElementTree as ET
import ezdxf
from ezdxf import recover
d = sys.argv[1]
for f in sorted(glob.glob(os.path.join(d, '*.svg'))):
    r = ET.parse(f).getroot()
    print('SVG ok', os.path.basename(f), r.tag.split('}')[-1], r.get('width'), r.get('height'), 'text' if any(e.tag.endswith('text') for e in r.iter()) else '')
for f in sorted(glob.glob(os.path.join(d, '*.dxf'))):
    doc, auditor = recover.readfile(f)
    a = doc.audit()
    types = {}
    for e in doc.modelspace(): types[e.dxftype()] = types.get(e.dxftype(), 0) + 1
    print('DXF', os.path.basename(f), doc.dxfversion, 'recover errors', len(auditor.errors), 'fixes', len(auditor.fixes), 'audit errors', len(a.errors), 'fixes', len(a.fixes), 'layers', sorted(l.dxf.name for l in doc.layers), 'units', doc.header.get('$INSUNITS'), types)
    for e in a.errors[:3]: print('   ', e)
for f in sorted(glob.glob(os.path.join(d, '*.png'))):
    b = open(f, 'rb').read()
    assert b[:8] == b'\x89PNG\r\n\x1a\n'
    pos = 8; ok = True; w = h = 0; idat = b''
    while pos < len(b):
        n, = struct.unpack('>I', b[pos:pos+4]); t = b[pos+4:pos+8]; data = b[pos+8:pos+8+n]; crc, = struct.unpack('>I', b[pos+8+n:pos+12+n])
        ok &= (zlib.crc32(t + data) & 0xffffffff) == crc
        if t == b'IHDR': w, h = struct.unpack('>II', data[:8])
        if t == b'IDAT': idat += data
        pos += 12 + n
    raw = zlib.decompress(idat)
    print('PNG', os.path.basename(f), w, h, 'crc ok' if ok else 'CRC BAD', 'inflated', len(raw), 'expected', h * (1 + 4 * w))
