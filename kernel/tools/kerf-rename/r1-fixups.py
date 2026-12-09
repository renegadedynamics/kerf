# r1-fixups.py <0.11.0.tsv> <root> - two rewrites R1's apply-tsv leaves half done in code that doesn't compile after it
# (SWA, 9 December 2026), done in the .cs files under <root> after r1-lane.sh. Each changed line is printed.
#
#   python kernel/tools/kerf-rename/r1-fixups.py docs/name-map/renames/0.11.0.tsv .
#
# 1. FaceExtensions.IsPlanar (a Plane? property, null for a face that isn't flat) is TryGetPlane(out Frame3D) (a bool):
#    the rename leaves `x.TryGetPlane is null`, `is not null`, `is { } p` and `is Plane p` behind, written here
#    `!x.TryGetPlane(out _)`, `x.TryGetPlane(out _)` and `x.TryGetPlane(out var p)`. Any other use of it is the build's.
# 2. A type that left the type it was nested in (Operations.ExtrudeOptions is ModelExtrudeOptions, in Kerf.Modeling):
#    the rename keeps the old qualifier (`Operations.ModelExtrudeOptions`, `Kerf.Modeling.Operations.ModelExtrudeOptions`),
#    which no longer compiles; the qualifier is written as the new namespace, or left out where it was the short form.
import os
import re
import sys

SKIP_DIRS = {'bin', 'obj', '.git', '.vs', 'node_modules', '.claude'}


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')
    if len(sys.argv) != 3:
        print('usage: r1-fixups.py <0.11.0.tsv> <root>', file=sys.stderr)
        return 2
    rules = []
    # A receiver: names, calls without arguments and indexers, joined by . or ?. (x.f, faces[0], a?.Face())
    part = r'\w+(?:\(\))?(?:\[[^\]]*\])?'
    receiver = r'(?<![\w.])(' + part + r'(?:\??\.' + part + r')*)'
    rules.append((re.compile(receiver + r'\.TryGetPlane\s+is\s+null\b'), r'!\1.TryGetPlane(out _)'))
    rules.append((re.compile(receiver + r'\.TryGetPlane\s+is\s+not\s+null\b'), r'\1.TryGetPlane(out _)'))
    rules.append((re.compile(receiver + r'\.TryGetPlane\s+is\s+(?:\{\s*\}|Plane|Frame3D)\s+(\w+)'), r'\1.TryGetPlane(out var \2)'))
    rules.append((re.compile(receiver + r'\.TryGetPlane\s*!=\s*null\b'), r'\1.TryGetPlane(out _)'))
    rules.append((re.compile(receiver + r'\.TryGetPlane\s*==\s*null\b'), r'!\1.TryGetPlane(out _)'))
    for line in open(sys.argv[1], encoding='utf-8-sig'):
        f = line.rstrip('\r\n').split('\t')
        if len(f) < 3 or f[0] != 'type':
            continue
        old, new = f[1].split('.'), f[2].split('.')
        # Nested before: the old name's container is a type (its namespace is the new one's, or the new one's prefix)
        if len(old) >= 3 and old[:-2] == new[:-1] and old[-2][0].isupper():
            outer, namespace, name = old[-2], '.'.join(new[:-1]), new[-1]
            rules.append((re.compile(r'(?<![\w.])' + re.escape(namespace + '.' + outer + '.' + name) + r'\b'), namespace + '.' + name))
            rules.append((re.compile(r'(?<![\w.])' + re.escape(outer + '.' + name) + r'\b'), name))
    changed = 0
    for folder, dirs, names in os.walk(sys.argv[2]):
        dirs[:] = [d for d in dirs if d not in SKIP_DIRS]
        for file in names:
            if not file.endswith('.cs'):
                continue
            path = os.path.join(folder, file)
            raw = open(path, 'rb').read()
            text = raw.decode('utf-8-sig', errors='strict')
            new = text
            for pattern, replacement in rules:
                new = pattern.sub(replacement, new)
            if new != text:
                for number, (a, b) in enumerate(zip(text.split('\n'), new.split('\n')), 1):
                    if a != b:
                        changed += 1
                        print(f'{path}:{number}: {b.strip()}')
                with open(path, 'wb') as out:
                    out.write((b'\xef\xbb\xbf' if raw.startswith(b'\xef\xbb\xbf') else b'') + new.encode('utf-8'))
    print(f'{changed} lines rewritten', file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
