# r1-build-fixes.py <0.11.0.tsv> <build log>... - R1's rewrites that need the packages after R1, for a repository that
# takes Kerf as packages (Swarf, Bento), done on the lines the build flags (SWA, 9 December 2026). Build the tree on R1's
# packages (or later ones) after r1-lane.sh, give this the build's output, and build again; repeat while it changes lines
# (a line with two flagged sites is flagged once a build).
#
#   dotnet build Swarf.slnx -c Release -nodeReuse:false > build.log
#   python kernel/tools/kerf-rename/r1-build-fixes.py docs/name-map/renames/0.11.0.tsv build.log
#
# 1. Diagnostic moves (CS0117 "'T' does not contain a definition for 'N'" where T.N is a `diagnostic` row's old holder
#    and name): R1 moved each DiagnosticCode to its area's holder (MeasureOperations.Unconfirmed is
#    MeasurementDiagnostics.AccuracyUnconfirmed). apply-tsv resolves those rows only where the holder is in the loaded
#    code, so on packages from before R1 they stay unresolved (223 on Swarf). Written Holder.Name where the holder's
#    namespace is imported in the file, else in full: a new using could make a name ambiguous (Kerf.Measurement's
#    Dimension beside Swarf's).
# 2. ModelShape.AsShape() is .Shape (CS1061 on AsShape, a ModelShape's or a part's; IShape.AsShape() is unchanged).
# 2b. ComputeVolume() is gone (a remove row): written Volume, or Length on an edge or wire, Area on a face or shell
#    (CS1061 on ComputeVolume with no arguments; one with arguments is left for hand work).
# 3. BoundingBox's Center() is the property Center (CS0315, CS1955 on a line calling .Center()).
# 4. The merged positional records' constructions (CS1729, CS1739 on ReadLimits and MeshOptions, the kernel's init-only
#    records ImportLimits and MeshTolerances became): new ReadLimits(MaxBytes: a) is new ReadLimits { MaxBytes = a }, new
#    MeshOptions(lin, ang) is new MeshOptions { LinearDeflection = lin, AngularDeflection = ang }. MeshOptions'
#    LinearDeflection is a double? now: a read of it is the build's next error, by hand.
# 5. The kernel's Bounds() and OrientedBounds() on a kernel shape (CS1929: Kerf.Modeling's now take a ModelShape only):
#    `using Kerf.Measurement;` is added to the file, unless the file names one of Kerf.Measurement's types' names
#    (Dimension, …), which it would make ambiguous: where the file's type of the name is declared once in this
#    repository, in a namespace the file imports, an alias keeps it (using Dimension = Kerf.Swarf.Core.Values.Dimension;,
#    as SWA wrote); otherwise by hand. Run this from the repository's top folder.
# Each change is printed, and each flagged diagnostic name no row explains.
import collections
import re
import sys

# The old positional records' parameters, in order, as the new records' properties (0.10.0's ImportLimits and
# MeshTolerances; 0.11.0.tsv's merge-type rows say how the members map)
POSITIONAL = {
    'ReadLimits': ['MaxBytes', 'MaxEntities', 'MaxDepth', 'MaxTriangles', 'MaxNodes', 'MaxExpandedShapes',
                   'MaxPlacementItems', 'MaxWalkSteps', 'MaxSubShapes'],
    'MeshOptions': ['LinearDeflection', 'AngularDeflection', 'IsRelative'],
}
RENAMED = {'MeshOptions': {'Linear': 'LinearDeflection', 'Angular': 'AngularDeflection', 'Relative': 'IsRelative'}}
# Kerf.Measurement's public types in 0.11.0: a file naming one of these may mean another type of the name
MEASUREMENT_TYPES = ['ClosestFeatureKind', 'Dimension', 'DistanceOptions', 'DistanceResult', 'DistanceSolution',
                     'FaceParameterClassifier', 'LineHit', 'MassOptions', 'MassProperties', 'MeasureOperations',
                     'MeasurementDiagnostics']
_LOCAL = None


def local_types():
    """Type names declared in the repository this runs in (the current folder), and their namespaces."""
    global _LOCAL
    if _LOCAL is None:
        import os
        _LOCAL = collections.defaultdict(set)
        for root, dirs, files in os.walk('.'):
            dirs[:] = [d for d in dirs if d not in ('bin', 'obj', '.git', 'node_modules')]
            for file in files:
                if not file.endswith('.cs'):
                    continue
                text = open(os.path.join(root, file), encoding='utf-8-sig', errors='replace').read()
                ns = re.search(r'^\s*namespace\s+([\w.]+)', text, re.MULTILINE)
                if not ns:
                    continue
                for m in re.finditer(r'\b(?:class|struct|record(?:\s+(?:struct|class))?|enum|interface)\s+(\w+)', text):
                    _LOCAL[m.group(1)].add(ns.group(1))
    return _LOCAL


ERROR = re.compile(r"^(.*?\.cs)\((\d+),(\d+)\): error (CS\d+): (.*)$")


def split_arguments(text):
    """The top-level arguments of an argument list's inside."""
    parts, depth, start, i, quote = [], 0, 0, 0, None
    while i < len(text):
        c = text[i]
        if quote:
            if c == '\\':
                i += 1
            elif c == quote:
                quote = None
        elif c in '"\'':
            quote = c
        elif c in '([{':
            depth += 1
        elif c in ')]}':
            depth -= 1
        elif c == ',' and depth == 0:
            parts.append(text[start:i].strip())
            start = i + 1
        i += 1
    if text[start:].strip():
        parts.append(text[start:].strip())
    return parts


def initializer(line, column, record):
    """The construction of a merged record at or after a column, written with an object initializer; None if it can't be."""
    # The compiler points at the type's name or at an argument: the last construction starting at or before it
    found = list(re.finditer(r'new\s*(?:(?:[\w.]+\.)?' + re.escape(record) + r')?\s*\(', line))
    before = [m for m in found if m.start() <= column - 1]
    m = before[-1] if before else (found[0] if found else None)
    if not m:
        return None
    depth, end = 0, None
    for i in range(m.end() - 1, len(line)):
        depth += {'(': 1, ')': -1}.get(line[i], 0)
        if depth == 0:
            end = i
            break
    if end is None:
        return None                                    # the call goes on past the line: by hand
    names, assigned = POSITIONAL[record], []
    for k, argument in enumerate(split_arguments(line[m.end():end])):
        named = re.match(r'^(\w+)\s*:(?!:)\s*(.*)$', argument, re.DOTALL)
        if named:
            assigned.append(f'{RENAMED.get(record, {}).get(named.group(1), named.group(1))} = {named.group(2)}')
        elif k < len(names):
            assigned.append(f'{names[k]} = {argument}')
        else:
            return None
    head = line[m.start():m.end() - 1].rstrip()
    written = (head if head != 'new' else 'new()') + ' { ' + ', '.join(assigned) + ' }'
    return line[:m.start()] + written + line[end + 1:]


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')
    if len(sys.argv) < 3:
        print('usage: r1-build-fixes.py <0.11.0.tsv> <build log>...', file=sys.stderr)
        return 2
    rows = {}
    for line in open(sys.argv[1], encoding='utf-8-sig'):
        f = line.rstrip('\r\n').split('\t')
        if len(f) >= 3 and f[0] == 'diagnostic':
            old, new = f[1].split('.'), f[2].split('.')
            if len(old) >= 2 and len(new) >= 3:
                rows[(old[-2], old[-1])] = (new[-2], new[-1], '.'.join(new[:-2]))
    flagged, missing = collections.defaultdict(set), set()
    for log in sys.argv[2:]:
        for line in open(log, encoding='utf-8-sig', errors='replace'):
            m = ERROR.match(re.sub(r'\s+\[[^\]]*\]\s*$', '', line.strip()))
            if not m:
                continue
            path, number, column, code, message = m.group(1), int(m.group(2)), int(m.group(3)), m.group(4), m.group(5)
            moved = re.match(r"'(\w+)' does not contain a definition for '(\w+)'", message)
            record = re.search(r"'(ReadLimits|MeshOptions)'", message)
            if code == 'CS0117' and moved:
                key = (moved.group(1), moved.group(2))
                if key in rows:
                    flagged[path].add((number, column, 'move', key))
                else:
                    missing.add(key)
            elif code == 'CS1061' and re.match(r"'\w+' does not contain a definition for 'AsShape'", message):
                flagged[path].add((number, column, 'asshape', None))
            elif code == 'CS1061' and re.match(r"'\w+' does not contain a definition for 'ComputeVolume'", message):
                flagged[path].add((number, column, 'volume', message.split("'")[1]))
            elif code in ('CS0315', 'CS1955') and 'BoundingBox' in message:
                flagged[path].add((number, column, 'center', None))
            elif code in ('CS1729', 'CS1739') and record:
                flagged[path].add((number, column, 'record', record.group(1)))
            elif code == 'CS1929' and re.search(r"definition for '(Bounds|OrientedBounds)' .*receiver of type 'Kerf\.Modeling\.ModelShape'", message):
                flagged[path].add((0, 0, 'using', 'Kerf.Measurement'))
    changed = 0
    for path, items in sorted(flagged.items()):
        raw = open(path, 'rb').read()
        bom = raw.startswith(b'\xef\xbb\xbf')
        text = raw.decode('utf-8-sig')
        lines = text.split('\n')                       # each line keeps its \r, if it had one
        imported = set(re.findall(r'^\s*(?:global\s+)?using\s+([\w.]+)\s*;', text, re.MULTILINE))
        declared = re.search(r'^\s*namespace\s+([\w.]+)', text, re.MULTILINE)
        # Right to left on a line, so a fix doesn't move the column of one before it; usings last, as they move lines
        for number, column, kind, key in sorted(items, key=lambda x: (x[2] == 'using', x[0], -x[1])):
            if kind == 'using':
                if key in imported:
                    continue
                named = [t for t in MEASUREMENT_TYPES if re.search(r'(?<![\w.])' + t + r'\b', text)]
                aliases, unsure = [], []
                for name in named:
                    # The file's own type of the name: one declared in this repository, in a namespace the file
                    # imports or sits in, is kept by an alias (SWA wrote using Dimension = Kerf.Swarf.Core.Values.Dimension;)
                    seen = [ns for ns in local_types().get(name, ())
                            if ns in imported or (declared is not None and (declared.group(1) + '.').startswith(ns + '.'))]
                    if len(seen) == 1:
                        aliases.append(f'using {name} = {seen[0]}.{name};')
                    elif seen:
                        unsure.append(name)
                if unsure:
                    print(f'{path}: the kernel\'s Bounds() needs using {key}, which would make {", ".join(unsure)} ambiguous: by hand')
                    continue
                at = max((i for i, l in enumerate(lines) if re.match(r'^using [\w.]+;', l.strip()) and not l.startswith('using System')
                          and l.strip()[6:-1] < key), default=None)
                if at is None:
                    at = max((i for i, l in enumerate(lines) if re.match(r'^using [\w.]+;', l.strip())), default=-1)
                ending = '\r' if lines[0].endswith('\r') else ''
                lines.insert(at + 1, f'using {key};' + ending)
                imported.add(key)
                changed += 1
                print(f'{path}: using {key};')
                if aliases:
                    last = max(i for i, l in enumerate(lines) if re.match(r'^(?:global\s+)?using\s+(?:static\s+)?[\w.]+(?:\s*=\s*[\w.<>, ]+)?\s*;', l))
                    for alias in aliases:
                        last += 1
                        lines.insert(last, alias + ending)
                        print(f'{path}: {alias}')
                continue
            before = lines[number - 1]
            if kind == 'move':
                holder, name, ns = rows[key]
                inside = declared is not None and (declared.group(1) == ns or declared.group(1).startswith(ns + '.'))
                written = f'{holder}.{name}' if ns in imported or inside else f'{ns}.{holder}.{name}'
                after = re.sub(r'(?<![\w.])(?:[\w.]+\.)?' + re.escape(key[0]) + r'\.' + re.escape(key[1]) + r'\b', written, before)
                # Two old codes R1 merged into one leave the same test twice (x == A || x == A): kept once
                after = re.sub(r'(?<![\w.])([\w.]+ == [\w.]+) \|\| \1(?![\w.])', r'\1', after)
            elif kind == 'asshape':
                after = before.replace('.AsShape()', '.Shape')
            elif kind == 'volume':
                # ComputeVolume() went (a remove row): a solid's Volume, an edge's Length, a face's Area
                name = {'Edge': 'Length', 'Wire': 'Length', 'Face': 'Area', 'Shell': 'Area'}.get(key, 'Volume')
                after = before[:column - 1] + re.sub(r'^ComputeVolume\(\s*\)', name, before[column - 1:], count=1)
            elif kind == 'center':
                after = before.replace('.Center()', '.Center')
            else:
                after = initializer(before, column, key) or before
            if after != before:
                lines[number - 1] = after
                changed += 1
                print(f'{path}:{number}: {after.strip()}')
            elif kind != 'move' or not re.search(re.escape(rows[key][0]) + r'\.' + re.escape(rows[key][1]) + r'\b', before):
                print(f'{path}:{number}: flagged ({kind}), not changed: by hand')
        with open(path, 'wb') as f:
            f.write((b'\xef\xbb\xbf' if bom else b'') + '\n'.join(lines).encode('utf-8'))
    for key in sorted(missing):
        print(f'no diagnostic row for {key[0]}.{key[1]} (CS0117): by hand')
    print(f'{changed} lines rewritten; build again, and run this again while it rewrites lines', file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
