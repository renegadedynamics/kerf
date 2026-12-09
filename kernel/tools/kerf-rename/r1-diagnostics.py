# r1-diagnostics.py <0.11.0.tsv> <build log>... - R1's diagnostic moves, for a repository that takes Kerf as packages
# (Swarf, Bento). R1's `diagnostic` rows move each DiagnosticCode to its area's holder (MeasureOperations.Unconfirmed is
# MeasurementDiagnostics.AccuracyUnconfirmed); apply-tsv resolves them only where the holder is in the loaded code, so in
# a repository on packages from before R1 they are left unresolved (r1.resolution.txt lists them: 223 on Swarf, SWA
# 9 December 2026). Build the tree on R1's packages (or later ones) and give this the build's output: on each line the
# compiler flags with CS0117 ("'T' does not contain a definition for 'N'") where T.N is a row's old holder and name, it
# writes the row's new holder and name, as Holder.Name where the holder's namespace is imported in the file, else in
# full (Kerf.Measurement.MeasurementDiagnostics.AccuracyUnconfirmed): a new using could make a name in the file ambiguous
# (Kerf.Measurement's Dimension beside Swarf's). Prints each change, and each CS0117 no row explains. Build again after it.
#
#   dotnet build Swarf.slnx -c Release -nodeReuse:false > build.log
#   python kernel/tools/kerf-rename/r1-diagnostics.py docs/name-map/renames/0.11.0.tsv build.log
import collections
import re
import sys


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')
    if len(sys.argv) < 3:
        print('usage: r1-diagnostics.py <0.11.0.tsv> <build log>...', file=sys.stderr)
        return 2
    rows = {}
    for line in open(sys.argv[1], encoding='utf-8-sig'):
        f = line.rstrip('\r\n').split('\t')
        if len(f) >= 3 and f[0] == 'diagnostic':
            old, new = f[1].split('.'), f[2].split('.')
            if len(old) >= 2 and len(new) >= 3:
                rows[(old[-2], old[-1])] = (new[-2], new[-1], '.'.join(new[:-2]))
    flagged = re.compile(r"^(.*?\.cs)\((\d+),\d+\): error CS0117: '(\w+)' does not contain a definition for '(\w+)'")
    edits, missing = collections.defaultdict(set), set()
    for log in sys.argv[2:]:
        for line in open(log, encoding='utf-8-sig', errors='replace'):
            m = flagged.match(line.strip())
            if not m:
                continue
            key = (m.group(3), m.group(4))
            if key in rows:
                edits[m.group(1)].add((int(m.group(2)), key))
            else:
                missing.add(key)
    changed = 0
    for path, items in sorted(edits.items()):
        raw = open(path, 'rb').read()
        bom = raw.startswith(b'\xef\xbb\xbf')
        text = raw.decode('utf-8-sig')
        lines = text.split('\n')                       # each line keeps its \r, if it had one
        imported = set(re.findall(r'^\s*(?:global\s+)?using\s+([\w.]+)\s*;', text, re.MULTILINE))
        declared = re.search(r'^\s*namespace\s+([\w.]+)', text, re.MULTILINE)
        for number, key in sorted(items):
            holder, name, ns = rows[key]
            inside = declared is not None and (declared.group(1) == ns or declared.group(1).startswith(ns + '.'))
            written = f'{holder}.{name}' if ns in imported or inside else f'{ns}.{holder}.{name}'
            new = re.sub(r'(?<![\w.])(?:[\w.]+\.)?' + re.escape(key[0]) + r'\.' + re.escape(key[1]) + r'\b', written, lines[number - 1])
            if new != lines[number - 1]:
                lines[number - 1] = new
                changed += 1
                print(f'{path}:{number}: {key[0]}.{key[1]} -> {written}')
        with open(path, 'wb') as f:
            f.write((b'\xef\xbb\xbf' if bom else b'') + '\n'.join(lines).encode('utf-8'))
    for key in sorted(missing):
        print(f'no diagnostic row for {key[0]}.{key[1]} (CS0117): by hand')
    print(f'{changed} rewritten; build again: a line with two moved codes is flagged once a build', file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
