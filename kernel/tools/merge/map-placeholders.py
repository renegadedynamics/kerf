# map-placeholders.py <prefix, as in 204>: the merge script misses bare placeholders in the CHANGELOGs, modeling/ and code comments.
# Only on a line that says "decision" and, in code, only in its comment: a number in a data table can match a placeholder.
import re, subprocess, sys

prefix = sys.argv[1]
import glob
mapping = {}
for f in ['kernel/tools/merge/decision-map.txt'] + sorted(glob.glob('kernel/tools/merge/decision-map.d/*.txt'), key=lambda x: int(re.search(r'(\d+)\.txt$', x).group(1))):
    mapping.update(dict(l.split() for l in open(f, encoding='utf-8') if l.startswith(prefix)))
number = re.compile(rf'(?<![\d.])({"|".join(mapping)})(?![\d.]*\d)')
paths = subprocess.run(['git', 'grep', '-lE', rf'\b({"|".join(mapping)})\b', '--', 'kernel/CHANGELOG.md', 'modeling/CHANGELOG.md', 'modeling/docs', 'modeling/tests', 'modeling/src', 'kernel/tests', 'kernel/src', 'kernel/tools/*.cs', 'kernel/docs/*.md', 'kernel/docs/decisions.d', 'kernel/changelog.d', 'modeling/changelog.d', 'sketching', 'kernel/README.md', 'modeling/README.md', 'README.md', ':!kernel/docs/benchmarks'],
                       capture_output=True, text=True).stdout.split()
for p in paths:
    code = p.endswith('.cs')
    lines = open(p, encoding='utf-8', newline='').read().split('\n')
    changed = 0
    for i, line in enumerate(lines):
        if 'ecision' not in line:
            if not code and number.search(line):
                print('LOOK', p, i + 1, line[:110])
            continue
        head, sep, tail = line.partition('//') if code else ('', '', line)
        new, n = number.subn(lambda m: mapping[m.group(1)], tail)
        if n:
            lines[i] = head + sep + new
            changed += n
    if changed:
        open(p, 'w', encoding='utf-8', newline='').write('\n'.join(lines))
        print(p, changed)
