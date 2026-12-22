# map-placeholders.py [--dry-run] [--closing] <prefix, as in 204>: the merge script misses bare placeholders in the
# CHANGELOGs, modeling/ and code comments. Only on a line that says "decision" and, in code, only in its comment: a number
# in a data table can match a placeholder. Run from the repository root, after renumber.pl.
#
# The mapping is the numbering history's (decision-map.txt, then decision-map.d/*.txt, latest last), for the keys that
# start with <prefix>, applied as renumber.pl applies it: only keys of 5000 or more whose latest mapping is a real
# heading in the tree. Placeholders are reused across units, so a key that is also a placeholder heading in the tree
# (a heading "N. ", N >= 5000, in kernel/docs/decisions.md or decisions.d/) would make that lane's placeholder an old
# decision: it refuses (exit 2, naming each, writing nothing). decisions.md, the record, which quotes old placeholders as
# history, is not rewritten: its lines holding one are printed, LOOK.
#   --dry-run  prints what it would change, writes nothing
#   --closing  maps instead the closing references pr-unit.sh asks for: occt-defects.md's table rows ending in numbers
#              and the CHANGELOGs' lines ending "N)."
import glob, re, subprocess, sys

THRESHOLD = 5000
args = [a for a in sys.argv[1:] if not a.startswith('--')]
flags = {a for a in sys.argv[1:] if a.startswith('--')}
if len(args) != 1 or not args[0].isdigit() or flags - {'--dry-run', '--closing'}:
    sys.exit('usage: map-placeholders.py [--dry-run] [--closing] <prefix>')
prefix = args[0]
dry = '--dry-run' in flags
sys.stdout.reconfigure(encoding='utf-8', errors='replace')
sys.stderr.reconfigure(encoding='utf-8', errors='replace')

# Every heading in the tree
headings = {}
for f in ['kernel/docs/decisions.md'] + sorted(g.replace('\\', '/') for g in glob.glob('kernel/docs/decisions.d/*.md')):
    try:
        with open(f, encoding='utf-8') as h:
            for i, l in enumerate(h, 1):
                m = re.match(r'(\d+)\. ', l)
                if m:
                    headings.setdefault(int(m.group(1)), f'{f}:{i}')
    except FileNotFoundError:
        pass

history, where = {}, {}
for f in ['kernel/tools/merge/decision-map.txt'] + sorted(glob.glob('kernel/tools/merge/decision-map.d/*.txt'), key=lambda x: int(re.search(r'(\d+)\.txt$', x).group(1))):
    for i, l in enumerate(open(f, encoding='utf-8'), 1):
        m = re.match(r'(\d+) (\d+)\s*$', l)
        if m and m.group(1).startswith(prefix):
            history[m.group(1)], where[m.group(1)] = m.group(2), f'{f}:{i}'

errors = [f'placeholder {k} ({headings[int(k)]}) is a key in the numbering history ({where[k]}: {k} -> {v}): its bare '
          f'mentions would become decision {v}; give it a number the history lacks (renumber.pl refuses it too)'
          for k, v in sorted(history.items(), key=lambda kv: int(kv[0])) if int(k) >= THRESHOLD and int(k) in headings]
if errors:
    print('map-placeholders.py: REFUSED, nothing written:', file=sys.stderr)
    for e in errors:
        print('  ' + e, file=sys.stderr)
    sys.exit(2)
mapping = {k: v for k, v in history.items() if int(k) >= THRESHOLD and int(v) < THRESHOLD and int(v) in headings}
if not mapping:
    print(f'no numbered decision in the history for prefix {prefix}')
    sys.exit(0)
number = re.compile(rf'(?<![\d.])({"|".join(sorted(mapping, key=len, reverse=True))})(?![\d.]*\d)')


def write(p, lines, changed):
    if changed:
        if not dry:
            open(p, 'w', encoding='utf-8', newline='').write('\n'.join(lines))
        print(('WOULD ' if dry else '') + p, changed)


if '--closing' in flags:
    for p, pat in [('kernel/docs/occt-defects.md', r'\| [\d, to]+ \|\s*$'), ('kernel/CHANGELOG.md', r'\d\)\.\s*$'), ('modeling/CHANGELOG.md', r'\d\)\.\s*$')]:
        lines = open(p, encoding='utf-8', newline='').read().split('\n')
        changed = 0
        for i, l in enumerate(lines):
            if number.search(l) and re.search(pat, l):
                lines[i], n = number.subn(lambda m: mapping[m.group(1)], l)
                changed += n
        write(p, lines, changed)
    sys.exit(0)

paths = subprocess.run(['git', 'grep', '-IlE', rf'\b({"|".join(mapping)})\b', '--', 'kernel/CHANGELOG.md', 'modeling/CHANGELOG.md', 'modeling/docs', 'modeling/tests', 'modeling/src', 'kernel/tests', 'kernel/src', 'kernel/tools/*.cs', 'kernel/docs/*.md', 'kernel/docs/decisions.d', 'kernel/changelog.d', 'modeling/changelog.d', 'sketching', 'kernel/README.md', 'modeling/README.md', 'README.md', ':!kernel/docs/benchmarks'],
                       capture_output=True, text=True).stdout.split()
for p in paths:
    code = p.endswith('.cs')
    record = p == 'kernel/docs/decisions.md'
    try:
        lines = open(p, encoding='utf-8', newline='').read().split('\n')
    except UnicodeDecodeError:
        print('SKIP', p, '(not UTF-8)')
        continue
    changed = 0
    for i, line in enumerate(lines):
        if 'ecision' not in line or record:
            if not code and number.search(line):
                print('LOOK', p, i + 1, line[:110])
            continue
        head, sep, tail = line.partition('//') if code else ('', '', line)
        new, n = number.subn(lambda m: mapping[m.group(1)], tail)
        if n:
            lines[i] = head + sep + new
            changed += n
    write(p, lines, changed)
