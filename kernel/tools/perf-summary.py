# perf-summary.py <words...>: the release bench runs side by side, rows whose group/case/metric contain any word.
# e.g. python kernel/tools/perf-summary.py Bento recalc     ('result' rows only when 'result' is one of the words)
# The releases and their runs are the lines of docs/benchmarks/releases.txt, oldest first.
import os, sys
B = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'benchmarks')
runs = []
for l in open(os.path.join(B, 'releases.txt'), encoding='utf-8'):
    c = l.split()
    if len(c) >= 2 and not l.startswith('#'):
        runs.append((c[0], os.path.join(B, c[1] + '.tsv')))
data = {}
for v, p in runs:
    d = {}
    for l in open(p, encoding='utf-8'):
        if l.startswith('#') or l.startswith('group'): continue
        c = l.rstrip('\r\n').split('\t')
        if len(c) >= 4: d[(c[0], c[1], c[2])] = c[3]
    data[v] = d
want = sys.argv[1:]
print(' ' * 71 + ' '.join(v.rjust(10) for v, _ in runs))
for k in sorted(set().union(*data.values())):
    if not any(w in ' | '.join(k) for w in want): continue
    if k[2] == 'result' and 'result' not in want: continue
    print(' | '.join(k)[:70].ljust(70), ' '.join(data[v].get(k, '-')[:10].rjust(10) for v, _ in runs))
