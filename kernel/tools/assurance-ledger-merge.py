#!/usr/bin/env python3
# The corpus audit gate's ledgers (decision 99301), rebuilt from what a full audit found: run the gated corpus tests with
# KERF_ASSURANCE_FULL=1 KERF_ASSURANCE_OUT=dir (and the reliability tests likewise), then
#
#   assurance-ledger-merge.py kernel/tests/Shared dir1 [dir2 ...]
#
# rewrites, from the found.tsv and skipped.tsv of each dir (the ledgers' comment lines kept):
#   assurance-understated.tsv  the edges of results Kerf made, "made", or kept from a read, "inherited" (the same case,
#                              middle and stated tolerance as an input row);
#   assurance-inputs.tsv       the edges file reads gave, "input";
#   assurance-skipped.tsv      each case's count of edges skipped, by the reason;
# one row a finding (an edge found twice in a run, read twice, is two rows), sorted as AssuranceGateTests expects, and prints the counts to pin in
# AssuranceGateTests. The ledgers only shrink: raising a pin is the reviewed step. Rebuild rather than edit by hand.
import os
import sys

HEADER = 'case\tcommand\tvariable\tedge\tx\ty\tz\tstated\tfound\tbasis\torigin'
SKIPPED_HEADER = 'case\treason\tcount'
# The commands that read a file: their results' edges are the file's
INPUTS = {'brestore', 'binrestore', 'restore', 'readbrep', 'readfile', 'stepread', 'testreadstep', 'ReadStep', 'XGetOneShape',
          'igesread', 'igesbrep', 'ReadIges', 'testreadiges', 'readstl', 'ReadGltf', 'ReadObj'}

shared = sys.argv[1]
dirs = sys.argv[2:]


def comments(name):
    path = os.path.join(shared, name)
    if not os.path.exists(path):
        return []
    return [l for l in open(path, encoding='utf-8').read().split('\n') if l.startswith('#')]


def same_middle(a, b):
    scale = max(1.0, max(abs(v) for v in a))
    return sum((x - y) ** 2 for x, y in zip(a, b)) ** 0.5 <= 1e-6 * scale


# One row a finding: an edge a case reads twice (the same file restored into the same variable again) is found twice, and
# rows match findings one to one, so it is two rows (the n-th finding of an edge in a run is its n-th row)
rows = {}
skipped = {}
for d in dirs:
    found = os.path.join(d, 'found.tsv')
    seen = {}
    for line in open(found, encoding='utf-8').read().split('\n') if os.path.exists(found) else []:
        if not line or line.startswith('#') or line.startswith('case\t'):
            continue
        cells = line.split('\t')[:10]
        if cells[8] == 'Infinity':
            continue  # nothing measured: the gate skips these
        middle = tuple(float(v) for v in cells[4:7])
        edge = (cells[0], cells[1], cells[2], cells[4], cells[5], cells[6])
        seen[edge] = seen.get(edge, 0) + 1
        rows[edge + (seen[edge],)] = (cells, middle)
    skips = os.path.join(d, 'skipped.tsv')
    for line in open(skips, encoding='utf-8').read().split('\n') if os.path.exists(skips) else []:
        if line and not line.startswith('case\t'):
            c, reason, n = line.split('\t')
            skipped[(c, reason)] = max(skipped.get((c, reason), 0), int(n))

inputs = [(cells, m) for cells, m in rows.values() if cells[1] in INPUTS]
out_made, out_inputs = [], []
for cells, middle in rows.values():
    if cells[1] in INPUTS:
        out_inputs.append(cells + ['input'])
        continue
    stated = float(cells[7])
    inherited = any(c[0] == cells[0] and abs(float(c[7]) - stated) <= 1e-9 * max(stated, 1e-300) and same_middle(m, middle)
                    for c, m in inputs)
    out_made.append(cells + ['inherited' if inherited else 'made'])


def ordinal(cells):
    u = lambda s: s.encode('utf-16-be')
    return (u(cells[0]), u(cells[2]), int(cells[3]), u(cells[1]))


def write(name, header, lines):
    kept = comments(name)  # read before the file is opened for writing
    with open(os.path.join(shared, name), 'w', encoding='utf-8', newline='\n') as out:
        out.write('\n'.join(kept + [header] + lines) + '\n')


write('assurance-understated.tsv', HEADER, ['\t'.join(c) for c in sorted(out_made, key=ordinal)])
write('assurance-inputs.tsv', HEADER, ['\t'.join(c) for c in sorted(out_inputs, key=ordinal)])
write('assurance-skipped.tsv', SKIPPED_HEADER,
      [f'{c}\t{r}\t{n}' for (c, r), n in sorted(skipped.items(), key=lambda kv: (kv[0][0].encode('utf-16-be'), kv[0][1].encode('utf-16-be')))])
made = sum(1 for c in out_made if c[10] == 'made')
print(f'made {made}, inherited {len(out_made) - made}, inputs {len(out_inputs)}, skipped pins {len(skipped)}')
