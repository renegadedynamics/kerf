#!/usr/bin/env python3
# The corpus audit gate's ledger (decision 99301): merges the found.tsv files a run wrote (KERF_ASSURANCE_OUT=dir; with
# KERF_ASSURANCE_FULL=1 for a complete audit) into kernel/tests/Shared/assurance-understated.tsv, one row an edge
# (case, command, variable, edge), sorted as AssuranceGateTests expects, and prints the row count to pin in AssuranceGateTests.
# Rows only enter the ledger in view of a review: the ledger only shrinks, so raising its pin is the reviewed step.
# Usage: assurance-ledger-merge.py kernel/tests/Shared/assurance-understated.tsv run1/found.tsv [run2/found.tsv ...]
import sys

HEADER = 'case\tcommand\tvariable\tedge\tx\ty\tz\tstated\tfound\tbasis'

ledger = sys.argv[1]
text = open(ledger, encoding='utf-8').read().split('\n')
comments = [l for l in text if l.startswith('#')]
rows = {}
for path in [ledger] + sys.argv[2:]:
    for line in open(path, encoding='utf-8').read().split('\n'):
        if not line or line.startswith('#') or line == HEADER:
            continue
        cells = line.split('\t')
        if cells[8] == 'Infinity':
            continue  # nothing measured: the gate skips these
        rows[(cells[0], cells[2], int(cells[3]), cells[1])] = line


def ordinal(key):
    return (key[0].encode('utf-16-be'), key[1].encode('utf-16-be'), key[2], key[3].encode('utf-16-be'))


with open(ledger, 'w', encoding='utf-8', newline='\n') as out:
    out.write('\n'.join(comments + [HEADER] + [rows[k] for k in sorted(rows, key=ordinal)]) + '\n')
print(len(rows))
