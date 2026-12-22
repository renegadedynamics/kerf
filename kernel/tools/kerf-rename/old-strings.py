# old-strings.py - finds what the 0.11.0 recipes can't see because it is text, not code: diagnostic codes compared as
# strings, and C# held in string literals (code a program writes out, such as Swarf's exported programs). The compiler
# passes both, so they show only at run time (SWA, 9 December 2026: 47 codes changed their value, and about 300 compile
# errors came from exported code once its tests compiled it).
#
#   python kernel/tools/kerf-rename/old-strings.py codes <tsv> <root> [--apply]
#   python kernel/tools/kerf-rename/old-strings.py names <tsv-folder> <root> [--all] [--skip=Name,Name]
#
# codes: every string literal in the .cs files under <root> (and every line of its .json, .md, .txt, .resx, .xaml and
#   .axaml files) holding a code that one of 0.11.0.tsv's `code` rows changed (`engine.fault` is `kerf.engine-fault`,
#   `meshing.*` is `mesh.*`). A literal that is exactly an old code is rewritten with --apply; anything else (a code inside
#   a longer text, a prefix such as "meshing." or "meshing.*", a code in a data file) is listed for hand work. Read the
#   list before applying: a code kept in a saved file must still be read in its old form.
# names: every string literal in the .cs files under <root> that looks like C# (holds a call, a `new`, a `;` or a `=>`)
#   and names a type or member that 0.11.0's tables renamed, merged, removed or rewrote (0.11.0.tsv, 0.11.0-twins.tsv and
#   0.11.0-factories.tsv in <tsv-folder>), with what it became. Listed, never changed: the text may be data (a selector
#   saved in a file) rather than code. --all lists literals that don't look like C# too. The ANG unit's angles can't be
#   found by name: every angle a literal gives Kerf must be written Angle.FromDegrees(…) by hand. --skip leaves names out
#   (Swarf's own selector text says Axis.Z and GeomType.Plane, which it translates for C# output: --skip=Axis,GeomType).
#
# Interpolation holes are code, not literal text: they are skipped here (the recipes rewrite them), as are comments.
import os
import re
import sys

TEXT_FILES = ('.json', '.md', '.txt', '.resx', '.xaml', '.axaml')
SKIP_DIRS = {'bin', 'obj', '.git', '.vs', 'node_modules', '.claude'}


def segments(text):
    """Yields (start, end) of each piece of string literal text in C# source, interpolation holes and comments left out."""
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if text.startswith('//', i):
            i = text.find('\n', i)
            i = n if i < 0 else i
            continue
        if text.startswith('/*', i):
            j = text.find('*/', i + 2)
            i = n if j < 0 else j + 2
            continue
        if c == "'":
            j = i + 1
            while j < n and text[j] != "'":
                j += 2 if text[j] == '\\' else 1
            i = j + 1
            continue
        m = re.match(r'(\$+)?(@)?(\$+)?("{3,}|")', text[i:i + 12])
        if m and (i == 0 or not (text[i - 1].isalnum() or text[i - 1] == '_')):
            dollars = len(m.group(1) or m.group(3) or '')
            verbatim = bool(m.group(2))
            quotes = m.group(4)
            raw = len(quotes) >= 3
            j = i + m.end()
            start = j
            hole = '{' * max(dollars, 1)
            while j < n:
                if raw and text.startswith(quotes, j):
                    break
                if not raw and text[j] == '"':
                    if verbatim and text.startswith('""', j):
                        j += 2
                        continue
                    break
                if not raw and not verbatim and text[j] == '\\':
                    j += 2
                    continue
                if dollars and not raw and text.startswith('{{', j):
                    j += 2
                    continue
                if dollars and text.startswith(hole, j):
                    yield start, j
                    k, depth = j + len(hole), 1
                    while k < n and depth:
                        if text[k] == '"':
                            k2 = text.find('"', k + 1)
                            k = k2 + 1 if k2 >= 0 else n
                            continue
                        depth += {'{': 1, '}': -1}.get(text[k], 0)
                        k += 1
                    j = start = k
                    continue
                j += 1
            yield start, j
            i = j + (len(quotes) if raw else 1)
            continue
        i += 1


def files(root, extensions):
    for folder, dirs, names in os.walk(root):
        dirs[:] = [d for d in dirs if d not in SKIP_DIRS]
        for name in names:
            if name.endswith(extensions):
                yield os.path.join(folder, name)


def read(path):
    raw = open(path, 'rb').read()
    return raw, raw.decode('utf-8-sig', errors='replace')


def rows(path, kinds):
    for line in open(path, encoding='utf-8-sig'):
        f = line.rstrip('\r\n').split('\t')
        if len(f) >= 3 and f[0] in kinds:
            yield f


def line_of(text, at):
    return text.count('\n', 0, at) + 1


def codes(tsv, root, apply):
    renamed = {old: new for _, old, new, *_ in rows(tsv, {'code'})}
    # A prefix every changed code of it moved from, to one new prefix (meshing. -> mesh.): listed where a literal holds it
    prefixes = {}
    for old, new in renamed.items():
        o, n = old.split('.', 1), new.split('.', 1)
        if len(o) == 2 and len(n) == 2 and o[1] == n[1] and o[0] != n[0]:
            prefixes.setdefault(o[0] + '.', set()).add(n[0] + '.')
    exact = re.compile(r'(?<![\w.-])(' + '|'.join(re.escape(k) for k in sorted(renamed, key=len, reverse=True)) + r')(?![\w-])')
    # The whole literal: "meshing." (a StartsWith) or "meshing.*" (a pattern); prose ending "the text." is no prefix
    prefix = re.compile(r'^(' + '|'.join(re.escape(p) for p in prefixes) + r')\*?$') if prefixes else None
    found = applied = 0
    for path in files(root, ('.cs',)):
        raw, text = read(path)
        edits = []
        for s, e in segments(text):
            piece = text[s:e]
            if piece in renamed:
                found += 1
                print(f'{path}:{line_of(text, s)}: "{piece}" is "{renamed[piece]}"{" (rewritten)" if apply else ""}')
                edits.append((s, e, renamed[piece]))
                continue
            for m in exact.finditer(piece):
                found += 1
                print(f'{path}:{line_of(text, s)}: "{m.group(1)}" is "{renamed[m.group(1)]}", inside a longer text: by hand: "{piece[:100]}"')
            if prefix:
                for m in prefix.finditer(piece):
                    found += 1
                    print(f'{path}:{line_of(text, s)}: the prefix "{m.group(1)}" (codes of it became {", ".join(sorted(prefixes[m.group(1)]))}): '
                          f'by hand, as not every code may have moved: "{piece[:100]}"')
        if apply and edits:
            for s, e, new in sorted(edits, reverse=True):
                text = text[:s] + new + text[e:]
            bom = raw.startswith(b'\xef\xbb\xbf')
            with open(path, 'wb') as f:
                f.write((b'\xef\xbb\xbf' if bom else b'') + text.encode('utf-8'))
            applied += len(edits)
    for path in files(root, TEXT_FILES):
        _, text = read(path)
        for number, line in enumerate(text.splitlines(), 1):
            for m in exact.finditer(line):
                found += 1
                print(f'{path}:{number}: "{m.group(1)}" is "{renamed[m.group(1)]}" (a data or document file: by hand)')
    print(f'{found} found{f", {applied} rewritten" if apply else ""}', file=sys.stderr)


def names(folder, root, everything, skip=()):
    # Types (written Plane.XY, new Plane(…), Plane p) and members (written .XDir) apart: a type gone in 0.11.0 is listed
    # even where a member keeps its name (GeometryKind.Plane), and a member gone even where a type has its name
    olds = {'type': {}, 'member': {}}

    def add(what, old, row):
        parts = re.sub(r'\(.*$', '', old).split('.')
        if what == 'member' and len(parts) >= 2 and parts[-1] == parts[-2]:
            what = 'type'                                                    # a constructor: the type's name
        if len(parts[-1]) >= 4 and parts[-1][0].isupper():
            olds[what].setdefault(parts[-1], set()).add(row)

    current = {'type': set(), 'member': set()}
    for kind, old, new, *_ in rows(os.path.join(folder, '0.11.0.tsv'), {'type', 'member', 'enum-member', 'merge-type', 'remove'}):
        add('type' if kind in ('type', 'merge-type') else 'member', old, f'{kind} {old} -> {new[:70]}')
        if kind in ('type', 'merge-type'):
            current['type'].add(new.split('.')[-1])
        elif kind in ('member', 'enum-member'):
            current['member'].add(new.split('(')[0].split('.')[-1])
    for name in ('0.11.0-twins.tsv', '0.11.0-factories.tsv'):
        path = os.path.join(folder, name)
        if os.path.exists(path):
            for kind, old, new, *_ in rows(path, {'type', 'member'}):
                if new != 'KEEP':
                    add(kind, old, f'{name}: {old} -> {new[:70]}')
    # A name 0.11.0 still has (a rename's new name, or a name in its public API: UnifyOptions.Edges went, Shape.Edges()
    # stays) is left out, or every use of it would be listed; the API is read from the public-api.txt files of the Kerf
    # checkout the tables are in
    repository = os.path.normpath(os.path.join(folder, '..', '..', '..'))
    for api in ('kernel/docs/api/public-api.txt', 'modeling/docs/public-api.txt', 'sketching/docs/public-api.txt'):
        path = os.path.join(repository, api)
        if os.path.exists(path):
            for line in open(path, encoding='utf-8-sig'):
                if not line.startswith(' '):
                    current['type'].update(re.findall(r'(?:class|struct|enum|record|interface|delegate) [\w.]*?(\w+)(?=[<\s(]|$)', line))
                else:
                    current['member'].update(re.findall(r'\b(\w+)(?=(?:<[^>]*>)?\(| \{ get| =|,?$)', line.strip()))
    for what in olds:
        for name in current[what] | set(skip):
            olds[what].pop(name, None)
    patterns = {
        'type': re.compile(r'(?<![\w.])(' + '|'.join(sorted(olds['type'], key=len, reverse=True)) + r')\b(?=\s*[.(<\[]|\??\s+[A-Za-z_])'),
        'member': re.compile(r'\.(' + '|'.join(sorted(olds['member'], key=len, reverse=True)) + r')\b'),
    }
    looks_like_code = re.compile(r'[(;{]|=>|\bnew\s')
    hits = {}
    for path in files(root, ('.cs',)):
        _, text = read(path)
        for s, e in segments(text):
            piece = text[s:e]
            if not everything and not looks_like_code.search(piece):
                continue
            for what, pattern in patterns.items():
                for m in pattern.finditer(piece):
                    hits.setdefault((what, m.group(1)), []).append(f'{path}:{line_of(text, s + m.start())}')
    for (what, name), where in sorted(hits.items(), key=lambda h: h[0][1]):
        print(f'{name} ({what}): {len(where)} in string literals; {"; ".join(sorted(olds[what][name])[:3])}')
        for w in where:
            print(f'  {w}')
    print(f'{sum(len(w) for w in hits.values())} found, {len(hits)} names', file=sys.stderr)


def main():
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')
    args = sys.argv[1:]
    if len(args) >= 3 and args[0] == 'codes':
        codes(args[1], args[2], '--apply' in args[3:])
    elif len(args) >= 3 and args[0] == 'names':
        skip = next((a.split('=', 1)[1].split(',') for a in args[3:] if a.startswith('--skip=')), [])
        names(args[1], args[2], '--all' in args[3:], skip)
    else:
        print(__doc__ or open(__file__, encoding='utf-8').read().split('\nimport')[0], file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
