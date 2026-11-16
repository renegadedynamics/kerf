# resolve-append.py <files...>: resolves merge conflicts in append-only files by keeping the merged-in (earlier) side
# first, then this branch's lines, as stack-prs.sh does. Leaves a file alone if a conflict isn't plain text blocks.
import re, subprocess, sys

CONFLICT = r'<<<<<<< HEAD\r?\n(.*?)=======\r?\n(.*?)>>>>>>> [^\r\n]*\r?\n'
for p in sys.argv[1:]:
    s = open(p, encoding='utf-8', newline='').read()
    if '<<<<<<<' not in s:
        continue
    nl = '\r\n' if '\r\n' in s else '\n'
    def keep(m):
        theirs, ours = m.group(2), m.group(1)
        return theirs.rstrip('\r\n') + nl + ours.lstrip('\r\n') if theirs.strip() and ours.strip() else theirs + ours
    s = re.sub(CONFLICT, keep, s, flags=re.S)
    if '<<<<<<<' in s:
        print(f'{p}: still conflicted')
        continue
    open(p, 'w', encoding='utf-8', newline='').write(s)
    subprocess.check_call(['git', 'add', p])
    print(f'{p}: resolved')
