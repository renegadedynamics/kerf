#!/bin/bash
# stack-prs.sh <pr:row> <pr:row> ... (PUSH=1 to push): makes each PR's branch contain the one before it (the first contains origin/main), so that
# merged in order none conflicts. The docs that are only appended to keep the earlier side first; the plan's rows keep
# the earlier side's rows with this branch's own row. Works in a worktree of its own, $KERF_WORK/wt-stack (README.md),
# detached, made from the repository holding this script if it isn't there. A <pr> that isn't a number is taken as a
# branch name on origin, without asking GitHub.
S="$(cd "$(dirname "$0")" && pwd)"
top="$(git -C "$S" rev-parse --show-toplevel)" || exit 1
main="$(dirname "$(git -C "$S" rev-parse --path-format=absolute --git-common-dir)")"
W="${KERF_WORK:-$(dirname "$main")/kerf-work}"
for PY in python python3 ''; do [ -n "$PY" ] && "$PY" -c '' 2> /dev/null && break; done
[ -n "$PY" ] || { echo "Stopping: no python"; exit 1; }
cd "$top" || exit 1
git fetch -q origin || exit 1
if [ ! -d "$W/wt-stack" ]; then
  mkdir -p "$W" && git worktree add -q --detach "$W/wt-stack" origin/main || exit 1
  # the OCCT source and test data, shared with the main checkout as the other worktrees share them
  if [ -d "$main/kernel/.deps" ] && [ ! -e "$W/wt-stack/kernel/.deps" ]; then
    case "$(uname -s)" in
      MINGW*|MSYS*|CYGWIN*) powershell -NoProfile -Command "New-Item -ItemType Junction -Path '$(cygpath -w "$W/wt-stack/kernel/.deps")' -Target '$(cygpath -w "$main/kernel/.deps")' | Out-Null" ;;
      *) ln -s "$main/kernel/.deps" "$W/wt-stack/kernel/.deps" ;;
    esac
  fi
fi
cd "$W/wt-stack" || exit 1
plans() { git show "$1:kernel/docs/" 2> /dev/null | grep -E '^phase[0-9]+-plan\.md$' | while read -r f; do git show "$1:kernel/docs/$f"; done; }
prev=origin/main; pn=main
for arg in "$@"; do
  pr=${arg%%:*}; row=${arg#*:}
  case "$pr" in
    *[!0-9]*) b=$pr; git rev-parse -q --verify "origin/$b" > /dev/null || { echo "$b: no such branch on origin"; exit 1; } ;;
    *) b=$(gh pr view "$pr" --json headRefName -q .headRefName) || exit 1 ;;
  esac
  git checkout -q --detach "origin/$b" || exit 1
  if git merge-base --is-ancestor "$prev" HEAD; then echo "#$pr $b: already contains $pn"; prev=$(git rev-parse HEAD); pn=$b; continue; fi
  if ! git merge "$prev" --no-commit > /dev/null 2>&1; then
    OWNROW="$row" "$PY" - <<'PY'
import glob, os, re, subprocess
CONFLICT = r'<<<<<<< HEAD\r?\n(.*?)=======\r?\n(.*?)>>>>>>> [^\r\n]*\r?\n'
for p in ['kernel/docs/decisions.md', 'kernel/docs/occt-issues.md', 'kernel/docs/state.md', 'kernel/CHANGELOG.md', 'modeling/CHANGELOG.md',
          'kernel/docs/performance.md', 'kernel/tools/merge/decision-map.txt', 'kernel/docs/occt-defects.md']:
    try:
        s = open(p, encoding='utf-8', newline='').read()
    except OSError:
        continue
    if '<<<<<<<' not in s:
        continue
    nl = '\r\n' if '\r\n' in s else '\n'
    s = re.sub(CONFLICT, lambda m: m.group(2).rstrip('\r\n') + nl + m.group(1).lstrip('\r\n'), s, flags=re.S)
    if '<<<<<<<' not in s:
        open(p, 'w', encoding='utf-8', newline='').write(s)
        subprocess.check_call(['git', 'add', p])
own = os.environ.get('OWNROW')
for p in sorted(glob.glob('kernel/docs/phase*-plan.md')):
    s = open(p, encoding='utf-8', newline='').read()
    if not own or '<<<<<<<' not in s:
        continue
    start = f'| **{own}**'
    def rows(m):
        ours = [l for l in re.findall(r'[^\n]*\n', m.group(1)) if l.startswith(start)]
        theirs = re.findall(r'[^\n]*\n', m.group(2))
        if not all(l.startswith('|') for l in ours + theirs):
            return m.group(0)
        if not ours:
            return ''.join(theirs)
        if any(l.startswith(start) for l in theirs):
            return ''.join(ours[0] if l.startswith(start) else l for l in theirs)
        # a row this branch adds: after the row it follows here, or at the block's end
        everything = re.findall(r'[^\n]*\n', m.group(1))
        i = next(k for k, l in enumerate(everything) if l.startswith(start))
        label = lambda l: l.split('**')[1] if l.count('**') >= 2 else None
        before = label(everything[i - 1]) if i > 0 else None
        at = next((k + 1 for k, l in enumerate(theirs) if before and label(l) == before), len(theirs))
        return ''.join(theirs[:at] + [ours[0]] + theirs[at:])
    s = re.sub(CONFLICT, rows, s, flags=re.S)
    if '<<<<<<<' not in s:
        open(p, 'w', encoding='utf-8', newline='').write(s)
        subprocess.check_call(['git', 'add', p])
PY
    if git status --short | grep -qE '^(UU|AA|DU|UD)'; then
      echo "#$pr $b: STILL CONFLICTED with $prev (row '$row'):"; git status --short | grep -E '^(UU|AA|DU|UD)'; git merge --abort; exit 1
    fi
  fi
  git commit -q -m "Merge $pn into $b, so the PRs merge in order without conflicts

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>" || exit 1
  # every decision number once only
  d=$(cat kernel/docs/decisions.md kernel/docs/decisions.d/*.md 2>/dev/null | grep -oE '^[0-9]+\. ' | sort | uniq -d | head -3 | tr '\n' ' ')
  [ -z "$d" ] || { echo "#$pr $b: duplicate decisions $d"; exit 1; }
  grep -q '<<<<<<<' kernel/docs/*.md kernel/CHANGELOG.md modeling/CHANGELOG.md && { echo "#$pr: markers left"; exit 1; }
  # this branch's own row as on its branch
  [ "$(plans HEAD | grep -F "| **$row**")" = "$(plans "origin/$b" | grep -F "| **$row**")" ] || { echo "#$pr $b: row $row not as on its branch"; exit 1; }
  if [ "$PUSH" = 1 ]; then git push -q origin "HEAD:refs/heads/$b" || exit 1; fi
  echo "#$pr $b: merged $pn (own row $row), $( [ "$PUSH" = 1 ] && echo pushed || echo dry) $(git rev-parse --short HEAD)"
  prev=$(git rev-parse HEAD); pn=$b
done
