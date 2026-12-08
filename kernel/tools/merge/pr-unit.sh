#!/bin/bash
# pr-unit.sh <worktree> <branch> <placeholder prefix, as in 298> "<PR title>" <PR body file> [plan row, as in 15U]
# The owner's workflow from 11 November 2026: the branch is made ready and pushed, and a PR opened; the owner merges.
# 1. merges origin/main into the branch, keeping both sides of the docs that are only appended to, and the plan's rows;
# 2. numbers the branch's decisions after the highest on origin/main and on every other open PR's branch;
# 3. runs the suites the branch's change against origin/main can affect (choose-suites.pl);
# 4. pushes the branch and opens the PR (or says the PR exists, if one does).
# NOPR=1 stops after step 3. Stops at the first step that fails, leaving the worktree as it is.
# <worktree> is a folder (absolute, or relative to where this is called) or the name of one in $KERF_WORK; the body
# file is relative to where this is called. KERF_WORK (README.md) also holds the test log, pr-<worktree>-test.log.
S="$(cd "$(dirname "$0")" && pwd)"
main="$(dirname "$(git -C "$S" rev-parse --path-format=absolute --git-common-dir)")" || exit 1
W="${KERF_WORK:-$(dirname "$main")/kerf-work}"
for PY in python python3 ''; do [ -n "$PY" ] && "$PY" -c '' 2> /dev/null && break; done
[ -n "$PY" ] || { echo "Stopping: no python"; exit 1; }
wt=$1; branch=$2; prefix=$3; title=$4; body=$5; export OWNROW=$6
here="$PWD"
if [ -d "$wt" ]; then dir="$(cd "$wt" && pwd)"; else dir="$W/$wt"; fi
case "$body" in ''|/*|[A-Za-z]:[\\/]*) ;; *) body="$here/$body" ;; esac
[ -z "$body" ] && [ "${NOPR:-0}" != 1 ] && { echo "Stopping: no PR body file given"; exit 1; }
[ -z "$body" ] || [ -f "$body" ] || { echo "Stopping: no PR body file $body"; exit 1; }
cd "$dir" || exit 1
name="$(basename "$dir")"
[ "$(git rev-parse --abbrev-ref HEAD)" = "$branch" ] || { echo "Stopping: $dir is not on $branch"; exit 1; }
[ -z "$(git status --porcelain --untracked-files=no)" ] || { echo "Stopping: $dir has uncommitted changes"; git status --short | head; exit 1; }
git fetch -q origin || exit 1

# 1. origin/main merged in
if ! git merge-base --is-ancestor origin/main HEAD; then
  if ! git merge origin/main --no-commit > /dev/null 2>&1; then
    "$PY" - <<'PY'
import glob, os, re, subprocess
CONFLICT = r'<<<<<<< HEAD\r?\n(.*?)=======\r?\n(.*?)>>>>>>> origin/main\r?\n'
for p in ['kernel/docs/decisions.md', 'kernel/docs/occt-issues.md', 'kernel/docs/state.md', 'kernel/CHANGELOG.md', 'modeling/CHANGELOG.md',
          'kernel/docs/performance.md', 'kernel/tools/merge/decision-map.txt', 'kernel/docs/occt-defects.md']:
    try:
        s = open(p, encoding='utf-8', newline='').read()
    except OSError:
        continue
    if '<<<<<<<' not in s:
        continue
    nl = '\r\n' if '\r\n' in s else '\n'
    s, n = re.subn(CONFLICT, lambda m: m.group(2).rstrip('\r\n') + nl + m.group(1).lstrip('\r\n'), s, flags=re.S)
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
      echo "STILL CONFLICTED (resolve, commit, run again):"; git status --short | grep -E '^(UU|AA|DU|UD)' | cut -c1-100; exit 1
    fi
  fi
  git commit -q -m "Merge origin/main into $branch

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>" || exit 1
fi

# 2. decisions numbered past origin/main's and the other open PRs'
floor=0
for ref in origin/main $(gh pr list --state open --json headRefName -q '.[].headRefName' | grep -vx "$branch" | sed 's#^#origin/#'); do
  m=$(git grep -h -oE '^[0-9]+\.' "$ref" -- kernel/docs/decisions.md 'kernel/docs/decisions.d/*.md' 2>/dev/null | tr -d . | awk '$1 < 5000' | sort -n | tail -1)
  [ -n "$m" ] && [ "$m" -gt "$floor" ] && floor=$m
done
echo "numbering after $floor"
perl kernel/tools/merge/renumber.pl kernel "$floor" || { echo "Stopping: renumber.pl refused (above); nothing committed for the numbering."; exit 1; }
"$PY" "$S/map-placeholders.py" "$prefix" | grep -v '^LOOK' | cut -c1-110
"$PY" - "$prefix" <<'PY'
import re, sys
prefix = sys.argv[1]
import glob
mapping = {}
for f in ['kernel/tools/merge/decision-map.txt'] + sorted(glob.glob('kernel/tools/merge/decision-map.d/*.txt'), key=lambda x: int(re.search(r'(\d+)\.txt$', x).group(1))):
    mapping.update(dict(l.split() for l in open(f, encoding='utf-8') if l.startswith(prefix)))
if mapping:
    number = re.compile(rf'(?<![\d.])({"|".join(mapping)})(?![\d.]*\d)')
    for p, pat in [('kernel/docs/occt-defects.md', r'\| [\d, to]+ \|\s*$'), ('kernel/CHANGELOG.md', r'\d\)\.\s*$'), ('modeling/CHANGELOG.md', r'\d\)\.\s*$')]:
        lines = open(p, encoding='utf-8', newline='').read().split('\n')
        changed = 0
        for i, l in enumerate(lines):
            if number.search(l) and re.search(pat, l):
                lines[i], n = number.subn(lambda m: mapping[m.group(1)], l)
                changed += n
        if changed:
            open(p, 'w', encoding='utf-8', newline='').write('\n'.join(lines))
PY
echo "--- placeholders left (check each):"
git grep -nE "\b${prefix}[0-9]{2}\b" -- '*.md' ':!kernel/docs/benchmarks' ':!kernel/tools/merge/decision-map.txt' ':!kernel/tools/merge/decision-map.d' | cut -c1-120 | head -8
# the numbering renumber.pl records in a new decision-map.d file is staged with the rest
git add -u; git add -A kernel/tools/merge/decision-map.d 2> /dev/null
if ! git diff --cached --quiet; then
  git commit -q -m "$branch: its decisions by their final numbers

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
fi

# 3. the suites the change can affect
choice=$(perl kernel/tools/merge/choose-suites.pl --base origin/main 2>&1) || { echo "$choice"; echo "Stopping: choose-suites.pl failed"; exit 3; }
echo "$choice" | cut -c1-160
mkdir -p "$W"; log="$W/pr-$name-test.log"
if echo "$choice" | grep -q '^ALL'; then
  dotnet test Kerf.slnx -c Release -nologo > "$log" 2>&1
else
  projects=$(echo "$choice" | awk -F'\t' '($1 == "TEST" && $3 == "-") || $1 == "BUILD" || $1 == "DEP" { print $2 }')
  : > "$log"
  if [ -n "$projects" ]; then
    mkdir -p kernel/obj; sln=kernel/obj/pr-unit-gate.slnx
    { echo '<Solution>'; for p in $projects; do echo "  <Project Path=\"../../$p\" />"; done; echo '</Solution>'; } > $sln
    # built first: dotnet test on a solution holding no test project restores it and builds nothing
    dotnet build $sln -c Release -nologo >> "$log" 2>&1 && dotnet test $sln -c Release --no-build -nologo >> "$log" 2>&1
    rm -f $sln
  fi
  while IFS=$'\t' read -r kind p filter why; do
    dotnet test "$p" -c Release -nologo --filter "$filter" >> "$log" 2>&1
  done < <(echo "$choice" | awk -F'\t' '$1 == "TEST" && $3 != "-"')
fi
grep -E "Passed!|Failed!|: error [A-Z]+[0-9]+|Test Run Failed|Test Run Aborted" "$log" | sed -E 's/\[([A-Za-z]:|\/).*//' | cut -c1-150
if grep -qE "Failed!|: error [A-Z]+[0-9]+|Test Run Failed|Test Run Aborted" "$log"; then echo "Stopping: build or tests failed ($log)"; exit 3; fi
[ "${NOPR:-0}" = 1 ] && { echo "NOPR: ready, not pushed"; exit 0; }

# 4. pushed, and the PR
git push -q -u origin "$branch" || exit 4
if gh pr view "$branch" --json url -q .url > /dev/null 2>&1; then
  echo "PR exists: $(gh pr view "$branch" --json url -q .url)"
else
  gh pr create --base main --head "$branch" --title "$title" --body-file "$body"
fi
