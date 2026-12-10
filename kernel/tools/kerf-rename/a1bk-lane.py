# a1bk-lane.py - brings code that calls the kernel's members which return a Result from 0.11 (unit A1b-K, decisions
# 42001 and 42002) up to them: where the build says such a call's value is used as the plain value it was, the call
# gets `.Value`, which throws on a failure (InvalidOperationException with the failure's code) as the member threw before
# (an ArithmeticException or InvalidOperationException then: a caller that caught those by type must read the Result
# instead, which this can't judge); `face.OuterWire` and `face.UVBounds` become `face.OuterWire().Value` and
# `face.UVBounds().Value`. Only lines the build flags are touched, round after round, until the build is clean or a round
# changes nothing; what is left is printed for hand work (TryGetCurveOnFace and TryGetCurveOnPlane, which are now
# CurveOnFace and CurveOnPlane returning Result<(Curve2D Curve, Interval Range)?>, are always hand work). In another
# repository, where R2 reaches the same build, a member read on a nullable Frame3D, Placement or Axis3D (R2's twins, now
# structs: `sketch.Frame!.Origin`) is written `sketch.Frame!.Value.Origin` too.
#
#   python kernel/tools/kerf-rename/a1bk-lane.py <project or solution> [extra dotnet build arguments...]
#
# Run it from the repository's root, on a tree that has merged A1b-K; Release, warnings as the projects set them.
import os
import re
import subprocess
import sys
import tempfile

METHODS = ['IntegrateVolume', 'IntegrateArea', 'IntegrateLength', 'CenterOfArea', 'Bounds', 'OrientedBounds', 'Intersect',
           'Classify', 'ClassifyPoint', 'ParameterAtLength', 'FilletRadiusBound', 'ChamferDistanceBound', 'OpenBoundaries',
           'ConnectEdges', 'ToShape', 'OrderedEdges', 'ToCurve', 'ToSurface', 'OuterWire', 'UVBounds']
PROPERTIES = ['OuterWire', 'UVBounds']
# What reads a Result already: a call followed by one of these is left alone
READ = ('.Value', '.TryGetValue', '.IsSuccess', '.IsFailure', '.Error', '.Diagnostics', '.Map(', '.Bind(', '.Select(',
        '.GetValueOrDefault', '.Match(', '.TryGetInvalid')
SUFFIX = '.Value'
FLAGGED = re.compile(r'^(?:\s*\d+>)?\s*(.+?\.cs)\((\d+),\d+\): error (CS\d+)')   # a parallel build's lines start '14>'


def close(line, open_at):
    depth = 0
    for k in range(open_at, len(line)):
        if line[k] == '(':
            depth += 1
        elif line[k] == ')':
            depth -= 1
            if depth == 0:
                return k
    return -1


def rewrite(line):
    for name in PROPERTIES:
        line = re.sub(r'\.' + name + r'\b(?!\s*\()', '.' + name + '()' + SUFFIX, line)
    out, i = '', 0
    for m in re.finditer(r'\.(' + '|'.join(METHODS) + r')\(', line):
        if m.start() < i:
            continue
        end = close(line, m.end() - 1)
        if end < 0 or line[end + 1:].startswith(READ + (SUFFIX,)):
            continue
        out += line[i:end + 1] + SUFFIX
        i = end + 1
    return out + line[i:]


def build(target, extra):
    # A command to run before each build, where builds share a machine (A1BK_BEFORE_BUILD, run by bash; a failure stops)
    if os.environ.get('A1BK_BEFORE_BUILD'):
        subprocess.run(['bash', '-c', os.environ['A1BK_BEFORE_BUILD']], check=True)
    # The errors are read from a file logger's log, never the console's: on Windows the console logger wraps long lines at
    # the console's width and prints each error twice, so the hand-work list came out cut short (SWA, 9 December 2026)
    fd, log = tempfile.mkstemp(suffix='.log', prefix='a1bk-errors-')
    os.close(fd)
    try:
        subprocess.run(['dotnet', 'build', target, '-c', 'Release', '-nologo', '-v', 'q', '-nodeReuse:false', '-tl:off',
                        '-fl', f'-flp:LogFile={log};ErrorsOnly;Encoding=UTF-8;ForceNoAlign', *extra],
                       capture_output=True, text=True, encoding='utf-8', errors='replace')
        with open(log, encoding='utf-8-sig', errors='replace') as f:
            lines = f.read().splitlines()
    finally:
        os.remove(log)
    flagged = {}
    for text in lines:
        m = FLAGGED.match(text.strip())
        if m:
            flagged.setdefault(m.group(1), {}).setdefault(int(m.group(2)), re.sub(r'^\d+>', '', re.sub(r' \[[^\]]*\]$', '', text.strip())))
    return flagged


def main():
    global SUFFIX
    # The hand-work list holds paths and compiler messages: UTF-8 whatever the console's code page (Windows' cp1252 stopped
    # the printout at the first character it lacked)
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')
    args = sys.argv[1:]
    if '--read' in args:
        # what reads the value instead of `.Value`: Kerf.Modeling's own code uses `.ValueOrFailure()`, which throws the
        # failure as the kernel's exception was, for the operation round it to say in context
        i = args.index('--read')
        SUFFIX = args[i + 1]
        del args[i:i + 2]
    target, extra = args[0], args[1:]
    for round_ in range(1, 20):
        flagged = build(target, extra)
        if not flagged:
            print(f'round {round_}: the build is clean')
            return 0
        changed = 0
        for path, lines in flagged.items():
            # Each file keeps its line ends, CRLF or LF (A1b-K review 1)
            with open(path, encoding='utf-8', newline='') as f:
                raw = f.read()
            ends = '\r\n' if '\r\n' in raw else '\n'
            src = raw.split(ends)
            for n, text in lines.items():
                # R2's twin classes that became structs (Frame3D, Placement, Axis3D): a member read on a nullable one
                # (`sketch.Frame!.Origin`, CS1061 at the member) is read through .Value, which throws on null as the
                # class's null did (SWA, 9 December 2026); in another repository R2 and A1b-K reach the same build
                nullable = re.search(r"error CS1061: '(?:Frame3D|Placement|Axis3D)\?' does not contain a definition for '\w+'", text)
                where = re.match(r'^.+?\.cs\(\d+,(\d+)\)', text)
                if nullable and where:
                    at = int(where.group(1)) - 1
                    line = src[n - 1]
                    if 0 < at < len(line) and line[at - 1] == '.' and not line[:at - 1].endswith('?'):
                        src[n - 1] = line[:at] + 'Value.' + line[at:]
                        changed += 1
                        continue
                new = rewrite(src[n - 1])
                if new != src[n - 1]:
                    src[n - 1] = new
                    changed += 1
                    continue
                # The value used here was taken further up: the variable at the error's column, where it was declared
                m = re.match(r'^.+?\.cs\(\d+,(\d+)\)', text)
                at = int(m.group(1)) - 1 if m else -1
                line = src[n - 1]
                if at > 0 and line[at - 1] == '.':
                    # a member of the value (CS1061 points at the member): the variable before the dot
                    before = re.search(r'(\w+)\s*$', line[:at - 1])
                    at = before.start(1) if before else -1
                name = re.match(r'\w+', line[at:]) if at >= 0 else None
                if not name:
                    continue
                declared = re.compile(r'\b(?:var|[\w.<>?\[\]]+)\s+' + re.escape(name.group(0)) + r'\s*=[^=>]|[(,]\s*(?:var\s+)?' + re.escape(name.group(0)) + r'\s*[,)].*=')
                for k in range(n - 2, max(-1, n - 120), -1):
                    if declared.search(src[k]):
                        new = rewrite(src[k])
                        if new != src[k]:
                            src[k] = new
                            changed += 1
                        break
            with open(path, 'w', encoding='utf-8', newline='') as f:
                f.write(ends.join(src))
        print(f'round {round_}: {sum(len(v) for v in flagged.values())} lines flagged, {changed} rewritten')
        if changed == 0:
            print('Left for hand work:')
            for lines in flagged.values():
                for text in lines.values():
                    print('  ' + text)
            print("Then read every .Value it wrote (README, 'Results'): .Value drops a success's warnings, and a failure's "
                  "InvalidOperationException carries no diagnostic (until ERR): where the warnings or the code matter, read "
                  "the Result instead. A project that failed stops the projects that reference it from compiling: do the "
                  "hand work above and run this again, until the build is clean (on Swarf, a second run took 200 more)")
            return 1
    return 1


if __name__ == '__main__':
    sys.exit(main())
