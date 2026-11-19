# The guide check

The user guide's examples, run on packed packages, as a user would run them: each with `dotnet run <file>.cs`, taking
Kerf from the packages alone. Run it on a release's packages before publishing them, and compare what each example
prints with the last release's. Needs bash (Git Bash on Windows) and the .NET SDK; `checkfiles.py` needs Python with
`ezdxf`.

- `examples/` holds the current examples, one file each, with `#:package Kerf.Modeling@<version>` (or
  `Kerf.Sketching`). The version written there doesn't matter: `run.sh` sets it to the packages'. `bracket`,
  `hexagon`, `rectangle`, `regions`, `rounded`, `slot`, `trouble`, `diagnose`, `sketch-ellipse`, `sketch-spline` and
  `sketch-projected` are section 10's constrained sketches (Kerf.Sketching); the rest take examples from the guide's
  other sections by topic (`tour`, `shapes`, `svg`, `text`, ...), and those releases added (`new`, `new070`). A release
  adds examples for what it adds to the guide.
- `expected/<release>/` holds what each printed on that release's packages (`<example>.out`, ending with its exit
  code), the last release's alone; earlier ones are in the history. A compiler warning's line there names the example's
  file without its folder.
- `expected/next/` holds what an example added since the last release printed on its branch's own build (the example
  run with `#:project` naming `sketching/src/Kerf.Sketching/Kerf.Sketching.csproj` or the modelling project in place of
  its `#:package`), for an example the last release's folder lacks; `run.sh` compares with it then. A release's `-s`
  saves every example with the rest, and the release deletes `next/` with the previous release's folder.
- The files the examples write (STEP, STL, SVG, DXF, PNG and the rest) and what they wrote to standard error aren't
  kept: `run.sh` makes them again, and `checkfiles.py` checks them.

## `run.sh [-o <folder>] [-v <version>] [-a <release> | -n] [-s] <package folder> [example ...]`

Runs the examples named (by name or file; all of `examples/` by default) on the packages in `<package folder>` (the
`.nupkg` files, as `kernel/tools/pack-nuget.ps1` or a release leaves them) and prints what each prints, then a summary:
`same`, `DIFFERS` (with the difference), `new` (no output for it in `expected/`) or `FAILED` (an exit code not 0).
It exits 1 if any example failed or differs.

- **Where:** each runs in `<folder>` (`-o`), by default `KERF_WORK/guide-check-<version>` (`KERF_WORK` is described
  in `kernel/tools/merge/README.md`), outside the repository so that no `Directory.Build.props` of Kerf's applies.
  It writes there the examples with their version set, each one's `.out` and `.err` and the files it makes, a
  `nuget.config` taking `Kerf.*` from the package folder alone and the rest from nuget.org, and the repository's
  `global.json`. Packages go to `<folder>/packages`, with Kerf's cleared first, so neither the machine's cache nor an
  earlier pack of the same version is used. Each example is built afresh (`--no-cache`), so its compiler warnings print
  each time.
- `-v` the packages' version, by default the one the folder's `Kerf.Modeling` or `Kerf.Sketching` `.nupkg` names.
- `-a` the release to compare with, by default the latest in `expected/`; `-n` compares with nothing.
- `-s` saves what each printed as `expected/<version>/`: a release does this, deletes the previous release's folder
  and commits both.

The comparison ignores line endings and the folder a compiler warning names.

```sh
bash modeling/tools/guide-check/run.sh ~/nuget/0.9.0                 # every example on 0.9.0's packages, against 0.8.0
bash modeling/tools/guide-check/run.sh -o /tmp/gc ~/nuget/0.9.0 tour slot
```

## `checkfiles.py <folder>`

Checks the files the examples wrote in a run's folder: each SVG parses as XML (its size, and whether it holds text),
each DXF opens and audits with `ezdxf` (its version, errors, layers, units and entities), each PNG's chunks have
good CRCs and its image data inflates to its size. Compare its output with the last release's run.
