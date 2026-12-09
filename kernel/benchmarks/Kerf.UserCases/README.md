# Users' cases

Parts shaped like users', each with a fixed result, so a release can't be slower on them, or change their answer,
without anyone noticing (unit 13C, decision 2015). 0.4.0 shipped two slowdowns a user's agent found on the first day,
which the rig had no part shaped like.

| Case | What | From |
|---|---|---|
| `fuse-boss` | a screw boss (a cylinder, r 3, 5.5 long) fused onto an enclosure's door; the fuse and its volume timed | the agent's report on 0.4.0: 18 ms on 0.3.0, 86 ms on 0.4.0 |
| `fuse-detent` | a 1.5 x 0.5 x 1.5 bump fused onto a slanted facet of the door | the same: 59 and 225 ms |
| `chamfer-guide-box` | the guide's box (40 x 30 x 30, its vertical edges filleted 1.7), its top's 8 edges chamfered 1.4 | the guide; the plain chamfer beside the next |
| `collapse-guide-box` | the same edges chamfered 3 with `TightCorners.Collapse` | the agent's second report: 256 ms against 3 ms |
| `chamfer-housing` | a coil housing's section extruded, the 20 edges round its end chamfered 1.4 | the enclosure's housing |
| `collapse-housing` | the same edges chamfered 3 with `TightCorners.Collapse` | the same report: 428 ms against 7 ms |
| `enclosure` | the blade bumper's enclosure built whole: 13 printed parts, a print aid and 34 placed components, 48 shapes | `enclosure/`, with the owner's permission (decision 2008) |
| `enclosure-v0.16` | the same enclosure at v0.16 (9 November 2026), laid out for three shaft sizes, built whole for a 35 mm shaft: 48 shapes | `enclosure-v0.16/`, the same permission (unit 14D) |
| `shaft-gauge` | Renegade's rowing blade shaft gauges, all three sizes: a rounded hexagon with six U-shaped cutouts, their mouths filleted, every rim chamfered (96 edges), the sizes engraved one Boolean each; each size's blank and gauge, 6 shapes, all fillet results | `shaft-gauge/`, the owner's permission (decision 2145, unit 15D) |

Each case's result is every shape's volume (to 1e-6 relative), validity and face count, or the failure it returned;
`Expected.cs` holds them, written by the program's `expected` mode. A change that moves one is a bug, or a fix with a
decision that says why, which rewrites `Expected.cs`.

The STEP files in `data/` are the operands the agent saved from the enclosure model just before each fuse, and the
housing's section extruded (`housing-prism.step`). The agent's scripts timed the same operations, warm, on 0.3.0, 0.4.0
and native OCCT through build123d.

## Who runs them

- **The release check**, `tools/release-check.ps1`: the last release's packages from nuget.org against the candidate,
  warm, interleaved, median of 9; a case more than 20% slower, or with a different result, stops the release
  (docs/performance.md, "The release check").
- **The rig**, `tools/bench.ps1`: the `user-cases` suite, group `user cases`, a time, the bytes allocated and the
  result for each.
- **Their test**, `UserCasesTests` in Kerf.Modeling.Tests: the program's `check` in a process of its own, each case
  twice from the same operands, against its fixed result on the tree.

## Versions

The same source builds against this tree (by default) or a released version's packages (`-p:KerfPackageVersion=0.3.0`).
A case that uses a later API is compiled only from the version that has it, by the symbols the project file defines
(`KERF_0_4_OR_LATER`): before 0.4.0 the collapsing chamfers run without `TightCorners`, which those versions refuse, and
neither enclosure is built (the release check says it has no baseline); before 0.5.0, which
brought text, the shaft gauges aren't either (`KERF_0_5_OR_LATER`). The v0.16 enclosure is a library of its own
(`enclosure-v0.16/Kerf.UserCases.EnclosureV016.csproj`), referred to by the alias `v016`, as its types have the v0.11
model's names; it builds against the same Kerf as the cases.

When a release changes an API the cases use, the cases here are changed to the new API, and nothing more: the release
check builds the last release's side from these files as they were at its tag (`v0.10.0`, say), written for its API,
and the candidate's from the tree (decision 48001). So a change here keeps every case's name, description, data and
numbers, or the check refuses until it's named: a new case with `-Added`, a dropped one with `-Removed`, and changed
inputs with `-InputsChanged`. The tags before 0.5.0 don't hold the cases; a check against one of those releases names,
with `-LastSource`, a commit whose cases build against it by the symbols above (v0.5.0's, say).

By hand, from the kernel folder: `dotnet run -c Release --project benchmarks/Kerf.UserCases -- check` runs each once
against its fixed result; `Program.cs` lists the other modes.
