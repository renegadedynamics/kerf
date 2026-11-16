# Phase 16 plan: towards 0.7.0

> **Agreed, 15 November 2026** (the owner). After 0.6.0 the focus moved to Swarf, the desktop and browser app on top of
> Kerf; Kerf changes when Swarf or real use needs it, and goes to 1.0 once Swarf and Bento both work well. Swarf's first
> requests (`swarf/docs/kerf-requests.md`, 15 November 2026) were reviewed and these units agreed for 0.7.0. The owner
> chose to detect browser threads at run time rather than ship a second target framework, added 16F and 16G for
> Swarf's requests 8 and 9 the same day, and capped browser threads at 4 for now.
>
> **0.7.0 prepared, 16 November 2026** (decision 2521), for the owner to publish. What's left is in "After 0.7.0"
> below; the constraint solver, Kerf.Sketching, is phase 17 (`phase17-plan.md`), on a version line of its own.

## The goal

Kerf runs everywhere Swarf does: Windows, Linux and macOS desktops, and the browser, precompiled (AOT) and with threads
where the browser has them. Two of Swarf's bugs are fixed, and a pick of several edges or faces gets one selector.

## Units

| Unit | What | Swarf request |
|---|---|---|
| **16A** | Packages that load on every platform: IL in `lib/net10.0`, the win-x64 ReadyToRun build in `runtimes/win-x64/lib/net10.0`; `global.json` pins the .NET 10 SDK | 1 |
| **16B** | Vectors and matrices stored in plain fields rather than `[InlineArray]`, which Mono's WebAssembly AOT compiler mishandles in shared generic code; a minimal repro for dotnet/runtime | 2 |
| **16C** | Kerf's parallel loops use threads in a browser that has them (`RuntimeFeature.IsMultithreadingSupported` on .NET 11, found at run time; a one-off check on .NET 10), and the calling thread does the work where it may not block | 3 |
| **16D** | A chamfer whose stripes are all set aside fails instead of throwing; no stripe is dropped silently; a chamfer that runs on to a vertex where its faces meet tangentially fails saying so | 4, 5 |
| **16E** | `Selector.For` for a set of picks, and its ranking by total cost, so an inner group costs more than an extra step | 6, 7 |
| **16F** | `MakeFace` fails when a curve it was given isn't part of its face, in any order, where it kept the first wire and dropped the rest; a 1D fillet or chamfer of a curve of several pieces keeps them all | 8 |
| **16G** | `MakeRegions`: a face for every bounded region of any curves in a plane; `BooleanOperations.Split` and `Partition` keep their pieces rather than simplifying them back together | 9 |

Request 6 needed nothing: `Selector.For` is public in 0.6.0. Request 5's 1 mm chamfer, which needs a new construction
where the faces meet tangentially, waits until a user needs it.

## Release

0.7.0, as 0.6.0 (decision 2462): a quiet window for the corpus and bench (`kerf-tools/scripts/quiet-release.sh`), the
release check against 0.6.0's packages, the guide's examples on the packages; and, new with 16A, a check that the
packages load on Linux. Done on 16 November (decision 2521): the corpus identical to 0.6.0's, speed level, the
release check passing; Linux by `pack-nuget.ps1`'s cross-platform checks, a real run waiting for Swarf's CI. The
rig's baseline is now 0.7.0's run (decision 2522).

## After 0.7.0

- **Tune the browser's thread cap with AOT** (decision 2478): the cap of 4 was measured interpreted, where a Boolean's
  first run on threads was 2.4 to 2.9 times slower; measure AOT with threads and set the cap, or lift it, from that.
- **Two loops touching at a corner make one pinched face** in `MakeFace`, as in 0.6.0 (16F left it, as no curve is
  left out): decide whether that should fail or give two faces.
- **Request 5's 1 mm chamfer** where the faces meet tangentially, which needs a new construction, when a user needs it.
- **A real run on Linux and macOS:** 16A's evidence is the runtime's loader and a mirror on Windows; Swarf's CI will
  run the published packages on both.
