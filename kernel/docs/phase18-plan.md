# Phase 18 plan: towards 0.8.0

> **Agreed, 16 November 2026** (the owner). Swarf is now the priority client; Kerf stops optimising for Bento. 0.8.0
> ships Kerf and Kerf.Sketching together, both at 0.8.0, and Kerf.Sketching leaves preview with it.
>
> **0.8.0 prepared, 16 November 2026** (decision 2563), for the owner to publish, six packages with Kerf.Sketching's
> first. What's left is in "After 0.8.0" below.

## The goal

Fillets and chamfers can be set at their limiting sizes, as a novice expects, wherever the limit sweep found they
couldn't; the packages are plain IL; and Kerf.Sketching's diagnostics have no known loose ends.

## Decisions settled before building (the owner, 16 November 2026)

- **Swarf is the priority client.** Kerf no longer shapes its packages or speed for Bento's way of loading assemblies.
- **The packages carry IL only,** no platform-specific compiled assemblies: 16A's `runtimes/win-x64` ReadyToRun copy
  goes. An application compiles itself ahead of time when it publishes (`PublishReadyToRun`), Kerf included, which is
  where that belongs; the packages halve in size and are the same on every platform.
- **Kerf.Sketching is versioned with Kerf from 0.8.0,** in place of the line of its own from 0.1.0 (decision 2480), and
  goes on nuget.org only when it leaves preview, with 0.8.0.
- **Not for 0.8.0 unless they cause trouble:** the browser (AOT timings, the thread cap), and phases 15's and 16's older
  follow-ups. The owner tests 0.8.0 on macOS after its release, and on Linux before 1.0.

## Units

| Unit | What |
|---|---|
| **18A** | Done (#66): chamfers get the tolerance at their limit; every stated limit is the real one |
| **18B** | The packages carry IL only: `pack-nuget.ps1`, its checks and the release check without the ReadyToRun copy; the docs that describe it |
| **18C** | The sweep's group 1: chamfers whose faces converge at a corner or apex (a box's every edge, its top loop, two or three edges at a corner; pyramids and cones) |
| **18D** | Group 2: fillets and chamfers at the limit on prisms whose faces don't meet at right angles (hexagonal and triangular prisms) |
| **18E** | Group 3: walls used up between two rims (holes, bosses, cylinders' rims) and concave edges mixed with convex; and chamfers at a rim's limit, which fillets build with a turned tool (decision 1905) and chamfers can't yet |
| **17F** | Kerf.Sketching's loose ends from 17B and 17E: redundancy judged to first order near singular configurations; the conflict search's cost on failure; the profile's diagnostics, still two-thirds of a solve |

The limit sweep (`kerf-tools/work/limit-sweep/`) is the yardstick for 18C to 18E: 176 cases on 0.7.0 gave 109 built
and 67 loud failures, none wrong. Each unit reruns it against its build and adds the cases its fix covers; none may
become wrong, succeed past its limit or change an existing result's volume.

## Release

0.8.0, as 0.7.0 (decision 2521): a quiet window for the corpus and bench, the release check against 0.7.0's packages,
the guide's examples on the packages, `gather-fragments.pl`; Kerf.Sketching packed with the five at 0.8.0. Done on 16 November (decision 2563): the corpus identical to 0.7.0's, speed level, the
release check passing; the rig's baseline is now 0.8.0's run (2564).

## After 0.8.0

- **The limit cases still refused** (28 of the sweep's 254), each loudly: prism chamfers at three-edge corners that
  aren't square, the L and T extrusions' every edge and corner chamfers, the square pyramid's apex, the tapered box's
  corners, and the through-hole plate chamfered on every edge.
- **The pivot construction's cost:** a fillet round a re-entrant corner now rolls round it, correctly, at up to about 20
  times the bytes on that corner (decision 2559); make `BuildCorners` cheaper.
- **Run on macOS and Linux:** the owner tests macOS after 0.8.0's release, and Linux before 1.0.
- **The browser:** AOT timings and the thread cap (phase 16), when the browser becomes a priority.
- **Phases 15's and 16's older follow-ups,** only if they cause trouble.
- **A logo:** two rounds of options, none chosen yet.
