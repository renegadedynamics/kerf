# Phase 19 plan: towards 0.9.0

> **Agreed, 16 November 2026** (the owner). After 0.8.0: Kerf's own tooling moves into the repository, Kerf is checked
> on Windows, Linux and macOS on every pull request, the wasteful-cases hunt (15F) is closed out, then Kerf.Sketching's
> later features and the remaining limit cases.

## Units, in the owner's order of priority

| Unit | What |
|---|---|
| **19A** | The working scripts from `kerf-tools` move into the repository: the PR tooling (`pr-unit.sh`, `stack-prs.sh`, `stack-suites.sh`, `resolve-append.py`, `map-placeholders.py`) to `kernel/tools/merge/`, the quiet release runs and the bench comparison to `kernel/tools/`, the guide check to `modeling/tools/`, the helper rules to `kernel/docs/agents/`, the corpus baseline to `kernel/docs/benchmarks/`; no path tied to one machine |
| **19B** | Continuous integration on GitHub: build and the suites on Windows, Linux and macOS for every pull request, with the OCCT sources and test data the corpus and oracle need; the determinism of Kerf.Sketching checked across the three |
| **19C** | 15F, closed out: the wasteful cases, on to decision 1829's bar, starting from 0.8.0's bench (the chamfers' limit checks among them) |
| **19D** | Kerf.Sketching's later features: ellipses and elliptical arcs, splines, and points or edges projected from a solid |
| **19E** | The 28 limit cases still refused (the limit sweep), investigated and fixed where reasonable |
| **19F** | The pivot construction at re-entrant corners (decision 2559) made cheaper |
| **19G** | Phases 15's and 16's older follow-ups, investigated |
| **19H** | 15D: real-world scripts the owner provides |
| **19I** | Swarf's request 11: Thicken inwards past a curved face's centre refused loudly, with the most that fits (high priority, added by the owner 16 November) |

19A to 19C run together; the rest follow.
