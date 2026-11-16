## Phase 18: towards 0.8.0, the owner's decisions

31701. **Swarf is Kerf's priority client, and Kerf stops optimising for Bento** (the owner, 16 November 2026; phase 18). Kerf's packages, layout and speed are no longer shaped for Bento's way of bundling and loading assemblies; Bento takes Kerf as any other host does.

31702. **The packages carry IL only, no platform-specific compiled assemblies** (the owner, 16 November 2026; replaces the ReadyToRun copy of decision 2466 and its part in 2498). 0.7.0's packages held IL in `lib` and a Windows x64 ReadyToRun build in `runtimes/win-x64`. An application compiles itself ahead of time when it publishes (`PublishReadyToRun`), Kerf included, which is where that choice belongs; without the copy the packages halve in size and are the same on every platform. A first use JIT-compiles what ReadyToRun saved, about a third of Bento's opening (decision 31701).

31703. **Kerf.Sketching is versioned with Kerf from 0.8.0, and goes on nuget.org only when it leaves preview** (the owner, 16 November 2026; replaces decision 2480's line of its own from 0.1.0). Its 0.1.0 previews stay internal; 0.8.0 is its first published version, released with Kerf's 0.8.0.
