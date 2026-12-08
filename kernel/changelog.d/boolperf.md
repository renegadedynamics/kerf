- **New warning `boolean.made-again-closed`** (`BooleanDiagnostics.MadeAgainClosed`, decision 7703): a Boolean whose first
  result's faces had gaps in their boundaries inside a vertex's tolerance, which its inputs' hadn't, is made again with its
  crossings held apart, up to four ways, which is slow; the result now says so, with how many gaps and whether that
  closed them. A face crossed almost tangentially is the usual cause. The comparison of the results stays at 1e-8.
- The Boolean check keeps a solid's volume in its own frame (decision 7701), so a solid moved or turned and used again is
  measured once, not at each placement; a mirrored placement is measured as placed. `IntegrateVolume` with the default
  options on a shape at no placement reads and keeps the same figure, so a volume the check measured (a Boolean's result,
  a loft or offset that checked itself) isn't integrated again, and the next Boolean doesn't measure what was measured
  before it. The same bits wherever `IntegrateVolume` reads a figure back. A moved copy's figure in the check is its
  shape's at home, which differs from integrating it in place by rounding (measured up to about 2e-14 relative at a
  1.6e4 mm move; in principle up to the integration's tolerance, 1e-6, where an adaptive step falls differently), far
  inside the check's margins. An explicit `ParallelVolumes`, or a parallel scope, integrates as asked.
- The check's volumes about two corners of a result's box (the proof that its faces close) integrate each face about the
  second corner with the surface evaluations of the first given back, the same bits, about 40% less time (decision
  7702); a check of the perf repros' jacket less its shaft, 3.0 s to 2.0 s. It holds at most 64 MiB for this across all
  threads while checks run, and at most 1 MiB a thread, held weakly, between them.
- Solid classifiers kept with their shapes keep point-surface extrema only within half of the process's budget, so the
  Boolean check's own always have room, and the check gives its classifiers' extrema back when it's done (decision
  7704). Results are unchanged.
