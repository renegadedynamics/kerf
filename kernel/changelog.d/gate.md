### Added: the corpus audit gate, its ledgers and the review rule for proved figures (lane GATE; tests and review only)

- **Every result the corpus tests make is audited** (decision 99301): each shape a DrawLite case binds to a variable (and
  each one a shape-fix command changes in place) has its edges given their figures by `EdgeFigures.Of`, the edge audit of
  Kerf.Modeling's `Verify`; the reliability tests' Boolean and fillet results likewise. An edge whose tolerance understates
  its distance from its faces past `Verify`'s rounding margin fails the test that ran the case, unless
  `kernel/tests/Shared/assurance-understated.tsv` lists it no worse. The ledger only shrinks (a pinned row count; a row
  whose edge is audited and no longer understated must go). The audit's time is bounded by a share of each case's own
  (a cheap 64-sample screen on every edge first: edges past or within 2 % of their tolerance are always audited, the rest
  nearest first while the allowance lasts, the rest counted); `KERF_ASSURANCE_FULL=1` audits everything,
  `KERF_ASSURANCE_GATE=0` turns the gate off, `KERF_ASSURANCE_OUT=dir` writes each case's audit and what it found.
- **A `FigureBasis.Proved` in the source names its proof routine** in a comment `// Proof: Routine` (decision 99303),
  checked by `ProvedClaimsSourceTests`; the pull-request template asks how each new proof covers rounding.

### Fixed: `EdgeFigures.Of` states nothing where it measures nothing, and hears a cancel before it returns (lane GATE)

- **An edge whose range reaches the kernel's infinity, or with no curve on one of its faces, gives a figure that states
  nothing, with the reason** (decision 99304), where it gave Measured 2e100 or +∞, both read as understated tolerances
  (`IsUnderstated`) and counted so by `ModelShape.Verify`. **No figure is returned once a cancel has fallen**: the
  cancellation is heard again before `Of` returns.
