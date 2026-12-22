## What changed and why

## Decisions

## Tests

## Stated figures (decisions 99301–99303)

- [ ] Every `FigureBasis.Proved` this change adds names its proof routine in a comment (`// Proof: Routine`); `ProvedClaimsSourceTests` checks it.
- [ ] **Rounding:** for each new or changed `Proved` figure, say how the proof covers floating-point rounding (an accounted γ_k bound, outward rounding, a stated margin), or why none is needed. A proof whose rounding isn't covered states `Measured`, not `Proved`.
- [ ] No new rows in `kernel/tests/Shared/assurance-understated.tsv` or `modeling/tests/Kerf.Modeling.Tests/Reference/Assurance/assurance-missing.tsv` (they only shrink); rows this change makes stale are taken out and the pins lowered.
