- **A Boolean's clean no longer depends on the platform's last bit where it glues spline edges** (the clean only: the Boolean engine itself can still differ by platform, see below) (decisions 91101 and
  91102; Swarf's request 77). UnifySameDomain, joining a chain of B-spline edges into one, gave the joined edge only a
  curve in space, and the face fix projected it onto its faces, on a hole's sliver of wall 5e-5 off at a tolerance of
  1e-7; whether the cleaned result was valid then hung on the last bit of a cosine, so a cut cleaned on Windows x64 and
  warned `modeling.not-cleaned` on macOS arm64. The joined edge now takes its curves on its faces from its chain's, where
  they come within the chain's tolerance; and decision 2654's raising of a glued edge's tolerance to its distance from
  its faces now finds the edge after the face fix has copied it (it missed it in safe input mode, as Kerf.Modeling's
  clean runs).
- `boolean.made-again-closed` has a new value, `gaps-left-within-tolerance`: equal to `gaps-left` where the way kept leaves
  gaps each within a tenth of its vertex's tolerance and is valid to the exact check (decision 91103; Swarf's request 75,
  the leaning bowl's shell cut by a box). `exact` keeps its meaning (no gap at all).
- **Some edges' tolerances grow slightly after a Boolean** (decision 91104): an edge given a coincident edge's curve on a
  face, as where a fuse joins a part's pieces, now has a tolerance covering that curve as the exact check measures it,
  where OCCT set it from sample points and could leave it under the distance (a spline prism's pieces fused again: 7.665e-7
  at 8.158e-7, invalid to the exact check). Glued spline edges kept with their chain's curves (91102) likewise.
- Not fixed, for 0.13.0: under a ±1-ulp stand-in for the platform's libm, the Boolean engine still turns some results the
  other way (decision 3022's made-again path): a hole's sliver into a bore at 30°, 90° or 180° says `boolean.made-again-closed`
  (8 gaps, none fewer by any way, so the first result stands) under seeds 1, 2, 3, 5, 6 and 8 of 0 to 8 and nothing
  under seed 0, with the same, right volume, valid to the exact check; and six radius-50000 cases of the suites built
  on OCCT's tolerance edges flip. The clean of 91102 no longer flips.
