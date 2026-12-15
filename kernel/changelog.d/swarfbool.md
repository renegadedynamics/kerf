- **A Boolean's clean no longer depends on the platform's last bit where it glues spline edges** (decisions 91101 and
  91102; Swarf's request 77). UnifySameDomain, joining a chain of B-spline edges into one, gave the joined edge only a
  curve in space, and the face fix projected it onto its faces, on a hole's sliver of wall 5e-5 off at a tolerance of
  1e-7; whether the cleaned result was valid then hung on the last bit of a cosine, so a cut cleaned on Windows x64 and
  warned `modeling.not-cleaned` on macOS arm64. The joined edge now takes its curves on its faces from its chain's, where
  they come within the chain's tolerance; and decision 2654's raising of a glued edge's tolerance to its distance from
  its faces now finds the edge after the face fix has copied it (it missed it in safe input mode, as Kerf.Modeling's
  clean runs).
- `boolean.made-again-closed` has a new value, `gaps-left-within-tolerance`: equal to `gaps-left` where the way kept leaves
  gaps each within a tenth of its vertex's tolerance, which Kerf vouches for (`exact` keeps its meaning) (decision 91103; Swarf's request 75, the leaning bowl's
  shell cut by a box).
