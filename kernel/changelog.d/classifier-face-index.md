- Each point classified in a solid no longer clears a flag on every face's intersector first (decision kidx-1): each
  intersection now clears its own. The same states, by the same route, on 35,319 points of 93 solids.
- A point is classified in a solid of many faces by asking only the faces its line can reach, from trees of their boxes
  (decision kidx-2): the same states, by the same route, as asking them all. A Boolean check finds the result's planes
  parallel to an input's face from cells of their normals instead of a scan of them all (decision kidx-3). Checked Booleans
  on large meshes are FIGURES.
