### Fixed: network surfaces were creased between their curves; larger fits; `SurfaceLoft` of single edges (lane NSF)

- **Fixed: a `NetworkSurface` through curves spaced unevenly couldn't be thickened, hollowed or offset, and held a fillet
  beside it to a smaller radius** (issues 151, 152; kernel decision 84101). It had a slight crease along each inner curve
  (0.112° on the guide's own network, 1.12° on a car's nose). It is now smooth there, at twice the curves' degree and as
  exactly through them. The nose's front rim takes a fillet of up to 4.71 mm, where 2.66 was the limit.
- **Upgrading: these surfaces change between their curves, and there is no switch back.** Every curve is still met
  exactly. Between them, by up to 0.103 mm on a car's body 180 mm long, 0.089 mm on its nose, and 0.00075 mm on the guide's hull of 10 mm. Volumes, sections and meshes change with them. They have 1.6 to 3.9 times
  the poles, and take 1.5 to 2.3 times as long to make (the hull 259 ms where it was 176, the car 331 where it was 147),
  up to 2.7 times on small uneven networks (6 x 6 splines, 165 ms where it was 62). The car takes 2.8 times as long to mesh.
- **Fixed: a network asked tangent or curvature continuous to its neighbours (`TangentTo`, `CurvatureTo`) could be refused
  for its inner curves' speeds alone** (`modeling.network-not-continuous`). The exact surface places the inner curves for
  the fill, and its creases bent them there. Of 18 networks over a saddle with curves at speeds of their own, 17 that were
  refused are built; those with even speeds are unchanged.
- **New warning, `modeling.network-creased`:** where the smooth surface would take over four times the poles, or a family is
  closed, the creased one is built as before, and now says so: `Thicken`, `Hollow` and `Offset` will fail on it. Without
  the warning no crease of 0.003° or more was left. A small edit, such as one more point on one spline, can tip a network
  from smooth to creased. `Thicken`'s refusal of such a face says that a crease is why.
- **`NetworkFit.WithinTolerance` takes fewer poles** (issue 171; decision 84104): it refines only the spans that need it. A
  car's body takes 2,806 poles where it took 10,873. Results change within the tolerance. Where a fit is still larger than
  the surface built exactly, `modeling.network-approximate` says so, with both counts (`poles`, `exact`).
- **Fixed: `SurfaceLoft` threw for a section of one edge** (an arc, a line, a spline), which it is documented to take
  (issue 154; decision 84105). Messages say "an Edge", not "a Edge".
- **Guide:** every C# example now shows the usings it needs beyond the usual ones, `Wire.FromEdges`'s
  `using Kerf.Construction;` among them (issue 177), and a test compiles them all (decision 84106).
