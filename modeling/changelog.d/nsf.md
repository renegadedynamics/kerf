### Fixed: network surfaces were creased between their curves; larger fits; `SurfaceLoft` of single edges (lane NSF)

- **Fixed: a `NetworkSurface` through curves spaced unevenly couldn't be thickened, hollowed or offset, and held a fillet
  beside it to a smaller radius** (issues 151, 152; kernel decision 84101). It had a slight crease along each inner curve
  (0.112° on the guide's own network, 1.12° on a car's nose). It is now smooth there, at twice the curves' degree and as
  exactly through them. **Not every network is cured:** one creased by less than 0.003° is left as it was, without a warning,
  and still can't be thickened; `Thicken`'s refusal now says so, and what may help: curves that cross at more even fractions, or, with caution, a fit. The nose's front rim takes a fillet of up to 4.71 mm, where 2.66 was the limit.
- **Upgrading: these surfaces change between their curves, and there is no switch back.** Every curve is still met
  exactly. Between them, by up to 0.103 mm on a car's body 180 mm long, 0.089 mm on its nose, and 0.00075 mm on the guide's hull of 10 mm. Over 527 networks drawn as a user might, by 0.07% of the size at the median, 0.36% for 95 in 100, and 0.74% at most
  (0.73 mm on a nose-like shape of 120 mm was the largest in length); over 398 more of the same kinds, 0.94% at most. The surface's
  normals differ from the old one's by a median of 2.1° and at most 18°, which can show in reflections. Volumes, sections and meshes change with them. They have 1.6 to 4 times
  the poles. Making the hull takes as
  long as before, the nose 1.3 times as long, the car 1.6 (239 ms where it was 146), and small uneven networks 1.5 to 2.4 (a 4 x 4,
  45 ms where it was 23). One left creased takes from 0.5 to 1.4 times as long. The car takes 2.8 times as long to mesh.
- **Fixed: a network asked tangent or curvature continuous to its neighbours (`TangentTo`, `CurvatureTo`) could be refused
  for its inner curves' speeds alone** (`modeling.network-not-continuous`). The exact surface places the inner curves for
  the fill, and its creases bent them there. Of 18 networks over a saddle with curves at speeds of their own, 17 that were
  refused are built; those with even speeds are unchanged.
- **New warning, `modeling.network-creased`** (provisional: it may change)**:** where no smooth surface is made, the creased
  one is built as before, and now says so and why (value `reason`): 1 the smooth one would take over four times the poles,
  which is every uneven network of about 8 x 8 curves or more; 2 it would bend much more sharply somewhere, or fold, for the less
  even ones; 3 it couldn't be made, or
  failed a check that the creased one passes; 4 arcs of 150° or more join in pieces there; 5 a curve given turns a corner, and the surface
  turns there by more than the corner does, or on between the others; 6 a family is closed. `Thicken`, `Hollow` and
  `Offset` will fail on it, and `Thicken`'s refusal says that a crease is why. Without the warning no crease of 0.003° or
  more was left, but for corners of the curves given themselves (and up to half as much again as one, as far as the curves
  either side).
- **Networks with polylines** keep the creases of their corners, so still can't be thickened. They change only where some
  line without a corner was creased and is smooth now; a network of polylines alone is unchanged.
  Of networks of polylines alone most now warn (reason 5) where their crossings are uneven: 208 of 285 tried, and 2 of 99 with
  even crossings. Between the curves their surfaces turn by more than 1.5 times the corners given. The surfaces are as they were, to the bit.
- **A small edit can switch a network** from smooth to creased or back, such as one more point on one spline. It then moves
  between its curves: by up to 1.46 mm on a car-like body of 200 mm, 0.87 mm on a nose-like shape of 120 mm,
  and 1.6% of the size of a strongly curved patch (the largest found). At the very limit rounding decides, so Windows and a Mac could differ.
- **`NetworkFit.WithinTolerance` takes fewer poles** (issue 171; decision 84104): it refines only the spans that need it. A
  car's body takes 2,806 poles where it took 10,873. Results change within the tolerance. Where a fit is still larger than
  the surface built exactly at its curves' own degree, `modeling.network-approximate` says so, with both counts (`poles`,
  `exact`; smoothed, the exact one can take up to four times `exact`).
- **Fixed: `SurfaceLoft` threw for a section of one edge** (an arc, a line, a spline), which it is documented to take
  (issue 154; decision 84105). Messages say "an Edge", not "a Edge".
- **Guide:** every C# example now shows the usings it needs beyond the usual ones, `Wire.FromEdges`'s
  `using Kerf.Construction;` among them (issue 177), and a test compiles them all (decision 84106).
