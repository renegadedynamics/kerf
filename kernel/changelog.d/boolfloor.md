- **Results change: were wrong. A Boolean with an outward offset, shell, hollow or thick solid of a face turned (or
  extruded) from a Bézier or a conic arc is right, and the result keeps the tolerance asked** (decision 81001; since
  0.10.0). The offset carried each face's surface on past its edges with its parameters moved (the exact B-spline
  conversion of a surface of revolution, taken since 0.10.0 where the parameter-keeping approximation missed 1e-7), and
  the shell's edges grew to 0.83 to cover that where 1e-4 was asked. A box placed on such a shell's floor lost the
  floor's slab: a common of -71.37 where the shell (7126.21) is the answer, an arc side's -200.69, a shell 2 thick short
  by 298 with no warning, one 0.1 thick an empty common, all successes. Such surfaces are now carried on exactly,
  keeping their parameters (`GeomLib.ExtendSurfByLength`: a cone, sphere, torus or surface of revolution retrimmed along
  its angle, a meridian or an extrusion's curve carried on), and every extension is checked at a grid of the surface's
  parameters: past 1e-7 it warns `geometry.conversion-inexact`. An offset of a face whose surface is the offset of a
  B-spline, carried on by a conversion that moves its parameters as before, now warns `geometry.conversion-inexact`
  where it was silent.
- **Results change: convention.** The volumes of those offsets, shells, hollow and thick solids move by parts in 1e7 to
  1e6, as the wall past the rim is carried on exactly (the Bézier bowl's shell 0.5 thick, 7126.2128 to 7126.2147); they
  were right before to within that. The tea cup's bowl shelled 3 against the bowl moved up by the size check's allowance
  and half a unit more passes where it was refused, as the shell's loose box no longer reaches twice its radius out; it
  is refused once it leaves the bowl's box grown by a quarter of its diagonal (decision 81001).
- **`offset.tolerance-grown`** (decision 81002): a warning from `Offset`, `ThickSolid` and `Hollow` where the result's
  edges or vertices have a tolerance more than 100 times the larger of the tolerance asked and the input's; its values
  `largest` and `asked`.
- **`boolean.loose-input`** (decision 81003): a warning from `Fuse`, `Cut`, `Common` and `Section`, checked or not (not
  `Split` or `Partition`), where an input's tolerance is loose beside the smallest input solid (ten times it past a
  thousandth of the cube root of the solid's box), so the result may be wrong anywhere within ten times that tolerance
  of the inputs' surfaces and the check can't see it; its values `tolerance` and `size`.
- **Results change: were wrong. A Boolean of loose inputs whose result only the loose tolerance could excuse fails with
  `kerf.invalid-result`** (decision 81004), where it passed unproved: a result past a rule of volume by more than the
  tolerance's reach, the volume of the zones the sub-shapes' own tolerances span (the check's margin grew with the
  tolerance, 62 to 60,394 for a shell 0.83 loose, and asked nothing more), or within that reach with a point proving it
  wrong at a sound input's depth; a block of 100 with one far vertex 0.05 loose passed a common grown 0.2 on every face
  and a fuse missing a cube of 14 at the opposite corner, and a box of 10 with its vertices 0.05 loose a common 5 larger
  than the box (its vertices' balls reach 0.004); an empty common with points of both inputs inside each other, and a
  common within the rules missing a point deep in both. A cylinder shelled with its top and side open, its seam 10.5
  loose, had an empty common with a box over half of it where 314.16 is right, a success. A fuzzy value still excuses
  what it was asked to.
- **Results change: were wrong. A Boolean whose result holds a solid turned inside out fails with `kerf.invalid-result`,
  however small** (decision 81004): a shell less a box whose top was 1e-5 below its rim made a solid of -0.0316, a
  success.
- **Results change: convention. An empty common of solids overlapping past ten times their tolerances fails**, as the
  matching cut that removed nothing did (decision 81004): two boxes of 10 overlapping by 1e-3 had an empty common
  passed.
