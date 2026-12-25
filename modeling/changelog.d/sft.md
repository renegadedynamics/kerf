### Fixed: sweeps along long or wavy paths, a regression in 0.13.0 (lane SFT)

- **Fixed: `Sweep` along a spline through many points came out worse at 0.13.0's finer default tolerance than at 0.12.1's**
  (GitHub issue 181; kernel decision 83001). A disc of radius 1.2 round a closed spline through 48 points was 5.2e-4 off in
  volume, with its skin up to 0.02 off, and `geometry.conversion-inexact` warned of up to 0.262. It is now 1.4e-8 off,
  within its tolerance of 1.2e-5, with no warning. A finer tolerance no longer misses by more than a looser one,
  except where the path's frame jumps, which is as it was.
- **Fixed with it: Booleans and meshes of such a sweep** (issues 189 and 191). Joining a tie to the rail, or cutting one
  from the other, gave valid solids wrong by up to 6 of the 7.07 mm³ they share, and the rail's mesh held 7% less than the
  rail.
- Sweeps that met their tolerance before are unchanged, to the last bit. The affected ones have more spans (163 in place
  of 100 for the rail above).
- **Fixed: the offset of a long or wavy sweep, and the thickening of a face with many spans, could close loosely** (kernel
  decision 83003). The seam of the rail above, offset by 0.3, is now 6.1e-6 loose at the default tolerance, where 0.13.0 gave
  0.262. Offsets of square sweeps along wavy paths still fail, or close loosely with a warning, as they did. An offset that
  0.13.0 refused at once for such an edge may now be refused later, by the checks of its result.
