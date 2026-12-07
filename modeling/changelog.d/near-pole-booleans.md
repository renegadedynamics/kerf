- **`Subtract`, `Common` and `Add` of spheres crossing near their poles are right** (kernel decision 5901; OCCT #1766):
  spheres of radius 100, 1e-3 apart, subtracted to a failure, and their common and union were right only to a tolerance
  grown 5000 times, with `boolean.tolerance-grown`. Each is now made with the spheres turned, their poles away from the
  crossing, right to the crescent's closed form, with the warning `boolean.spheres-turned` in the `Result`'s `Warnings`.
  The result's spherical faces have new seams and poles: `Edges()` on them can differ from the inputs' (a hole's circles
  through such a lens came back as half-circles), so a selector counting circles there may see more. A clean that would
  move the boundary of faces on turned or near-coincident spheres is left out, with the note `modeling.not-cleaned`, as the kernel's `Unify`
  now refuses it (kernel decision 5904); other cleans are as before. A result claiming an input lay inside the other, or
  that the inputs barely overlapped, on the strength of a tolerance larger than the inputs' where it's tested, fails
  instead (5903), as does one whose edges' tolerance the Boolean grew past a tenth of its size (5902). Ordinary results are
  unchanged: a part fused with a feature it holds, a ball inscribed in a box, keep their edges and vertices.
