- **`Subtract`, `Common` and `Add` of spheres crossing near their poles are right** (kernel decision 5901; OCCT #1766):
  spheres of radius 100, 1e-3 apart, subtracted to a failure, and their common and union were right only to a tolerance
  grown 5000 times, with `boolean.tolerance-grown`. Each is now made with the spheres turned, their poles away from the
  crossing, right to the crescent's closed form, with the warning `boolean.spheres-turned` in the `Result`'s `Warnings`.
  The result's spherical faces have new seams and poles: `Edges()` on them can differ from the inputs' (a hole's circles
  through such a lens came back as half-circles), so a selector counting circles there may see more. A clean that would
  move a result's boundary is left out, with the note `modeling.not-cleaned`, as the kernel's `Unify` now refuses it
  (kernel decision 5904); a result claiming an input lay inside the other on the strength of a retry's own tolerance
  fails instead (5903).
