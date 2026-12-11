- **`Patch`: a surface across a closed loop** (decisions 87003 to 87006; the guide's section 3, "Patches: a surface
  across a closed loop"). `new Patch(boundary, options)` and `Patch.Make` span one closed loop of edges, wires or
  curves, in any order and either way round, with a face: a plane where the loop is planar, a Coons patch (its edges
  the loop's curves exactly) where it has four sides, a plate otherwise or where `PatchOptions.TangentTo` (G1 to
  faces) or `Points` are asked. `patch.Report` (`PatchReport`) names the construction, the sides, the tolerance
  applied (`Tolerance`, 1e-4 mm, at most 1e-5 times the loop's size), the deviation measured both ways, the tangent
  angle, and per edge given the patch's edge, its deviation and how it was matched to a face asked tangent
  (`PatchTangentMatch.Same` or `Coincident`). A patch off its boundary past the tolerance fails
  (`modeling.patch-inexact`); within it but past the edges' own tolerance it warns, `modeling.patch-tolerance-raised`,
  with the figure, because a grown tolerance carries into every later Boolean. New codes: `modeling.patch-not-closed`,
  `-not-one-loop`, `-loop-crosses`, `-degenerate`, `-folds`, `-inexact`, `-not-tangent`,
  `-corner-overconstrained`, `-tangent-face`, `-strays`, `-failed` and the warning `-tolerance-raised`. A plate that
  bulges out of its loop (the kernel's plate does, through curved boundaries) is refused, `modeling.patch-strays`.
- **`Operations.Enclose`: faces of any surface sewn into one solid** (decision 87007): patches and other faces within
  1e-6 mm, turned outward; `modeling.enclose-open` with the free edges, `modeling.enclose-invalid`.
