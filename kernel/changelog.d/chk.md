### Added: general checks of an operation's result (lane CHK, GitHub issue 214)

- **New: `ResultChecks.CheckResult(result, inputs, cannotCross)`** (`Kerf.Healing`; provisional decisions 88201 to 88203) makes the checks that suit any
  operation's result and says what became of each: passed, failed, undecided or not run, with why, and the diagnostic to report.
  A caller that can prove from how a shape was made that no two of its faces cross leaves that search out with `cannotCross`.
  Kerf.Modeling makes them on everything its operations give.
- **New: `kerf.outline-open`** (`DiagnosticCode.OutlineOpen`), a face whose outline doesn't close.
- **New warning `kerf.tolerance-grown`** (`DiagnosticCode.ToleranceGrown`): the result's loosest edge or corner is looser than a
  thousandth of its size and than ten times the loosest of what it was made from.
- **New: `kerf.faces-cross`** (`DiagnosticCode.FacesCross`; provisional decision 88205), two faces of one solid of a result pass
  through each other, anywhere or along an edge that divides neither, which `Validate` passes (a warning in a sheet that is in no solid), and the warning **`kerf.crossing-undecided`** (`DiagnosticCode.CrossingUndecided`), where that couldn't be told, or they go past each other by no more than ten times the looseness of their edges.
- **New warning `mesh.volume-mismatch`** (`MeshDiagnostics.VolumeMismatch`; provisional decision 88206), from the mesher, the mesh writers,
  `Render` and `ToScene`: a closed solid's mesh holds more, or less, than a mesh within its deflection could.
  `mesh.volume-short` stays as it was, and only one of the two is given for a solid.
