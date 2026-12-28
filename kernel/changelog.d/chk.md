### Added: general checks of an operation's result (lane CHK, GitHub issue 214)

- **New: `ResultChecks.CheckResult(result, inputs)`** (`Kerf.Healing`; provisional decisions 88201 to 88203) makes the checks that suit any
  operation's result and says what became of each: passed, failed, undecided or not run, with why, and the diagnostic to report.
  Kerf.Modeling makes them on everything its operations give.
- **A face whose outline doesn't close is `kerf.invalid-result`**, and so are two faces of a solid that go through each other along
  an edge that divides neither, which `Validate` passes.
- **New warning `kerf.tolerance-grown`** (`DiagnosticCode.ToleranceGrown`): the result's loosest edge or corner is looser than a
  thousandth of its size and than ten times the loosest of what it was made from.
- **New warning `mesh.volume-mismatch`** (`MeshDiagnostics.VolumeMismatch`; provisional decision 88206), from the mesher, the mesh writers,
  `Render` and `ToScene`: a closed solid's mesh holds more, or less, than a mesh within its deflection could.
  `mesh.volume-short` stays as it was, and only one of the two is given for a solid.
