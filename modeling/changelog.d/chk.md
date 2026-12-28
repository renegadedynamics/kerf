### Added: every operation checks its result, and says what it checked (lane CHK, GitHub issue 214)

- **What the outermost operation gives is checked for faults that suit any shape** (kernel decisions 88201 to 88206; the guide, "How sure is a
  result"), in every operation that makes a sketch or a part. A face whose outline doesn't close, or two faces that go through
  each other along an edge dividing neither, is refused, `kerf.invalid-result`, with the shape attached. So are two faces of one solid
  that pass through each other anywhere else, `kerf.faces-cross`: in a sheet that bounds no solid they are a warning, and so is
  `kerf.crossing-undecided`, where it can't be told. Edges or corners much looser than those of what it was made from are a warning,
  `kerf.tolerance-grown`. Meshing a part warns, `mesh.volume-mismatch`, where the mesh holds more or less than its deflection
  allows. A fault that was already in what the operation was given is only ever a warning.
- **New: `Assurance.NotChecked`** lists the general checks a result didn't pass by being made, each with why: not run, undecided, or
  not needed because of how the shape was made. `Assurance.Checks` now lists those passed for every operation, not for
  Booleans and a few others alone.
