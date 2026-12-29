### Added: every operation checks its result, and says what it checked (lane CHK, GitHub issue 214)

- **What the outermost operation gives is checked for faults that suit any shape** (kernel decisions 88201 to 88206; the guide, "How sure is a
  result"), in every operation that makes a sketch or a part. A face whose outline doesn't close is refused, `kerf.outline-open`,
  with the shape attached. So are two faces of one solid that pass through each other, `kerf.faces-cross`: in a sheet that bounds no solid they are a warning, and so is
  `kerf.crossing-undecided`, where it can't be told. Edges or corners much looser than those of what it was made from are a warning,
  `kerf.tolerance-grown`. Meshing a part warns, `mesh.volume-mismatch`, where the mesh holds more or less than its deflection
  allows. A fault found already in what the operation was given is a warning. A crossing shallower than about 1/300 of the part's size can be missed.
- **New: `Assurance.NotChecked`** lists the general checks a result didn't pass by being made, each with why: not run, undecided, or
  not needed because of how the shape was made (a box, wedge, cylinder, cone, ball or ring needs none of them; a straight extrusion of a checked flat face, text for one, isn't searched for crossings). `Assurance.Checks` now lists those passed for every operation, not for
  Booleans and a few others alone, and `AssuranceCheck.Note` says what one that passed left out.
