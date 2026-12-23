### Fixed: closed rational B-spline surfaces whose end weights differ

- **A STEP file of such a surface or curve read back as another shape, silently** (decisions 95701, 96801, 99003): a loft
  joined round its loop (its closing edge weighted 1 to 3.06) read as 6583.89 where it is 6470.58, and a sphere
  reparametrised the same way as an open shell of volume 0. The reader makes closed curves and surfaces periodic, as
  OCCT's does, by dropping the last pole or row; it now does so only where that is the same geometry, and gives a whole
  closed face its seam where a proved bound shows its ends meet.
- **`Simplify`, and the simplify after a Boolean, give the right face across such a surface's seam** (decisions 95702,
  96501): a fuse of such a loft's two halves was the wrong solid; it is now the loft, its side one face with its seam.
- **New warning `exchange.solid-not-closed`** (`ExchangeDiagnostics.SolidNotClosed`, decision 96802) of `Step.Read`, for
  solids of the data that read back with a shell that isn't closed, naming their STEP entities.
