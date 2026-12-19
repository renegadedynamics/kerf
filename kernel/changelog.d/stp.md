### Fixed

- **A solid on a closed B-spline sphere whose end weights differ read back from STEP as an open shell, silently**
  (decision 96801): a sphere whose circles' weights were scaled (an exact reparametrisation, end weights 1 and c^8),
  written to STEP and read back, was a shell of volume 0, valid, the read a success with no warning. The writer writes
  the whole of a closed surface as one vertex loop, as OCCT's does; the reader made the face with two edges on its
  meridian, because OCCT's test of closure asks the end weights to be equal. The reader now gives the face its seam
  where the surface's ends are the same curve within 1e-7 by a proved bound, so the sphere reads back as the solid.

### Added

- **`exchange.solid-not-closed`** (`ExchangeDiagnostics.SolidNotClosed`, decision 96802): a warning of `Step.Read` for
  solids of the data that read back with a shell that isn't closed (left as open shells by the healing, or solids whose
  shells are open with `Heal` off), naming their STEP entities. Such a read was a success with nothing said.
