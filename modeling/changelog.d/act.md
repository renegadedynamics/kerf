### New

- **`ModelFilletOptions.Tolerance`** (on `Operations.Fillet` of edges and `part.Fillet(edges, r, options)`) and
  **`ModelSweepOptions.Tolerance`** (kernel decision 93203): how far, in mm, a round's or a sweep's fitted surfaces may
  be from the true ones, honoured as given; null for the defaults. Tighter costs little: a tube along a helix is 1e-7
  from its true surface at 1e-6 and 1e-9 at 1e-8, in about the same time. A round between curved faces stops improving
  near 1e-6 and fails, loudly, when asked much tighter.

### Changed

- **Results change: rounds and sweeps are fitted five to ten times more closely by default** (kernel decisions 93201,
  93202): fillets to 1e-5 (from 1e-4), sweeps to 1e-5 of the sections' reach (from 1e-4), so volumes, poles and pinned
  hashes of results with fitted rounds or sweeps move slightly. Each fitted face's tolerance now covers its distance from
  the true surface (a tube along a helix stated 1e-7 at 2.2e-5 off). The warning for a sweep of tiny sections is given
  for the same sections as before.
