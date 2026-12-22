### Changed: the classifier's and Booleans' proofs count their own rounding rigorously (lane RND)

- **The ray proof behind point classification and the cones behind the Booleans' tangential-contact check now bound
  their floating point rounding rigorously** (decision 97701), where they used margins chosen as many times a typical
  rounding. Extreme rational weights (1e-3 to 1e3), knots very close together, deep subdivision and lines far from the
  origin are now covered by the bound rather than by a hope; where the bound is wider than the old margin, a ray that
  grazes such a face is said unproved and another is tried, never a wrong side.
- **`kernel/docs/proof-inventory.md`** lists every proof in Kerf with what it claims, how it treats rounding, and whether
  it is rigorous: only those rows may label a figure `Proved`.
