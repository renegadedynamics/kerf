- **A ruled loft of four or more circles or ellipses is built** (decision 44002): `Sweeps.Loft` with `Ruled` through
  sections of one closed edge each failed `engine.no-such-object` from four sections on, and with three gave a history
  whose second lateral edge was a section's circle, silently. Its history now chains the lateral edges section by
  section. OCCT 8.0.1's `BRepOffsetAPI_ThruSections::Generated` has the same walk (it throws there only when asked);
  Kerf differs from it here.
- **The smooth ellipse lofts on a ring that decision 2989 left as a known silent wrong are right** (decision 44001):
  their volume is their surface's, measured apart from Kerf; their mesh is what misses 13% to 22%, and it says so
  (`mesh.deflection-exceeded`). The mesher's defect is queued for its own lane.
