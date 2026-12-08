- **A STEP face that loses a bound is left out and named, not read as its whole surface** (decision 8001). A face whose
  bound or loop refers to an entity that isn't in the file (or is of the wrong type) was made of its other bounds: with
  none left, its surface's whole extent (a plane face of area 2E+100 and no edges; a sphere or a B-spline patch whole),
  with only a hole, the hole; without a hole, too large. An edge loop missing an edge made an open loop, and a round hole,
  disc or cap whose one closed edge's curve is missing made no hole, or the whole plane. Each such face is
  now left out and named in `exchange.entity-skipped` with why, so a read left with nothing fails (`exchange.nothing-done`,
  decision 3001). A face with no bound on a plane, cylinder or other surface of infinite extent is left out the same way;
  a sphere's with no bound keeps its natural bounds, as in OCCT. OCCT's `bug33665.step` now reads as five faces where one
  of six was a whole plane, and `bug32314_corrupted.stp` loses the one face whose loop is missing an edge. A `SUBEDGE` in
  a loop, which OCCT doesn't read either, now loses its face loudly where it made an invalid face silently.
- **`exchange.entity-skipped` names the entities the translation refused first, and whose its reason is** ("The first
  (#393024) says: …", where it said "The first says"; decision 8001), so a face left out is found among many unresolved
  references. A face that the healing leaves with no edge on an infinite surface (a disc whose circle has a radius
  of 0), its plane's whole extent, is left out and named the same way.
- **A curve, point or surface placed straight in a product's shape representation is named as not read** (decision
  8002): as in OCCT they aren't read (only in a geometric set), and went missing without a word; `exchange.entity-skipped`
  names them now. Placements, and the geometry of property representations (validation properties, datums, shape
  aspects), aren't named.
