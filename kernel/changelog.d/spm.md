### Results change

- **SameParameter never states a tolerance under the distance it leaves** (decisions 97001, 97002): every tolerance
  `Approx_SameParameter` states, and every one `BRepLib.SameParameter` sets on an edge, covers the distance between the
  edge's 3D curve and each curve on a face at the same parameter as measured on every knot span of both curves and at
  the surface's knot lines, peaks refined; OCCT's figure is kept where it covers it. Edges that BRepLib.SameParameter
  finishes (in the Booleans, UnifySameDomain, sewing and wherever it is called) and stated too low, by up to ×4.5 in the
  Booleans' corpus, ×1.9 in the STEP corpus and by thousands where the change of parameter kinks, now state more. Not yet
  the healing's own edge fix (ShapeFix's FixSameParameter, which can keep a curve at ShapeAnalysis's 23-point figure).
- **Kinks in the change of parameter are followed** (decision 97002): where one fit is off by more than the tolerance
  asked, the curve on the face is fitted again in pieces cut at the 3D curve's and the curve on the face's C0 points and
  where it crosses the surface's C0 knot lines, joined C0, and kept if closer. Such an edge's curve on the face can now be
  C0 at those points.
