- **Checked, not changed: a Curvature (G2) loft end with a small explicit `Weight` is right, within its proved bound**
  (Kerf 0.12.0, decision 90541). An independent measure was past the proved bound at small weights (1.5e-5 against
  2.5e-9). An exact rational evaluation of the built surface on the end edge puts every case within the bound
  (6e-12 there). The measure was reading the face just beside the edge, where a short tangent's curvature changes
  fast. The test measures now take their feet on the edge. Lofts build as before, to the bit.
