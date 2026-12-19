### Faster: Gordon surfaces of polynomial curves keep the curves' degree (lane NDG)

- **`Surfaces.Gordon` (and Kerf.Modeling's `NetworkSurface`) builds a network of polynomial curves polynomial, at the
  curves' degree** (decision 95901). It went rational at three times the degree whenever interpolating the curves' unit
  weights came back 1 only within rounding, which the surface's one-ulp rational test took as rational: a 6 x 6 grid of
  lines was 24 x 24 poles of degree 9, now 6 x 6 of degree 3; 8 x 8 independent cubic splines through 29 points each
  1604 x 1576 poles of degree 9 (9.9 s to build), now 242 x 238 of degree 3 (0.6 s). The surface is the same and as
  exact; networks with a rational curve (arcs, great circles) are built as before. An intended difference from native
  OCCT, which still goes rational: 212 of the 380 recorded native networks now come out polynomial at no higher degree,
  the same surface within 1e-10 of their size at every point compared, and 29 more differ by rounding only.
- **`Surfaces.Folds` hears its cancellation while cutting a surface into its Bezier patches** (decision 95902): on a
  surface of many knots the cut took over 2 s unheard, so a time limit (a `NetworkSurface`'s `Timeout`) passed there
  was overrun by seconds; it now stops within one knot.
