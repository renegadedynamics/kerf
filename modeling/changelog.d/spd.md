### Faster: distances, section and projected curves, `Enclose` and `FillOutline`, with the same answers (lane SPD)

The results are the same to the bit, but for the pin in a bore below. Times are on one machine, before and after.

- **`DistanceTo` a part with pegs or bosses on a round side** (issue 153): 4.9 s, now 0.05 s.
- **`SectionCurve` of a patch** (issue 168): 5.4 and 6.3 s, now 0.86 and 0.99 s.
- **`ProjectedCurve` onto a network skin** (issue 169): 0.70 s, now 0.09 s, with 165 poles; 7.9 s, now 0.20 s, with 1,380.
- **`FillOutline` of many edges** (issue 185): 5.7 s, now 0.17 s, for 192 edges with spline flanks; the time grew with the square of the edges.
- **`Enclose` of patches** (issue 170): only a little faster, 1.2 s, now 0.99 s, for four; 15.3 s, now 12.8 s, for a hull of six.
- **Fixed: the distance of a pin in a bore that a round hole crosses** (issue 229; kernel decision 84205): 5.4 to 9.9 s, now 0.09 to 0.26 s, and
  no longer warns `measurement.distance-unproven`. **Results change:** the distance is the
  same to the bit; its uncertainty is smaller (3.0e-4 to 7.3e-5 for a pin 0.3 from its bore).
- **`Enclose` with a patch of degree 25** (issue 196; kernel decisions 84207 and 84208): 136 s, now 55 s.
