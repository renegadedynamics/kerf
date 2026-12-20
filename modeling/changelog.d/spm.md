### Results change

- **Edge tolerances that the kernel's SameParameter finishes (in Booleans, cleans and sewing) are no longer understated**
  (kernel decisions 97001, 97002): where it fitted a curve on a face that strayed between its samples, the edge's
  tolerance is now the distance measured on every knot span (a few edges in the corpora grow, by up to ×4.5), and where
  the change of parameter kinks the curve is fitted in pieces and follows it.
- **Sewing judges a sewn edge by the tolerances of the edges sewn into it** (kernel decision 97003): with SameParameter now
  stating a sewn edge's distance itself, an edge lying past the given edges' tolerances is still reported as raised in
  `modeling.sew-tolerance-raised`, and refused where 1.1 times its distance is past the tolerance asked, as before.
