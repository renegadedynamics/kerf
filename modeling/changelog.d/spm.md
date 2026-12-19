### Results change

- **Edge tolerances after Booleans, cleans, healing and sewing are never understated by the kernel's SameParameter**
  (kernel decisions 97001, 97002): where it fitted a curve on a face that strayed between its samples, the edge's
  tolerance is now the distance measured on every knot span (a few edges in the corpora grow, by up to ×4.5), and where
  the change of parameter kinks the curve is fitted in pieces and follows it.
