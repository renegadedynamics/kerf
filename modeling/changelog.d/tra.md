### Results change

- **Sewing raises an edge it left off its faces instead of refusing it** (kernel decision 96002): where the sewing keeps
  an edge lying further from one of its faces than the tolerance it gave it (a wall's top with a bump, sewn to a flat
  top), `Enclose`, `Sew`, `Openings` and the sheet operations now raise that edge's tolerance to 1.1 times its measured
  distance (at most the sewing tolerance asked) and return the result; before, it was refused
  `modeling.sew-inconsistent`. The warning `modeling.sew-tolerance-raised` says how many edges were raised, the distance
  and the tolerance (`raised`, `distance`, `raised-tolerance`), and that a raised tolerance widens later Booleans' fuzz
  near the edge. Refused still where the distance is past the sewing tolerance, can't be measured in full, or the
  raised shape isn't valid. The faces given are unchanged, and tags and lineage resolve to the raised edges.
