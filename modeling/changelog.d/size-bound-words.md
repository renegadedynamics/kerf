### Documented: what a fillet's or chamfer's bound says

- `FilletRadiusBound` and `ChamferDistanceBound` give an upper bound: nothing larger fits on the faces beside the edges, and a
  smaller size may not build either. Their documentation said that anything larger is refused. It may instead be built past a
  face's end, with the warning `fillet.past-face-end`. Nothing in what they do has changed.
