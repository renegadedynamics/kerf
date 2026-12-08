- **A fillet or chamfer that comes back wrong by volume fails, `kerf.invalid-result`** (decision 50001): with its check on, a
  result whose volume changed by far more than a loose estimate of what rounding or cutting its edges can change (a tube
  of the ball's or the chamfer's reach along every edge it rounds, the whole tangent chain) is refused, however valid it
  is. A hollow sphere's window rim rounded at 1.6 came back valid with a fifth of the body's volume. The estimate is
  loose: it catches what is wrong by a large part of the body, not a small error.
- **A fillet on an edge that ends on a sphere's or a cylinder's seam is right where ChFi3d's was wrong, or failed**
  (decision 50002): the seam is moved and the result proved where ChFi3d's own fails or is refused, and the proof no
  longer refuses a fillet that ends square on a face across it, nor a ball that reaches through a face beyond its
  contacts. The hollow sphere's window rims, alone, are right from 0.5 up to where the floor runs out (51/26 = 1.9615 on
  the outer floor rim; `FilletRadiusBound` still says 3.5 there, an upper bound). A chamfer there, which ChFi3d gets wrong too,
  is refused, and its failure says the edge ends on a seam.
