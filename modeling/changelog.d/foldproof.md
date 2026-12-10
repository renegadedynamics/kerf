- **The controlled loft's fold check costs a fraction of what it did on faces of high degree, with the same results**
  (decisions 62101 to 62103): it keeps each patch's box and halves once made instead of making them again for every
  other patch, finds its binomials in a table, and inserts knots into arrays made once. It makes the same tests in the
  same order, so it refuses and proves exactly what it did, and every loft is bit-identical. On the lofts
  `LoftPairing.ArcLengthThroughout` reparametrizes, the bytes allocated fall by half to four fifths (the spike's handle
  125 MB → 27 MB); they remain several times the loft by `LoftPairing.ArcLength`, mostly in the faces' own degree and
  poles (decision 62103), which is why arc length throughout is asked for and not the default (decision 62104).
