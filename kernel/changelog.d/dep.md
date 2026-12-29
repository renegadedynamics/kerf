### Faster, and cancelled at once: an edge that lies along a curved face (lane DEP)

- **Fixed: a Boolean or a chamfer with an edge along a curved face could take minutes, most of it deaf to a cancel**
  (decision 96101). Such an edge can give the intersection of a curve and a surface a quarter of a million points to
  start from, and they were put in order by OCCT's bubble sorts, whose work grows as the square of them. They are now
  sorted in the same order, to the bit, and a cancel or a time limit is heard there. The results are the same.
