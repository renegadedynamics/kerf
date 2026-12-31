### Cancelled at once, and somewhat faster: an edge that lies along a curved face (lane DEP)

- **Fixed: a Boolean or a chamfer with an edge along a curved face could be deaf to a cancel or a time limit for 20
  seconds and more** (decision 196101). Such an edge can give the intersection of a curve and a surface a quarter of a
  million points to start from, and they were put in order by OCCT's bubble sorts, whose work grows as the square of
  them. They are now sorted in the same order, to the bit, and a cancel is heard there. The results are the same. **Such
  a call can still take minutes, or longer,** where nobody cancels it. An obround pocket (23 by 12, 3 deep) with its rim
  chamfered by its whole depth went from 434 to 288 s; two ordinary rounded pockets chamfered by theirs (24 by 16 with
  corners of 5, 4 deep; 30 by 20 with corners of 3, 5 deep) took 22 and 24 minutes, and came out right; a hundredth
  less than the depth took 3 seconds. They can be cancelled.
