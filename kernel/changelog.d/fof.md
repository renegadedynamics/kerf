### Fixed: rounds that overlap a neighbouring round (lane FOF)

- **Fixed: a fillet beside another round it overlaps could keep both whole where they cross, one inside the other**
  (decision 87102): valid, nothing said, and what the two share in the volume twice (up to 0.13 of 46,713 in the
  parts tried: slots, squares and round bosses or holes close together, both feet or rims rounded). Such a part is now the ball rolled on
  up the other round where that is proved, and otherwise fails `fillet.reaches-feature`, saying that the two overlap.
- **Two round edges of one face whose fillets overlap are built in one call** (decision 87104). They failed with
  `fillet.failed`, and could only be made one after the other.
- **Upgrade note:** some calls that gave a part now fail. In every one of the parts tried the part had the overlap twice, by as
  little as a millionth.
- **Not a fault: the larger foot first and then the smaller can hold more than the two feet joined** (decision 87101, which corrects
  86603). The smaller's ball rolls on up the larger's foot, which is tangent to the plate; the part matches that ball to about 1e-5.
- **Known miss:** `Fuse` called on its own on two such feet can count the overlap twice, with no warning.
