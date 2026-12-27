### Fixed: a chamfer cut past the end of its edge into the wall the edge ends at (lane CHE)

- **Fixed: `Chamfer` of an edge that ends at an upright standing on the part could cut on into the upright, valid and
  without a word** (decision 87801). It happened where the edge runs away from the upright at a slope, or the upright's
  front leans out over it: OCCT carries the chamfer on through the faces round the edge's end. The chamfer now stops in
  the plane of the upright's side (or on its surface, where it is curved). The same holds for a concave edge, whose fill
  ran on past the wall it ends at. All sizes: one length, two lengths, a length and an angle.
- **Upgrade note: chamfers whose edge ends at a wall can come out smaller.** A slab with its corners cut at 45 degrees
  under an upright: 32607.95 before, 32608.370 now. In the worst case measured the chamfer took 9.255 where 4.023 is
  right. Edges that end square to a wall with a level edge are the same to the last bit, and so is every chamfer that
  doesn't end at a wall.
- **Some that were refused now build:** 17 of 206 refused single edges in 80 random bodies. None that built is refused.
- **Fillets are not changed**, nor `Kerf.Engine`'s own chamfer builder, which stays as OCCT's.
- **Known misses, not new:** an edge whose side face runs on smoothly into a round below a wall that steps back still cuts
  0.012 too much on 5; half the rim of a cylinder that ends at two walls is still refused.
