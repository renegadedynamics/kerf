### Fixed: `ModelHistory` called edges and vertices removed that were still there (lane HIS)

- **Fixed: `ModelHistory` after `Draft`, `Fillet`, `Chamfer` and `Offset` of solids** (kernel decisions 74001 to 74003).
  A draft lost 626 of 2,719 edges over 300 random parts, though every one was in the result; a fillet or chamfer lost 224
  of 10,729; an offset could tie a vertex to one far away. A tapered extrusion's record is now complete too: 43 of the
  same parts had none.
- **Fixed: what the kernel says nothing of is no longer called removed** (kernel decision 74004). `IsRemoved` is false for
  it, `Modified` is empty, and it isn't in the result: its fate is unknown.
- **Fixed: a solid's round `Offset` loses no edge or corner its faces still meet in.** `Offset(box, -1)` called all 12
  edges and 8 corners removed; each now has its image, and `EdgesMadeBy` credits it to its maker. An offset face, edge or
  corner's source is now also `IsRemoved`, as after `Draft` and `OffsetFaces`, so records merged across an offset name only what
  is there.
- **Fixed: an offset that was repaired named faces, edges and corners the repair had replaced**, which aren't in the result.
- **Results change:** where two edges lie between the same two faces, or an edge has other neighbours than before (a chamfer
  beside it was swallowed), a round offset can't tell which is which. `EdgesMadeBy`
  and `VerticesMadeBy` then fail with `modeling.made-by-unknown`, as they did not before: the answers they gave left those
  edges out. `FacesMadeBy` answers as before.
- **Changed: one sub-shape of unknown fate no longer hides every maker.** Only what the record names nowhere, of the same kind,
  is unknown.
- **Edges and vertices derived through a sketch's or curve's fillet are now told**, where `EdgesDerivedFrom` and
  `VerticesDerivedFrom` failed with `modeling.derivation-unrecorded`.
- **Fixed: `Merge` with the record of a fillet, chamfer, offset or draft forgot that a shape was removed** if it had also
  generated something, in either step. It now says both. Merging a Boolean's record is unchanged (kernel decision 74001).
- **Fixed: `Merge` called a shape removed when only what it had made was gone.** Filling a hollowed box's cavity again "removed" the
  box's untouched bottom.
- **Documented: "unknown" as a state of `ModelHistory`.**
- **Fixed: `Draft` failed with "An empty Shape has no center"** where the face that couldn't be drafted wasn't one of
  those given. It now says what failed.
- **Shapes, labels, colours, tags and exported files are unchanged.**
