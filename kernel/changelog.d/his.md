### Fixed: the history of drafts, fillets, chamfers and offsets (lane HIS)

- **Fixed: a fillet or chamfer could call an edge or vertex removed that is still in the result** (decision 74001).
  Over 300 random parts, 109 of 5,370 edges a fillet kept and 115 of 5,359 a chamfer kept were lost this way.
- **Fixed: a draft said nothing of edges and vertices** (decision 74002). Its history now says what each became.
- **Fixed: an offset could tie a vertex to one far from it** (decision 74003), such as the other end of a cylinder's
  seam, more than 12 mm away in one case. Where the right one can't be told, the history now names none, and doesn't
  call the vertex removed.
- **Fixed: a round offset called the edges and corners its faces' offsets still meet in deleted** (decision 74003):
  every edge of a box offset inwards, and every concave one outwards. The new edge is now generated from the old, where the
  two faces share one edge before and after, in the same place along both; otherwise what became of it is unknown, not a deletion.
- **Fixed: a fillet or chamfer done in several steps lost the removal of an edge or corner that had generated something**
  (decision 74001). The histories of Booleans, sections and splits, `ShapeHistory.Then` and `Compose` are unchanged.
- **Results change:** histories only. The shapes made are the same to the bit.
- **Known misses:** a new rim edge of a fillet that runs along an old edge isn't named from it.
- **Cost:** on a busy machine, the fastest of two or three rounds: a mitred offset 37 to 44 ms, `OffsetFaces` 30 to 40 ms and a
  round offset 131 to 150 ms on small parts. Drafts, fillets, chamfers and a 100-hole plate differ by less than the noise.
