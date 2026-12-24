### Fixed: the history of drafts, fillets, chamfers and offsets (lane HIS)

- **Fixed: a fillet or chamfer could call an edge or vertex removed that is still in the result** (decision 74001).
  Over 300 random parts, 109 of 5,370 edges a fillet kept and 115 of 5,359 a chamfer kept were lost this way.
- **Fixed: a draft said nothing of edges and vertices** (decision 74002). Its history now says what each became.
- **Fixed: an offset could tie a vertex to one far from it** (decision 74003), such as the other end of a cylinder's
  seam, more than 12 mm away in one case. Where the right one can't be told, the history now names none, and doesn't
  call the vertex removed.
- **Results change:** histories only. The shapes made are the same to the bit.
- **Known misses:** in a round offset, a concave edge or vertex is still called removed though the two offset faces meet
  in a new edge. So is, rarely, a circle between a plane and a sphere in a mitred offset.
- **Cost:** a mitred offset and `OffsetFaces` take about 1.3 times as long on small parts (about 8 ms more); drafts,
  fillets, chamfers and round offsets are unchanged within what could be measured.
