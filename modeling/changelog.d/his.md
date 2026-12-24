### Fixed: `ModelHistory` called edges and vertices removed that were still there (lane HIS)

- **Fixed: `ModelHistory` after `Draft`, `Fillet`, `Chamfer` and `Offset` of solids** (kernel decisions 74001 to 74003).
  A draft lost 626 of 2,719 edges over 300 random parts, though every one was in the result; a fillet or chamfer lost 224
  of 10,729; an offset could tie a vertex to one far away. A tapered extrusion's record is now complete too: 43 of the
  same parts had none.
- **Fixed: what the kernel says nothing of is no longer called removed** (kernel decision 74004). `IsRemoved` is false for
  it, `Modified` is empty, and it isn't in the result: its fate is unknown.
- **Fixed: `Draft` failed with "An empty Shape has no center"** where the face that couldn't be drafted wasn't one of
  those given. It now says what failed.
- **Results change:** histories only, and what is found through them. The shapes made are the same to the bit.
- **Cost:** a mitred offset and `OffsetFaces` take about 1.3 times as long on small parts (about 8 ms more); drafts,
  fillets, chamfers and round offsets are unchanged within what could be measured.
