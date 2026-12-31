### Fixed: hollows that were right and were refused

- **`Hollow` outwards of a tray with a shallow valley in its floor, one side of the floor open, is made again** (kernel decision 96151): it was refused
  as too thick. 0.13.1 made it.
- **A mitred `Hollow` of a low step, rib or slot whose riser the wall and the round at its foot just use up is made again** (kernel decision 96153), such as
  a wall of 3 beside a riser of 6 with a round of 3: it was refused as having a face that couldn't be meshed. 0.13.1 made it.
- **`Hollow` and `Offset` inwards of parts whose moved faces leave slivers beside the room are right** (kernel decision 96152): some hollows of slotted
  bars, crossing plates and plates with holes were refused, though 0.13.1 made most of them, and `Offset` counted the slivers in with nothing said.
