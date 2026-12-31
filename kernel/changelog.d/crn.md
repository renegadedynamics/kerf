### Added: chamfers as wide as the face beside them (lane CRN)

- **A chamfer that uses a face up exactly now builds** (decision 189601): round or along the rim of a pocket or basin as wide as the rim, down to a
  pocket's floor or the plate a boss stands on, two chamfers that meet in the middle of a face, and an arc's chamfer the whole height of its wall. The
  face is gone from the result, with no strip left.
- **Chamfers round a basin whose walls lean differently now build at every corner**, also where its walls are flat splines, as a ruled loft makes them
  (decision 189603). The chamfered part then has planes where those walls were.
- **A refusal of one length gives the most that fits in more cases** (decision 189604), and that length builds.
- **Results change:** a chamfer within the tolerance of its limit on an arc's wall gave a strip less than 1e-7 wide, and now gives none. Two chamfers a hair
  past where they reach a leaning face's corner could leave that corner standing, a wrong part; they now give the right one or are refused (decision 189605).
  Some chamfers that ran on past their edge's end into a wall, with a warning, as in lofted pockets with a sloping floor, now stop at it (decision 189606).
- **Not changed:** past the end of a face a chamfer is refused, except where it was built before (decision 189602).
- **`fillet.through-wall` is now given where a chamfer opens a slit or a hidden space behind a flat wall beside its edge** (decision 189607). No shape
  changes. `FindMaximumChamferDistance` stops at that wall: 1.8 where it gave 4 on a block with a T slot inside.
