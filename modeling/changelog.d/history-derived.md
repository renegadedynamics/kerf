- **A behaviour change: a shell's walls offset from the walls it keeps are its own** (the owner's rule B; decision
  32715). A face, edge or vertex made from one of its own kind belongs to the step that made it wherever the one it was
  made from is still in the result, and stands for it, keeping its maker, where that is gone. So `FacesMadeBy(shell)` on
  a box shelled inwards with its top open gives the 5 inner walls and floor, where it gave none, matching `Select.Last`;
  the box keeps its 6 faces (the walls kept and the rim), 11 with `MadeByIncluding.Generated`; and the inner edges and
  corners are the shell's. Outwards, the shell makes its outer walls and the rounds between them. A solid's `Offset` is
  unchanged.
