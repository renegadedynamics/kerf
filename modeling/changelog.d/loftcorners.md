- **Breaking: automatic corner matching chooses better and the same however a loft is drawn** (decision 89509). Where
  neighbouring sections have different numbers of corners:
  - A reflex corner (one turning inwards, as an L's notch) is joined only to a reflex corner, never to a convex one: a
    T to a square now joins the T's foot to the square's bottom corners, untwisted.
  - A join that would move a corner more than 0.15 of a turn in place round the loft is left out; that corner lands
    within the other section's edge instead. A long L or a Z to a triangle no longer twists its faces across 68° or 154°.
  - Matches that tie go to the one with the least twist, then the one whose connectors all turn least, so the result no
    longer depends on which vertex each section is drawn from, or on mirroring the loft. A 2:1 rectangle to a hexagon is
    now untwisted and symmetric, and a dodecagon to a triangle twists 5°, where either could take 15° by start vertex.
  - Lofts that change: only lofts with such a pair, where the choice was poor or a tie, for example a hexagon to a square
    (the same volume, now untwisted). An L to a square keeps its volume but is now twisted 11.25°: its notch isn't
    joined to the square's corner. Every loft whose neighbouring sections have as many corners builds the poles it
    built before.
- **`RailsByHeight` builds Straight and NoOvershoot lofts through inner sections in far fewer poles** (decision 89510).
  The rails are fitted with a crease (Straight) or a curvature break (NoOvershoot) at each inner section, as the loft
  has. Bowed rails twisted 30° through four or five sections, Straight, were refused as `modeling.loft-not-proved`;
  they now build. Where such lofts built before, they now take a fifth to four fifths of the poles.
- The refusal for rails that leave a section with a condition at different speeds (`modeling.loft-rail-against-end`)
  now names `RailsByHeight` as a remedy.
