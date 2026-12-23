### Fixed: sweeps through several circles thinner between them; what a sweep does between and past its sections measured (lane SWI3)

- **Fixed (results change): a sweep through several circles whose seams the frame, or their own placement, turned apart by
  up to 36° came out thinner between them** (decision 83201; issue 118): two discs of radius 5 under a rail turning 30°
  made 2251.0 for a cylinder of 2356.2. The circles' seams are now lined up before the sections are paired. Sections that
  aren't full circles, a circle beside one, and two circles whose seams already meet or lie further off sweep as before. Three or more circles in a row are lined
  up however far apart their seams are: some of those were wrong too, or refused, and they may have fewer faces.
- **New: `SweepOptions.TurnCircles`**: whether circles are so turned; by default they are, and swept as given where that
  fails (decision 83201).
- **New: `SweepMeasure.Through`** (`SweepThrough`): how far a sweep through several sections runs on past the first and the
  last (decision 83202; issue 116).
- **New: `SweepMeasure.RailPass`** (`SweepRailPass`): where an auxiliary spine passes so near the spine that the sections
  turn over (decision 83204; issue 117).
- **New: `SweepThrough.Spans`** (`SweepSpan`, `SweepStray`, `SweepSize`): how far it swells, narrows and turns between each
  two sections, and `SweepThrough.LargestLean`, how far it leans between them (decision 83203; issue 115).
- **New: `SweepThrough.WallsTo`** (`SweepWalls`, `SweepWall`): the wall between two sweeps along one spine, an outline and a
  hole or two holes: its thinnest, what it is proved to keep, and where one runs through the other (decision 83205; issue 114).
- **New: `SweepThrough.Crease`** (`SweepCrease`): the crease a sweep through several sections makes where its closed spine
  starts and ends (decision 83206; issue 121).
