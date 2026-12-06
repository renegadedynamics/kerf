- **A BREP read is bounded by what the data makes it do, and hears Cancel throughout** (decisions 5100 to 5104, Swarf's
  request 70). Data a few kilobytes long could make `Brep.Read` hold gigabytes or ignore Cancel for minutes: a table of
  placements whose products each keep a thousand items (953 KB ran out of memory at a 6 GB heap); sub-shapes placed by
  long chains, or listed many times over at each level (a wire listing an edge a thousand times in a face listing it a
  thousand times, and so up: a check that never ended, deaf to Cancel); thousands of curves on one edge (14 s); the
  faces of version-1 data, finished whether used or not (12 s from 217 KB); a scaled root over a million placed boxes
  (3.6 GB). Each is now counted before the work and refused past a limit, with `exchange.limit-exceeded`, its `count`
  and `limit`, in well under a second. **New: `ReadLimits.MaxPlacementItems`**, 2,000,000 by default: the items the
  table of placements makes. **New: `ReadLimits.MaxWalkSteps`**, 200,000,000 by default: the steps of the read's walks
  where the data's listings set their length (the check of every placement for a scale, each curve of an edge compared
  as another is added, each version-1 face's edge uses). **`ReadLimits.MaxExpandedShapes` now bounds BREP too**: the
  copy that makes a root's scale part of the geometry. Cancel is heard in each of these walks, and in reading a binary
  table of placements, within tens of milliseconds where it waited 12 to 117 s. OCCT's 2,376 BREP files read
  identically (shape, sub-shape counts, the BREP written back, text and binary, volume and area), with each limit at
  least five times what any of them needs. **Breaking:** BREP data past a limit, which was read, is refused: a caller
  reading a shape whose placements or listings are this large raises the limit. The engine's own guards met in a BREP
  read (compounds nested past 64, a compound walk past 100,000,000 shapes) are `exchange.limit-exceeded`, where they
  were `exchange.malformed`.
- **`Brep.Read` no longer throws on a root scaled past what the geometry holds** (decision 5104): a scale of 1e100,
  which threw `DomainErrorException`, is `exchange.malformed`, saying the scale; any other fault of the reader's own is
  `engine.fault`, never an exception.
- **A BREP placement that isn't rigid is refused, not squared up** (decision 5105): a shear or a scale that differs along
  its axes, which OCCT and Kerf made orthogonal without a word (a shear turned a box 45°), is `exchange.malformed` with
  the placement's number in the table (`placement`) and how far it departs from a turn (`departure`), at the root or
  anywhere below it, used or not. Rigid placements, mirrors and uniform scales read as before, and a turn written to ten
  or more significant digits (OCCT writes fifteen) reads alike at the root and below it, squared up to the turn, where
  below the root one written to fewer than about fourteen was refused as "a scale". **Breaking:** such data, which was
  read squared up, is refused.
- **A BREP placement item to a power past 1,000 either way is refused** (decision 5106): `exchange.malformed`, with the
  placement's number (`placement`) and the power (`power`), as the table is read. No writer writes one (OCCT writes
  each datum with its item's power, and none of its data holds a power past 1), and each item composed in the read's
  walks works out its turn to its power, so 22 KB whose items held the power 2^30 + 1 walked for 35 to 48 s within
  `MaxWalkSteps`. **Breaking:** such data, which was read, is refused.
