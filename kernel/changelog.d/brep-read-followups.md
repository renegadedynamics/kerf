- **A BREP read counts the sub-shapes its table of shapes lists as it reads them, and refuses past
  `ReadLimits.MaxSubShapes`, 10,000,000 by default** (decision 6201, Swarf's FreeCAD requests). Each entry of the table
  lists the shapes it holds, and the read builds each as it reads it, so one entry could name millions, bounded only by
  the data's bytes: a shell naming one face 20,000,000 times, 683 KB zipped, held 4 GB before the read's walk refused it.
  Each name is now counted before it is built, in text and binary, in every entry whether the root uses it or not, and
  refused with `exchange.limit-exceeded`, its `count` and `limit`: that shell in 1.6 to 2.3 s at a peak of 1.2 GB (its
  117 MB of text, decoded, counts in it), and one of 40,000,000 names, which ran out of a 6 GB heap, in 3.6 s at 1.7 GB.
  OCCT's 2,376 BREP files list at most 9,723; 20,000 distinct boxes list 1.24 million. Reading a sub-shape's reference
  allocates 60% less than it did (one buffer for the table, cleared for each). **Breaking:** BREP data listing more than 10,000,000 sub-shapes, which was read, is
  refused: a caller reading so large a shape raises the limit.
- **New: `BrepBudget`, what several BREP reads may make and walk together, and what each counted** (decision 6202). A
  caller reading many shapes into one document passes one budget to each read (`Brep.Read(stream, limits, budget,
  token)`, and `ReadAsync`): each read is bounded by what is left of its placement items, walk steps and sub-shapes as
  well as by its own limits, and is charged what it counted, so the document is bounded as a whole in one read of each
  shape, by Kerf's own counts. `PlacementItemsUsed`, `WalkStepsUsed` and `SubShapesUsed` report them; a budget of
  `long.MaxValue` bounds nothing and reports. A read refused by its own limit charges only the work it did before the
  refusal, at most that limit. A read refused past what was left of the budget says so in its words
  (`BrepBudget.SubShapes`), its `limit` what was left, and `Exceeded` names the allowance (`BrepCount`). A budget is
  charged by one read at a time; a second read given it at once throws `InvalidOperationException` (`ReadAsync`'s task
  faults with it).
- **Cancel is heard within one entry of a BREP table** (decision 6203): every 4,096 sub-shapes an entry lists, as it is
  read (text and binary) and in the walks that count it after, where an entry of 4,000,000 names was read whole and deaf
  for up to 2.2 s: heard now within 5 ms.
- **`Brep.Read` writes nothing to the console** (decision 6204). Where OCCT's readers print a line to standard output
  ("Not a TShape table", "File was not written with this version of the topology", "Not a surface table" and the
  others), a read through `Brep.Read` keeps it and gives it in its failure ("The BREP data holds no shape. Its reader
  said: "Not a TShape table"."). Engine reads outside `Brep.Read` (Draw's) still print it, as OCCT does. **Breaking
  (loud):** a read that kept such a line and still made a shape (a box whose `Locations` header is misspelt), which was
  read, is refused, `exchange.malformed`, as the shape after a misplaced table may not be the data's.
- **A BREP shape whose root is placed with a scale is read with the warning `exchange.root-scaled`, giving the
  `scale`** (decision 6205; `Brep.RootScaled`). Kerf makes the scale part of the geometry (decision 2452), which it did
  without a word; a caller that places the shape as the data's unscaled one, or wants it refused, now knows. The
  refusal of its copy past `MaxExpandedShapes` gives the `scale` too. Two of OCCT's 2,376 BREP files have a scaled root,
  and read as before, with the warning. **Breaking (diagnostics):** such a read's `Diagnostics`, empty before, holds the
  warning; a caller taking an empty list as nothing to say sees it.
- **A BREP text reference whose orientation isn't one OCCT writes is refused** (decision 6206): OCCT reads `+`, `-`,
  `i` and `e`, and took any other character's reference as the shape the table holds, so `x25 0` read as a forward
  reference without a word; `exchange.malformed` now, as the binary reader already refused. **Breaking (loud):** such
  data, which was read, is refused.
