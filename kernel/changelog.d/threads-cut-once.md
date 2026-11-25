- **A split face whose surface meets itself along its boundary is rebuilt with closed wires, so threads cut as Swarf
  cuts them no longer fail "Unorientable shape"** (decision 9601; Swarf's request 44). The Booleans' face builder told a
  vertex apart by its place on the face only at a seam; a face ruled between a helix and the same helix a pitch higher
  (a thread's wall) has one vertex at two of its corners, and where the face was split the builder closed a loop there
  that was closed in 3D and open on the face. **Behaviour changes, each a failure that is now a right result:** a
  threaded hole's sleeve (a cylinder less a screw of faces ruled between one-turn helices, its core and a bore) failed
  `result.invalid` in 20 of 224 cases from M3 to M12, and in 28 of 224 with the lead-in cone in the same cut; all 448
  now succeed first time, valid, at the volume worked out independently. Faces of other kinds are rebuilt as before.
- **The Boolean check proves wrong results that kept faces its builders couldn't use, and a cut by several tools is
  checked at points as a cut by one is** (decision 9602; the review of decision 9601). Where a section passes within a
  few tolerances of a vertex, the builders can be left with edges shorter than the tolerance and faces they can't join,
  and keep those faces as a shell of their own or as faces internal to a solid, or grow a vertex over the gap: a valid
  result of the wrong volume, which the check passed, as its point proofs asked only Booleans of one object and one tool
  and measured depth by the result's own tolerances. Now a result whose solid has a shell bounding no volume, or faces
  internal where no input's are, is wrong; a cut of one solid by several tools has its object's and tools' faces asked
  against the tools together, and points through the object's box; and a point that disagrees, deep by the inputs'
  tolerances but not by a tolerance the result grew for itself, means the result can't be shown right. **Behaviour
  changes, each a wrong success that is now right or a failure:** a thread's sleeve with the screw 1e-6 to 5e-6 from
  touching the blank's top (112 cases at M5, M6 and M10) gave the blank whole or less only its core, valid; each is now
  made again (`boolean.fuzzy-value`) and right. A three-start M10 thread that removed nothing now fails with
  `result.invalid`, "The cut's result can't be shown right: … its tolerance, 10.850852, which its inputs' don't explain, is
  too large to tell". **What a caller does:** nothing, unless it relies on such a Boolean succeeding: a new failure says
  the result couldn't be shown right. A cut by several tools costs more to check: a thread's sleeve by its screw, core and bore 27% to 53% more bytes and 30% to 60% more time than on the base, and a plate less 25 cylinders and spheres 14% more bytes; a Boolean of one object and one tool costs what it did.
- **The Boolean check asks points of the inputs' faces that lie on the result's boundary, and faces the result kept
  whole, against the other input** (decision 9603). It passed such points as agreeing, so a result that kept a piece of
  material bounded by faces deep inside a tool passed: request 44's box with the screw and core moved 1e-6 or 2e-6 along
  the axis kept a column of the blank inside the core, a second solid of 11.1, valid and a success. A point on the
  result's boundary that belongs inside or outside it, deep in or out of the other input, now proves the result wrong.
  **Behaviour changes, each a wrong success that is now right:** those cuts are made again (`boolean.fuzzy-value`) and
  right. **What a caller does:** nothing. A check costs 0% to 5% more bytes on ordinary cuts by several tools.
