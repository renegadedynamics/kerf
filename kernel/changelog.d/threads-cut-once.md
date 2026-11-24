- **A split face whose surface meets itself along its boundary is rebuilt with closed wires, so threads cut as Swarf
  cuts them no longer fail "Unorientable shape"** (decision 9601; Swarf's request 44). The Booleans' face builder told a
  vertex apart by its place on the face only at a seam; a face ruled between a helix and the same helix a pitch higher
  (a thread's wall) has one vertex at two of its corners, and where the face was split the builder closed a loop there
  that was closed in 3D and open on the face. **Behaviour changes, each a failure that is now a right result:** a
  threaded hole's sleeve (a cylinder less a screw of faces ruled between one-turn helices, its core and a bore) failed
  `result.invalid` in 20 of 224 cases from M3 to M12, and in 28 of 224 with the lead-in cone in the same cut; all 448
  now succeed first time, valid, at the volume worked out independently. Faces of other kinds are rebuilt as before.
