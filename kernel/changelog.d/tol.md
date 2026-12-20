### Changed: Kerf.Modeling's tolerance policy (lane TOL)

- **`ChamferOptions.Tolerance`** (new, decision 97810): how near its edges a chamfer's guide is kept where the chamfer is
  built again along its edges; null keeps 1e-7. Kept to 1e-9 of the edges' size, the tube a hundred and a thousand times
  the size is built right where 1e-7 refused it (`fillet.off-distance`).
- **The 3D offset's arc-join pipes are fitted to the offset's tolerance where it is tighter than OCCT's 1e-4**
  (decision 97811), so a shell can be checked to its own tolerance. A caller asking less than 1e-4 gets the closer pipes too:
  OCCT's `offset/shape/A1`, whose `offsetshape` returned the solid unchanged, now builds its 5 mm thick solid (decision 97812).
- Otherwise Kerf.Modeling's defaults now follow one size rule per operation type (decisions 97801 to 97809);
  the kernel's own defaults (`FilletTolerances`, `OffsetOptions.Tolerance` 1e-4, `SweepOptions.Tolerance`) are unchanged
  and are what a kernel caller gets.
