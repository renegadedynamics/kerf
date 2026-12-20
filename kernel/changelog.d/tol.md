### Changed: Kerf.Modeling's tolerance policy (lane TOL)

- No kernel API changed. Kerf.Modeling's defaults now follow one size rule per operation type (decisions 97801 to 97809);
  the kernel's own defaults (`FilletTolerances`, `OffsetOptions.Tolerance` 1e-4, `SweepOptions.Tolerance`) are unchanged
  and are what a kernel caller gets.
