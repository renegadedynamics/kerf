- **Booleans say when they were made again to close their faces:** the warning `boolean.made-again-closed` (kernel
  decision 7703), in `Diagnostics` from `Add`, `Subtract` and `Intersect` and raised to `Warnings` from the others, where the
  first result had gaps in its faces' boundaries inside a vertex's tolerance and the kernel made it again, up to four
  ways, which is slow. A face crossed almost tangentially, as a thin band grazing a curved face, is the usual cause.
- A Boolean's check reads the volume of an object or tool measured before at any rigid placement, and `Volume` of a part
  that isn't placed reads what the kernel measured of it (a Boolean's result, a loft), rather than integrating again
  (kernel decision 7701): the same figures, quicker on chains of Booleans and on parts moved about.
