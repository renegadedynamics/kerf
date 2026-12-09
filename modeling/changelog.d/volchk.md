- **`DraftPrism` through all, or up to a face, goes through from a profile off the part and with a taper** (the
  kernel's decision 43001): a profile above or below the part cut short or nothing (a square of 0.5 at 1.5 above a
  block of 1 cut half through; at 3 above, nothing), and a taper left a skin across the hole's bottom; each result was
  valid.
- **`Draft`, `DraftPrism` and `SplitByPerimeter` take the kernel's check by volume** (decision 43002): a result wrong by
  a large part of the part fails `kerf.invalid-result`, where only its validity was checked; and a `DraftPrism`
  pocket whose cut took nothing away is made right where Kerf's own Boolean can make it, or fails so.
