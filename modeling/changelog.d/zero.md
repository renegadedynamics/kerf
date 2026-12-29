### Fixed: an offset inwards that leaves nothing

- **`Offset`: a solid moved inwards by half of what its walls are across could come back as made, with a volume of 0**: its two sides laid on each other.
  It's now refused with `kerf.invalid-result`, "it holds nothing" (kernel decision 89310; 0.13.1 too).
