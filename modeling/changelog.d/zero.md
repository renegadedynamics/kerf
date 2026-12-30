### Fixed: an offset inwards that leaves nothing

- **`Offset`: a solid moved inwards by more than it is deep could come back as made, with a volume of 0**: two of its faces laid on each other, alone or beside another solid.
  Such a result is now refused with `kerf.invalid-result`, "it holds nothing" or, of several solids, "one of its 2 solids holds nothing",
  or with why it can't be made where that is found, as `offset.faces-meet` (kernel decision 89310; 0.13.1 too).
