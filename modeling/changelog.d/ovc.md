### Fixed

- **A repaired shell many times too thick is refused** (kernel decision 95801): `Hollow`, `Offset` and `Thicken` no longer
  return a result holding more than its thickness times the area of its faces, nor one with faces beside its solid. Seven
  ellipses lofted to square ends (one joined side face) hollowed outwards by 0.3 with its top open came back as a valid
  solid of 7891 where the wall is 849.6; it now fails with the kernel's "isn't valid" (with lane THK's fix of the offset
  it is the wall).
