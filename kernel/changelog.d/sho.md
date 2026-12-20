- **Fixed: a small part's offset, thick or hollow solid that failed, or came out not valid, is made again on a copy
  scaled up by a power of two** (decision 99201). The engine's tolerances are absolute, so a part 0.1 mm across is
  worked on far more coarsely than one 100 mm across: OCCT's CHE900 part scaled by 1e-3, hollowed by 5e-3, came out a
  solid that isn't valid (refused checked, returned unchecked), and a 10 mm box scaled by 1e-4 failed. `Offset`,
  `ThickSolid` and `Hollow` now retry a part whose box diagonal is under 10, after a failure of accuracy (not a refusal
  such as `offset.faces-meet`), on a copy scaled by the least power of two that brings it to 100 or more, the distance
  and tolerance scaled with it; the result is scaled back exactly, checked at the part's own size as any result is, and
  its history refers to the caller's part. CHE900 by 1e-3 is now the 5 mm wall's 2.12816e-3, valid, checked or not.
  New info `offset.scaled` (values `exponent` and `factor`, never a length) says the retry was used, or, after a
  failure, that it failed too (CHE900 by 1e-2 and 1e-4 stay refused); unchecked (`CheckResult = false`), a small part's
  result is checked valid so its invalid solid can be retried, and is said with `offset.scaled` as a warning where the
  retry failed too. The retry's result passes every check a first run's does at the part's own size, unchecked too
  (except that faces that meet are never retried). Parts 10 across or more, and every first run that succeeds, are
  unchanged. CHE900 by 1e-3 is a knife edge: moved by 0.1 to 1000 it fails at its own size and scaled (decision 98502's
  pipe fits aren't monotone); plain small boxes build anywhere from the origin to 1e4 away.
