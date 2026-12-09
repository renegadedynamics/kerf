- **`boolean.made-again-closed` says whether the result is exact** (decision 64001): the warning carries the value
  `exact`, 1 where one of the ways made again is the result and its faces have no gap at all (made from the inputs as
  given, valid, checked, with the first's volume and area to 1e-6: as sure as a Boolean never made again), 0 where the
  first result stands or gaps remain; and `gaps`, `input-gaps` and `gaps-left`, the counts its message gives. The code
  and the message are unchanged, so a program that read only the code still can; one that took every such warning as
  doubt can now trust those with `exact` 1.
