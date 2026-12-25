### Fixed: Booleans of round wires and rings that ignored each other (lane BUX, issue 207)

- **Fixed: a bent round wire sunk into a ring could come out of a union as two solids, and a cut could take nothing off,
  with no error** (decision 84801). Where the curve in which two tori cross ran over a seam, its short piece past the seam
  could be missed. It is now found. OCCT 8.0.1 has the same fault.
- **Fixed: a pipe shell round a right corner could leave the two tubes untrimmed, through each other** (decision 84801), where
  they cross over their seams, as an elliptic profile's can. OCCT 8.0.1 does this too.
- **A union, cut, common, split or partition whose faces cross but aren't divided there now fails**
  (`boolean.section-edge-lost`, checked or not; decision 84802). Before, the edge could be in the result without dividing
  anything, and the check took it for kept. Splits and partitions are now checked too, and an unchecked section fails where
  its curve stops while the faces go on crossing.
- **Results change:** some Booleans that succeeded now fail, each wrong when counted by points. Results that were right are
  the same to the last bit in the 4,728 compared.
- **Known limits** (decision 84803): a union with `CheckResult = false` can still take a solid that touches another for a hole
  in it. The checked union, the default, was right or refused in each case found.
