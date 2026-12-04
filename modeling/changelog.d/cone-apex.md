- **Fixed: a pointed cone's side thickened outwards was a success reaching the whole space** (kernel decision 6801;
  Swarf's request 68). `Operations.Thicken` of the side of `Solid.MakeCone(10, 0, 20)` by 2 gave a part with a volume of
  3.7e102 and a box of ±1e100, with nothing said. It now gives the thick cone with its sharp tip, 1671.27663, as it does
  with the tip down, for a cone made by turning a line, and for a cone's shell. A thickening the kernel finds reaching
  too far fails, with `result.invalid`, or across a cone's apex with the kernel's `offset.cone-apex`, saying where the
  apex is. **What a caller does:** nothing.
