- **Fixed: a pointed cone's side thickened outwards was a success reaching the whole space** (kernel decision 6801;
  Swarf's request 68). `Operations.Thicken` of the side of `Solid.MakeCone(10, 0, 20)` by 2 gave a part with a volume of
  3.7e102 and a box of ±1e100, with nothing said. It now fails with the kernel's `offset.cone-apex`, saying where the
  apex is ("The thickened solid is wrong: a conical face comes to a point at (0, 0, 20), its apex, …"); so does a
  shell holding such a face, thickened face by face. Half a cone's side, and a tapered extrusion's rounded corner, build
  as before, their tips sharp. **What a caller does:** nothing; a thick cone can be made as one cone less another.
