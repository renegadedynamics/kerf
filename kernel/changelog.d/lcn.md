### Fixed: a cone or cylinder whose seam is a segment in its parameters couldn't have its faces moved (lane LCN)

- **Fixed: `OffsetFaces` and hollows refused a sound cone or cylinder for how its seam was written** (issue 226; decision
  86401). Where the seam's curve in the face's parameters was a segment (a Bezier or B-spline of degree 1, as lofts and
  some files have) rather than a line, moving the side, or a face beside it, was refused ("the moved faces don't make one
  solid"), and so was hollowing it with a branch or a bore. Such a segment is now read as the line it is. Shapes already
  saved, and STEP files, with such seams work too. No result that was built before changes.
- **Fixed: the same for the kernel's ruled lofts** (`Sweeps.Loft` with `Ruled`; decision 86403), of circles, and of outlines
  with lines and arcs: their edges from section to section are now lines run by their length, as a primitive's are. Drafts
  of such lofts build too. **Results change:** the parameter of such an edge runs from 0 to its length, where it ran from
  0 to 1; its points are the same.
