### Fixed: lofted cones and cylinders can have their faces moved, and be hollowed with a branch or a bore (lane LCN)

- **Fixed: a post made by `Loft` of two circles was refused by `OffsetFaces`, and by `Offset` with openings once a branch
  or a bore was on it** (issue 226; decisions 86401 and 86402), where the same post from `Cone` was not. New in 0.13.0,
  which makes such a loft one exact cone or cylinder. Both now give the same volumes: 18 and 14 over 60 with a branch of
  6, hollowed by 1.5 from the foot, 10087.485; its top up by 1, 49119.015; its side out by 0.5, 51576.147. The same goes
  for lofts of several circles on one axis, `Straight` lofts, and such lofts read back from STEP.
- **Known differences, not new** (decision 86402): a loft to a point is still made of B-spline faces, and moving its faces
  is refused; so is moving some faces of a smooth loft of polygons or rounded rectangles, where a `Straight` loft of the
  same sections works.
- **Fixed: a post of cones that meet at a slight angle, under 5.7°, is hollowed and offset exactly**, by `Revolve`, `Cone` and
  `Cylinder` as by `Loft` (issue 249; kernel decision 86404). Many were refused, or built with a grown tolerance.
- **Fixed: `Draft` of one side of a loft with rounded corners could be wrong, and said nothing** (kernel decision 86405): 73583.674
  for 72829.462. It now takes the corners along, as an extrusion's does (66551.404). Where a file's edges aren't marked smooth it is
  refused with `modeling.draft-failed`, saying that the corners weren't drafted with it.
- **Upgrade note: `Loft` and `SurfaceLoft` mark their edges smooth where two faces run on into each other** (kernel decision
  86406), as extrusions, `Sweeps.Loft` and STEP files do. Shapes, meshes, fillets and offsets are the same. What changes:
  - `Draft` of one side takes the faces it runs smoothly into along: a slot's round end, drafted outwards by 2°, was drafted
    alone (17893.210) and now takes the rest of the ring (19130.515).
  - A side that several sections cut into flat bands is one side: `Draft` of any band, or of all, tilts the whole column, with any
    number of sections (kernel decision 86407). With four square sections the top band could be drafted alone about its own foot
    (77508.571). To draft one band alone, loft it as a solid of its own, draft that, and `Add` it to the rest.
  - Drawings give those edges as `LineKind.Smooth`, or `Seam` between two pieces of one surface, where they gave `Sharp`. A
    drawing that shows only `Sharp` edges and outlines no longer shows the eight uprights of a rounded prism.
  - Whatever selects or skips marked edges, as fillets and offsets do in choosing where to go on, may choose differently. None did
    in 26 lofts tried.
  - An edge smooth only in part of its length, and a real corner, stay unmarked.
