### Fixed: lofted cones and cylinders can have their faces moved, and be hollowed with a branch or a bore (lane LCN)

- **Fixed: a post made by `Loft` of two circles was refused by `OffsetFaces`, and by `Offset` with openings once a branch
  or a bore was on it** (issue 226; decisions 86401 and 86402), where the same post from `Cone` was not. New in 0.13.0,
  which makes such a loft one exact cone or cylinder. Both now give the same volumes: 18 and 14 over 60 with a branch of
  6, hollowed by 1.5 from the foot, 10087.485; its top up by 1, 49119.015; its side out by 0.5, 51576.147. The same goes
  for lofts of several circles on one axis, `Straight` lofts, and such lofts read back from STEP.
- **Known differences, not new** (decision 86402): a loft to a point is still made of B-spline faces, and moving its faces
  is refused; so is moving some faces of a smooth loft of polygons or rounded rectangles, where a `Straight` loft of the
  same sections works.
- **Fixed: a post of cones that meet at a slight angle, under 5.7°, is hollowed and offset exactly**, by `Revolve` as by `Loft`
  (kernel decision 86404). Many were refused, or built with a grown tolerance.
- **Fixed: `Draft` of one side of a loft with rounded corners could be wrong, and said nothing** (kernel decision 86405): 73583.674
  for 72829.462. It is now refused with `modeling.draft-failed`, saying that the corners weren't drafted with it. An extrusion's
  corners go with its side, as before.
