- **Breaking: every offset refuses the tangent join, `JoinKind.Tangent`, with the new `offset.join-refused`**
  (`OffsetOperations.JoinRefused`; decision 3205, the owner's ruling of 24 November 2026 on decision 1960). OCCT names the
  join but never built it: in the plane it gave the intersection join's result on 613 of 638 cases tried and nothing on
  22 (outwards from a triangle or a star), and in 3D neither join step ran. `Offset`, `Thicken`, `ThickSolid`, `Hollow`
  and both `Offset2D`s (an `OffsetOptions` or `Offset2DOptions` with `Join = JoinKind.Tangent`) now return a failed result
  with it before anything is made, where they gave a mitred offset, nothing, or a solid built with no join step;
  `OffsetVolumes.Check` and `CheckFaces` return it as their error. A value that isn't one of the enumeration's (`(JoinKind)7`)
  throws `ArgumentOutOfRangeException`, as misuse. The enumeration keeps `Tangent`, as OCCT's has it. **What a caller does:** join with
  `JoinKind.Intersection` where it passed `JoinKind.Tangent` (what the plane's offsets mostly gave), or `JoinKind.Arc`.
  Kerf.Modeling's `Kind` already had no tangent join (decision 1982), so nothing through it changes.
