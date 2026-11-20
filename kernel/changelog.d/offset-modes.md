- **Breaking: `OffsetOptions.Mode`, `OffsetOptions.SelfIntersection` and the public enum `Kerf.Offsets.OffsetMode` are
  removed, as nothing but the skin was ever built** (decision 9801; the owner's "wrong must be loud"). OCCT's offset
  takes a mode and a flag to remove self-intersections and uses neither, so asking for a pipe (`OffsetMode.Pipe`), both
  sides (`OffsetMode.RectoVerso`) or self-intersections removed gave the skin offset, with success and no diagnostic, on
  every path that takes `OffsetOptions`: `Offset`, `ThickSolid`, `Hollow` and `Thicken`. **What a caller does:** delete
  `Mode = OffsetMode.Skin` and `SelfIntersection = false` where they are set, which changes nothing; code that set
  `Mode = OffsetMode.Pipe` or `OffsetMode.RectoVerso`, or `SelfIntersection = true`, was given the skin offset and kept
  no self-intersection out, and now doesn't compile, so it can be changed to ask for what is built. For both sides of a
  face or shell, thicken it each way (`Thicken(t)` and `Thicken(-t)`) and fuse the two, as Kerf.Modeling's
  `ThickenOptions.Both` does. Results are unchanged. `OffsetMode` is internal to the engine again
  (`Kerf.Engine.Offsets`), keeping OCCT's signatures. Kerf.Modeling never set anything but the skin, and its public API
  doesn't change.
