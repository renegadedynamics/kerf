- **Tags: modeling names on vertices, edges and faces** (decisions 83001 to 83005; the guide's section 4, "Tags").
  `part.WithTag("lid", face)` (and `WithTags`, `WithoutTag`) names sub-shapes of a `Part`, `Sketch`, `Curve` or
  `Assembly`; `Tagged("lid")`, `TaggedVertex`, `TaggedEdge` and `TaggedFace` find them, `ShapeList<T>.Tagged` in a
  selection, and `Selector.Tagged` as a selector step, written `Tagged("lid")`, which `Selector.For` offers first where
  a tag is on exactly what was picked. Placed copies (`Moved`, `Located`, `*`, `Rotated`, `Translated`, a new label or
  color) keep them; an operation that changes the shape doesn't, and asking what it made for one is
  `modeling.tag-not-carried`, never a guess (`Mirrored` doesn't; a mirror placement through `Moved` does). `FindRegions` and `FillOutline` carry the tags of the curves they are
  given to the faces' edges and vertices, every piece of a split edge included; a tagged vertex where two lines run on
  in one stays a vertex; a tag on a curve that encloses nothing is warned of, `modeling.tag-lost`, and changes
  nothing of the faces. Tags travel on objects: give `FindRegions` the `Curve` (`SketchSolution.ToCurve`), not its
  edges, which carry none (a tag asked of the result then says so). New codes:
  `modeling.tag-not-found`, `modeling.tag-not-carried`, `modeling.tag-ambiguous` (value `matches`) and
  `modeling.tag-lost`. Tags take no part in equality. Untagged objects and curves give exactly what they gave.
- **Breaking: `Selector.Apply` and `Selector.For` take the object (`IShape`), not a kernel `Shape`** (decision 83004):
  a kernel shape carries no tags, so a selector with a `Tagged` step can't be applied to one. Pass the object:
  `selector.Apply(part)`, not `selector.Apply(part.AsShape())` (or `part.Shape`); `Selector.For(part, picked)`. Code
  passing a `Part`, `Sketch` or `Curve` already compiles unchanged; code passing a kernel `Shape` still compiles, as a
  `Shape` is an `IShape`, and selects as before.
