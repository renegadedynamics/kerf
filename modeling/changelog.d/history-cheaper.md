- **A part's history costs about a third of what it did** (K7c; decision 32713). Who made each face, edge and vertex
  (what `FacesMadeBy`, `EdgesMadeBy`, `VerticesMadeBy` and `Trace` read) is now kept as one shared credit for every
  sub-shape credited alike, and where a sub-shape came from is held without keeping the geometry of every face the steps
  since rebuilt. On long chains of holes, fillets, Booleans, patterns, shells and tapers, what the final part keeps for
  this falls by 64% to 70%, and with every step's result held, by 57% to 61%. Every answer is the same, compared answer
  by answer before and after; time is unchanged.
- **`Trace` finds what a step made in that step's object after `part.Mirror(plane)`, `Scale`, `Rotate(…, transform: true)`
  or `Clean()`** (decision 32714). It answered none there, though `FacesMadeBy` said the object made those faces; asked of
  the object before the transformation, it still finds them as they were.
