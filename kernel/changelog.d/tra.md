### New

- **`HealingOperations.RaiseTolerances(shape, raises)`** (decision 96001): the shape with the tolerances of the vertices,
  edges and faces given raised to the values given, never lowered; an edge's vertices go up with it and a face's edges
  and vertices with the face. The input isn't changed: the result shares every sub-shape that didn't change, and its
  history maps each one that did. For callers that measured how far a part lies from where its tolerance says and state
  it. A larger tolerance is a wider fuzz for Booleans and checks near the part.
