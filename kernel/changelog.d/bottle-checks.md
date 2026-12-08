- **`face.ParameterClassifier(tolerance)`** (decision 7802): a `FaceParameterClassifier` that classifies many points of a
  face by their parameters, each as `Face.Classify(Point2D)` would, with the face's wires sampled once for them all. Only
  its holder keeps it; it is safe to share between threads. New public API.
- **Quicker, with the same results:** a distance to a face on a plane keeps its edges' proved gaps (decision 7801), where
  it proved them again at every call; a face's box keeps whether the face has an edge it can't read (decision 7803). Each
  result is the same, bit for bit.
