- **Quicker, with the same results:** a distance to a face on a plane keeps its edges' proved gaps (decision 5001), where
  it proved them again at every call; `Face.Classify(Point2D)` keeps a frozen face's classifier for its next point
  (decision 5002); and a face's box keeps whether it has an edge it can't read (decision 5003). Every result is the same,
  bit for bit. Nothing in the public API changes.
