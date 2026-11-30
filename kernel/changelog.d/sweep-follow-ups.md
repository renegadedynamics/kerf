- **Fixed: the section measure of a multi-section sweep could take a point off a face as on it** (decision 12201).
  Whether a face is the whole of its parameter box, which spares the classifier, was decided from nine samples of each
  edge's curve; it is now proved from the curves' bounds, and a face it can't be proved for is classified as any other.
  No sweep's figure changes. The documentation of `construction.sweep-misses-section` now says the measure's samples are
  evidence, not proof: a sweep that strays from a section only between them isn't seen.
