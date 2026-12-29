### Faster: Booleans on parts with narrow curved faces (lane SPEED)

- **Faster, the same results to the bit: `ClassifyPoint`, and the check of a Boolean's result, on a part with narrow faces
  between spline edges** (decision 95451). To choose where to aim a line, the classifier tries points of a face. It now
  drops those outside the face before it measures how far they are from the part's edges, which is the slow step. A handle joined
  to a shelled and rounded cup: 10.5 s, now 5.1 s.
- **Faster, the same results to the bit: a smooth network surface is proved free of folds once, not twice** (decision 95452),
  where `Surfaces.Folds` is asked of the very surface `Surfaces.Gordon` gave. A small uneven network: 0.49 s, now 0.37 s.
