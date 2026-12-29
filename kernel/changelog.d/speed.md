### Faster: Booleans on parts with narrow curved faces (lane SPEED)

- **Faster, the same results to the bit: the check of a Boolean's result, and `SolidClassifier`, on a part with narrow faces
  between spline edges** (decision 95451). A point of a face to aim a line at is asked of the face first, and of the
  solid's edges only if it is in the face. A handle joined to a shelled and rounded cup: 10.5 s, now 5.1 s.
- **Faster, the same results to the bit: a smooth network surface is proved free of folds once, not twice** (decision 95452),
  where `Surfaces.Folds` is asked of the very surface `Surfaces.Gordon` gave. A small uneven network: 0.49 s, now 0.37 s.
