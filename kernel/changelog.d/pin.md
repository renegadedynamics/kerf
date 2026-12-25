### Fixed: fillets and chamfers that lost a pin, boss or pocket they reached (lane PIN, GitHub issue 219)

- **Fixed: a fillet or chamfer of every edge round a face could remove a pin standing on it** (decisions 86101 to
  86105), valid and without a word, where the blend reached the pin's foot. The same went for all kinds (one radius or
  length, two lengths, variable, constant throat, rolling ball), on flat and round faces. It now fails with the new
  `fillet.reaches-feature`, which names the feature and, where the faces are flat or square to one another, the size
  under which the blend keeps clear of it (its `limit`). A fillet over that size still builds where its ball can rest
  against the foot of a boss and leave it whole, as before; a chamfer that climbed a rounded foot, leaving most of its
  own cut undone, is refused.
- **Fixed: pockets and holes a blend reaches are cut through it.** Many were refused and a few came out filled in or
  with the ball resting on their rim. On convex edges the answer is now the part's blend without them, less them, as if
  they were drilled after it; posts on a floor stand in the floor's own round the same way, and so does a post in a pocket
  whose floor edge is filled: the fill goes round its foot, and the result is the filled pocket with the post joined to
  it. On 1,674 blends of the test corpus 51 that failed are built, and 9 that built changed.
- **Upgrade note: some blends that succeeded now fail with `fillet.reaches-feature`**: those that had lost a feature,
  and chamfers that had come to rest against a boss and cut into it. Use a size under the `limit`, or add
  the pin after the blend. `FindMaximumFilletRadius` and `FindMaximumChamferDistance` now stop where a pin would be
  reached, and go on past a hole.
- **Cost:** none measurable for a fillet with no feature in reach, up to 0.7 ms for a chamfer. A blend that reaches a
  feature and was right takes up to 1.8 times as long; one that was wrong or failed, and is now built or refused properly, 5 to 30 ms
  more on small parts. A few
  that fail either way take seconds more (5 of 354 on the corpus), as the part without the feature is tried too.
