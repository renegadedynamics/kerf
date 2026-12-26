### Fixed: `Fillet` and `Chamfer` that lost a pin, boss or pocket they reached (lane PIN, GitHub issue 219)

- **Fixed: `Fillet` or `Chamfer` of every edge round a flat top could remove a pin standing on it** (kernel decisions
  86101 to 86110), valid and without a word, where the blend reached the pin's foot. It now fails with
  `modeling.fillet-failed` or `modeling.chamfer-failed`, and the message names the pin and, where it can, the size under
  which the blend keeps clear of it; the kernel's `fillet.reaches-feature` follows, with that size as its `limit`.
- **Fixed: pockets and holes in the way are cut through the blend**, as if drilled after it, where many were refused.
  A post in a pocket whose floor edge is filled stands in the fill.
- **Fixed: `FindMaximumFilletRadius` and `FindMaximumChamferDistance` could give a size that `Fillet` or `Chamfer` then
  refused**, beside a ridge the ball rests against, as the search built with a looser tolerance.
- **Upgrade note:** a call that had lost a feature without saying so now fails. Use a smaller size, or add the pin after
  the blend. `FindMaximumFilletRadius` and `FindMaximumChamferDistance` stop where a pin would be reached, and go on past
  a hole.
