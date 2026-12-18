### Fixed: touch points and curves near a sphere's pole (lane TTR)

- **A sphere resting on a cylinder now touches it at a point.** `Section` and `SectionCurves` gave nothing for a sphere
  touching a cylinder from outside: the point was dropped, silently (decision 93301).
- **A sphere and a cylinder whose curve passes near the sphere's pole meet in the right curves** (decision 93302).
  Near Viviani's curve (a cylinder r = 0.5 whose axis is 0.4999, 0.50001 or 0.5001 off a ball r = 1), the section was a
  success with no curves and only their end points. Nearby (0.497 to 0.4995, 0.501), the curves were up to 2% long. At
  0.49999 the section is now refused (`kerf.invalid-result`), not short. No Boolean on these pairs was silently wrong;
  two that were refused now build.
