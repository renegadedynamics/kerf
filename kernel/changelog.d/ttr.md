### Fixed: touch points and curves near a sphere's pole (lane TTR)

- **A sphere resting on a cylinder now touches it at a point.** `Section` and `SectionCurves` gave nothing for a sphere
  touching a cylinder from outside: the point was dropped, silently (decision 93301).
- **A sphere and a cylinder whose curve passes near the sphere's pole meet in the right curves** (decision 93302).
  Near Viviani's curve (a cylinder r = 0.5 whose axis is 0.4999, 0.50001, 0.5001 or 0.5005 off a ball r = 1), the
  section was a success with no curves and only their end points. Nearby (0.497 to 0.4995, 0.501), the curves were up to
  2% long. At 0.49999 the section is now refused (`kerf.invalid-result`), not short.
- **Booleans of a ball and a cylinder near Viviani's curve are right.** At an offset of 0.5005, the cut and the fuse were
  silently wrong (a cut of 5e-7 for a true 2.98395, a fuse of 3.14159 for 6.12555); at 0.499, 0.4995, 0.5001 and 0.501
  they were refused. All are now right, to 1e-8 of the closed form's volume (decision 93302).
- **A sphere and a cone passing near the sphere's pole meet in the right curves** (decision 93302). A cone passing
  1e-4 from a ball's pole gave a success with no curves; nearby offsets were 2e-3 to 46% long. Booleans of a ball and a
  cone there, refused before, are right.
- **`SectionCurves` of two elementary faces is checked against the surfaces' equations** (decision 93303). A section
  missing a piece is refused as `boolean.section-contact-missed`; a curve off the faces' intersection (a ball sunk 1e-8
  into a cylinder gave its loop 35% long, every point within tolerance of both faces) as `boolean.section-curve-off`
  (new).
