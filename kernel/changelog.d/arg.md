### Fixed: SVG arcs near a half turn, and the sight-line check on lines that lie on lines (lane ARG)

- **Fixed: `Svg` wrote a circle as two half circles, which a reader draws off by the square root of the rounding** (0.1 mm
  at a radius of 10): an arc of more than a third of a turn is now written in pieces of a quarter turn or less, and a flat ellipse as cubics (150 x 0.1 was
  drawn 1.09 off) (issue 268; decision 87613). **Results change:** the text of such a path; the curve is the same.
- **Fixed: `DrawingOptions.CheckVisibility` refused a right page** where a covered line lies on one rightly visible, as
  where two pipes cross (issue 270; decision 87614).
- **New: `DrawingOptions.IncludeSeams`**, true by default: false leaves out `LineKind.Seam` lines (issue 270; decision
  87612).
