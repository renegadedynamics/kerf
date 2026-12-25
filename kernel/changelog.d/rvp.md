### Fixed: parts turned from an arc that ends on the axis, through STEP (lane RVP)

- **Fixed: a domed face turned from an arc that ends on the axis, its centre off the axis, was read from STEP with no
  area and no diagnostic** (decision 79101; GitHub issue 148). A part of 276.3 came back as 188.5; only `IsValid` said
  so. It was the reader: the file was right. The same held for an ellipse, a hyperbola or a parabola turned so, cut or
  whole, through a full turn or less. Read such a file again: files written before are right for one pole.
- **Fixed: a face turned from an arc that starts and ends on the axis was written to STEP as the whole of its circle
  turned** (decision 79102). A lemon of 170.9 and an apple of 2,302.7 both came back as 2,131.8, valid, with no diagnostic.
  The file didn't say which part of the circle was meant: write such a part again.
- **Fixed: a turned face bounded by its rim alone**, with no seam in the file, as some systems write it, is read as the
  dome (decision 79101); it had no area, with a warning in most cases. So is one with a hole whose edge touches the
  axis, where many were wrong, a blind hole at one pole of a lemon or an apple included. Still wrong as before: a cone so
  drilled, with only `IsValid` to say so; a face turned from a parabola or a hyperbola and bounded by its rim alone, with a
  warning; and some parts with a hole or a cut a hair from the axis, a few of them valid and with no diagnostic.
- **A turned face that reads wrongly is reported more often**, with `exchange.invalid-face`: every face turned from a curve that
  goes on through the axis is checked (decision 79101).
- **Fixed: `Step.Read` never returned** on a hyperboloid with a hole 1E-6 from its pole (decision 79103).
- **Fixed: `Step.Read` threw** where a tolerance came out infinite, on part of a ring turned from a hyperbola with 3D curves only;
  it is reported now (decision 79104).
- Of 358 STEP files read before and after, through `Step.Read`, the plain reader and the document reader, none reads differently.
- Known: a hole whose edge is within about a thousandth of the axis, in a file as loose as that, may now be reported where it
  was read right (6 of 10,251 files made to test this).
