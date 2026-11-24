- **A tapered `Extrude` is right or fails with a code; it is never a valid solid of the wrong shape** (kernel decisions
  3201 to 3204; Swarf's requests 31 and 32). Past the length at which the profile's outline, moved in or out by the
  taper, changes shape (a side shrinks away, a slot closes, the outline splits or closes up), Kerf returned the sides
  carried straight on, a solid crossing itself, as valid: a 20 × 10 rectangle with its top corners cut off to leave a 2 mm
  top, tapered 45° over 2, gave 149.5634. A draft or loft that came out wrong was returned too: the upper half of a disc of
  radius 10 widening 60° over 5.5 held 2752.842 where its taper holds 2781.635, a Bézier arch closed by a line 20° over 4
  held 1421.579 where 1422.513 is right, and Liberation Sans's D at 1° over 1 was a thousandth out. Each now fails, saying
  why. A side split in two (two edges on one line to the tolerance, 10⁻⁶, as an imported drawing's
  nearly straight corners are) is drafted as one, the profile made again of the merged sides, where its shorter piece shrank away on its own:
  a 20 × 10 rectangle so split, 45° over 3, gave 359.57 and now 366. Other tapers the checks pass are unchanged, to the
  bit.
- **Breaking: a tapered `Extrude` fails with three new codes where it returned a wrong solid or threw** (decisions 3201
  to 3204). New: `ModelingDiagnostics.TaperChangesShape` (`modeling.taper-changes-shape`), carrying how far along the
  extrusion the outline first changes shape as its `bound` (`DiagnosticValue.Bound`), the profile as its shape;
  `ModelingDiagnostics.TaperNotOffset` (`modeling.taper-not-offset`), where the kernel can't offset the outline as far as
  the taper needs (as for Liberation Sans's A, whose counter's offset fails at every distance), the kernel's `modeling.offset-failed` after it;
  and `ModelingDiagnostics.TaperInexact` (`modeling.taper-inexact`), where the solid built doesn't hold the taper's volume,
  giving both, carrying the solid as its shape and as the result's invalid value (`TryGetInvalid`), to look at, not to
  build on. `Operations.Extrude` returns them as a failed `Result`; it threw `InvalidOperationException` ("could not be
  built. The taper may collapse the profile"), which it no longer does. `Solid.ExtrudeTaper` throws them as a
  `ModelingException`, where it threw a plain `InvalidOperationException` for the offset or loft failing, or returned the
  wrong solid. **What a caller does:** read the failed result's code in place of catching `InvalidOperationException`
  around a tapered `Extrude`; where it is `modeling.taper-changes-shape`, a taper shorter than its `bound` (at the same
  angle) may be built; at the bound itself, and past it, it fails; `modeling.taper-not-offset` and `modeling.taper-inexact` are Kerf's limits
  (free-form sides are lofted, and a loft is exact only where each point keeps to its offset), for which a straight
  extrusion builds. A caller that checked a taper's volume itself may lean on these checks: Kerf's tolerance is a part in
  10⁹ of the volume plus 10⁻⁸ of the sides' area (10⁻⁷ where they are free-form), tighter than a part in 10⁵. A taper of lines and
  arcs is checked by arithmetic and its far end, with no offset and no volume (17% to 38% more bytes, the time within
  noise); a lofted one by the area of its far end's offset and its volume (an ellipse, 41%); see decision 3204.
