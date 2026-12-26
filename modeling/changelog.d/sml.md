### Fixed: `FilletPolyline` with rounds that meet or overlap (lane SML, issue 252)

- **Fixed: a radius too large for a side gave a path that turned back on itself** (kernel decision 86905), silently. It is
  refused now (`modeling.fillet-failed`), and the message names the side and the largest radius that fits.
- **Fixed: rounds that meet exactly are joined**, with no line between; that was refused with "Can't make a line". A round
  may also use up the whole of an end side.
- **Results change:** a radius that isn't finite is an `ArgumentException`, and a radius of more than 0 but under 1e-6 is refused.
- **Fixed: `Offset2D` of a straight-sided closed curve inwards by exactly the distance at which it closes up** gave a line
  there and back (kernel decision 86906). It fails as it does past that distance.
