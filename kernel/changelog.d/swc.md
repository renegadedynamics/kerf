### Fixed: sound sweeps round corners that were refused (lane SWC)

- **Fixed: a sweep round a closed path begun at a corner was made in one place and refused in another** ("the profile's
  sides merged into one vertex"; decision 84601, issue 200). Round-off chose whether the section stood on the path's first
  side or its last. It now stands on the side it is squarest to, and on the first where they are equal.
- **Fixed: a sweep round a closed path begun along a side was refused for most sections with several edges** (decision
  84602, issue 203): rectangles, for one, where a circle or a hexagon was made.
- **Fixed: a rounded corner was made one way and refused the other** for a half-round gutter, its mirror image (decision
  84603, issue 204), and for a half disc or gutter whose flat side lies on the corner's axis, all of it on the outside
  (decision 84605).
- **Fixed: a rounded corner beside an arc was refused where a circle's seam lay on the outside of the corner** (decision
  84604, issue 197: "Unorientable shape", or "command not done").
- **Fixed: a corner was refused in one place and not in another where the section ends on the corner's axis** (decision
  84608): gutters and half discs with their flat side there, circles with their seam there ("input vector has zero norm",
  ":U1==U2", "Not closed", "Unorientable shape").
- **Refused instead of filled wrongly:** a rounded corner whose legs weren't cut on the inside of the turn (decision 84609), as `construction.sweep-failed`;
  what was made is kept to look at (`TryGetInvalid`). With `CheckResult = false` it is given with a warning.
- **Fixed: a mitred corner between two curved legs that turn very little could run on, taking all the memory there is**
  (decision 84607). It is refused at the corner now, saying how little of the cut was found.
- **Fixed: a mitred ellipse or closed spline could come out wrong with nothing said** (decision 84607): up to 9% too small, and passed as valid,
  where the cut between two straight legs ran along their sides. It is refused now, as `construction.sweep-failed`.
- **Fixed: a sweep whose rounded corner, or the tip of whose mitred one, runs into another part of it, or whose path runs back along itself, was given as valid** (decision 84610).
  It is refused as `construction.sweep-folds`.
- **A corner inside an edge of the path that is swept through is said** (decision 84606): where the sweep strays from its legs by
  more than its tolerance there, `geometry.conversion-inexact` gives the place, the turn and the distance.
- **A sliver left on the inside of a slight rounded corner is said** (decision 84609), as `geometry.conversion-inexact`, where it is
  wider than the sweep's tolerance.
- **With `CheckResult = false` a corner that wasn't cut is said to leave the shape and its volume wrong there**, even where the shape is found valid (decision 84607).
