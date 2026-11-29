- **A distance's allowance is what its searches proved, for every pair, not a thousandth of the distance** (decisions 11901
  to 11903, before 1.0): each search over a pair of faces or edges now reports the least bound it proved, and
  `DistanceResult.Allowance` is read from it; a search settled to the share divides its nearest boxes on, to the
  tolerance, within a small budget. A whole sphere against a face, a point against a spline edge (now searched along
  the edge) and two skew circles (now searched) are credited too. Before, only pairs beside a thread's faces were
  (decision 11403); every other searched pair kept up to a thousandth of its distance. Values, solutions and warnings
  are unchanged; allowances only shrink. The share stays where a search shows no bound: where the other shape is a cone
  and the search runs along a core (its bound there is first order), the floor stays near the share.
- A credited allowance comes only from a search that proved its pair (decision 11905): a whole sphere's closed form
  that couldn't settle, combined with another search, no longer lends its unproved figure; and a search no longer
  leans on the distance found so far to take a box as outside a trimmed face, which it now reads from the face's
  pcurves. Values and warnings are unchanged.
- A trimmed face is taken as outside a box only where its pcurves' boxes are proved (as the bounds code itself says of each
  box: closed forms and poles' hulls, not samples); a face with any other kind of pcurve is divided by its bounds instead (decision
  11906).
