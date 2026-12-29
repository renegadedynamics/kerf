# Fillets past tight corners

*29 December 2026, lane TCF; decisions 95201 on. `FilletOptions.TightCorners`, the fillet's twin of the chamfer's option
([chamfer-corners.md](chamfer-corners.md)).*

**In short.** Edges round a flat face F, along straight walls joined by upright corner rounds of radius r, can't be filleted
by more than r: the ball's contact on F over the corner closes to a point at R = r. With
`TightCorners = TightCorners.Collapse` a larger R is built: the corner's arc is used up, and the rounds of the two walls beside
it are carried on until they meet at a point P of F. Over the arc the round is the wall's contact shrunk to P up the ball's
section. It's tangent to the wall and to both rounds, and meets F tangent at P. OCCT and build123d have nothing like it.

## 1. The shape

F is flat, and the walls stand square to it: planes along lines, cylinders along arcs. The edges of a chain are all convex (a
box's top: the round cuts) or all concave (a pocket's floor: it adds). The shape is the same either way. Heights h are
measured from F along the walls.

An ordinary round of radius R touches F along the outline stepped in by R, and the walls along the outline at h = R. With A a
point of the wall's contact and Q the point below (or above) F's contact at h = R, its section is

    E(φ) = Q + cos φ (A − Q) + R sin φ u,    0 ≤ φ ≤ π/2,    u the direction from the wall's contact to F.

Over a line that's a cylinder, over a convex arc a torus of major radius r − R, over a concave arc one of r + R.

**A tight corner** is a convex arc of the outline, r ≤ R, between two lines tangent to it. The two lines' insets meet at P, on
the corner's bisector. The contact on F is P for the whole arc, the contact on the wall is still the whole arc, and the round
over it is the same formula with Q fixed under P:

    S(θ, φ) = Q + cos φ (A(θ) − Q) + R sin φ u.

- Its section at any height is the arc shrunk about Q by cos φ. As a surface it's exactly a rational B-spline of degree 2 by 2:
  the arc's poles at the wall's contact, the same poles in F's plane, and P, with the weights 1, √½, 1 times the arc's.
- **Tangent to the wall**: at φ = 0 it leaves along u. **Tangent to F at P**: every tangent there is in F's plane.
- **Tangent to the rounds beside it**: where the arc ends, A − Q has the component R square to the line, so the border curve,
  a quarter of an ellipse, lies on the line's cylinder; along it both surfaces have the line's direction and the curve's.
- **At r = R** Q is on the arc's axis and S is the ball: the shape runs on from the ordinary round without a jump. **At r = 0**
  it closes to the mitre of two cylinders, the ordinary round of a sharp upright corner.

It isn't a rolling ball's surface: no ball of radius R touches a corner of radius r < R. A smaller r leaves less of the corner,
and the round there is fuller than R along the bisector.

**Volume.** At height h the round and the wall are apart by the plan area between the arc and Q, less itself shrunk by cos φ:
K sin² φ = K ((R − h)/R)². So the corner's part is K R / 3. Over the whole corner, from foot to foot of P on the two lines, with t
the angle the outline turns:

    K = R² tan(t/2) − r² (tan(t/2) − t/2),    at a square corner (R/3)(R² − (1 − π/4) r²).

Between the feet each line has (1 − π/4) R² a unit of length, as ever.

## 2. What's built, and what's refused

| Case | |
|---|---|
| Corners of any turn up to 170°, each with its own radius: those with r ≤ R collapse, each to its own P; those with r > R keep their torus | **Built** |
| Concave arcs of the outline (a torus of r + R), and sharp convex corners between two lines (a mitre), in a chain that has a tight corner elsewhere | **Built** |
| Whole circles asked for with the loop, as every edge of a top with holes in it | **Built** |
| A corner's arc in several edges of one circle, as an import may leave it | **Built**, one face each |
| Whole loops, open chains that end square on a flat face, and several of either on one face or on several, of tops and floors, each chain of its own radius | **Built**, in one go |
| r = R within the shape's tolerance, and no corner tighter | ChFi3d's, as the default |
| A straight wall too short: its length must be more than (R − r) tan(t/2) from each tight corner beside it (R tan(t/2) from a sharp one); a wall in several edges counts by the one beside the corner | Refused |
| Walls drafted or curved, other curves in the outline, a radius that varies, radii that differ along a chain | Refused |
| A tight corner beside another arc, or at a chain's end | Refused |
| Walls, arcs and edges that miss being square or tangent by more than rounding (1e-9 square, 1e-7 radians tangent), as in some imported files; the ordinary fillet takes more of these | Refused, saying which |
| A shape of several solids, or of a solid and loose faces | Refused; fillet the solid by itself |
| Another picked edge meeting a chain at a corner or its end (an upright one, say); a sharp re-entrant corner; a chain ending on a slant or on a curved face; all of it also for a chain with no tight corner, asked for with one that has | Refused; ask for the others in a fillet of their own |
| Concave edges picked too, away from the chain but nearer than the rounds, as a boss's foot | Convex edges first and then the concave (decision 88712): **built**, or refused, also where the second step's round would run on along an edge the first step made and nobody picked (decision 95203) |
| A hole, pocket or boss on the face or a wall that the rounds reach | As any fillet that reaches one (decisions 86101 and 81119): **built** where the part without it is rounded and the feature put back, which is checked; else refused, naming it |
| Walls no higher than R; a face between two chains with no room for both; anything else of the part in what the rounds take or fill | Refused |

A refusal is the default's, `fillet.too-large` with the most that fits, and says what stopped the collapse. The option is asked at
the one place where the default refuses a radius at a bend, so where the default builds, it does nothing at all. The one
exception is `CheckResult = false`: the default then doesn't look for bends and may build a wrong shape past one (rounds 4 and 6 mm
off their ball's were measured), where `Collapse` still collapses the corner or refuses, as the chamfer's does. With `Refuse`
nothing changes but that refusal's message, which says that `Collapse` may build the fillet where the walls, the corners and the room
between them are what it needs. Nothing is built to say so, so something else of the part in the way can still stop it. `MeasureRounds` measures nothing on a collapsed fillet: over the corner there is no ball to measure
against, and its faces are exact.

`FilletRadiusBound`, and Kerf.Modeling's `FindMaximumFilletRadius`, take no options and answer for the default.

## 3. How it's built

Without a Boolean (`FilletLimits.TightFillets.cs` reads the shape, `FilletLimits.TightFilletsFaces.cs` makes the faces): a
Boolean's tool would touch every wall and F tangentially, which Booleans do worst. The rounds' faces are made exactly, F, the
walls and the faces at a chain's ends are made again with the new edges in place of the old, and every other face is kept as it
was.

That is right only if nothing else of the shape is in what the rounds take or fill. So:

1. no vertex of the shape, but those a chain itself rounds, lies in that chain's region, its boundary counted in, and no contact of
   another chain; and
2. in the result, no face and no edge that shares no vertex with a round comes within the tolerance of it, nor of what
   the round's end adds to the face a chain ends on. Most are shown
   apart by halving both until the balls round the pieces don't meet; only what that can't settle is measured, as measuring a
   cylinder against a plane well clear of it can take a second. Two rounds on one plane are asked for by their contacts and
   edges there instead.

A face can enter the region only across a round (2), or across F's band or a wall's, where its edges are in F or the wall (1 or
2), or lie wholly inside it (1). Then the region is all material, or all empty, and what changes is the closed form above. The
result is checked against it, volume and area, and for validity, and then by every check a fillet's result has.
