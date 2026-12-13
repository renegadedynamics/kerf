- **`ControlledLoft` takes a curvature-continuous (G2) end: `SectionCondition.Curvature(faces, weight)`** (decisions 89702
  to 89706; the guide's "A loft you control").
  - Tangent to the faces as `Tangent` is, and bending across the section as they do, so reflections run on smoothly
    from the faces into the loft. Only the curvature square to the faces is matched; the loft's change of speed along
    itself is left free.
  - Measured on the made surfaces: `LoftReport.EndReport.CurvatureFromRequested` (and `CurvatureFromRequestedAt`) is the
    largest difference in normal curvature in any direction the loft sets (across the section and oblique to it), over
    the larger of the faces' largest principal curvature and one over the section's size (its furthest point from its
    center), searched across each span of each face (decision 89725). The fields are refined against this same measure, to 0.98 of the tolerance
    (decision 89710). Past 1e-6 the loft is refused with `modeling.loft-inexact`, naming the
    section and the place; so is a face whose curvature jumps or turns sharply inside it, as soon as refining stops
    bringing the difference down. `CurvatureAlongSection` (and `CurvatureAlongSectionAt`) reports
    the difference along the section's edge too, which is the section's own curve's (about 1e-5 where it is
    approximated off a cut face): reported, never refused.
  - Two of the faces that meet smoothly at a point of the section but bend differently across it there (a flat side
    meeting a round end, cut at a slant) fail with the new `modeling.loft-faces-curvature-differ`, its values the
    section, the point and both curvatures: no surface can follow both.
  - It adds a row along the loft, so lofts with it have more poles: two sections with it at both ends are cubics with
    two knots between them.
  - `Smooth` and `NoOvershoot` lofts, at ends with edges: with `Straight` or at a point, it fails with
    `modeling.loft-options-conflict`.
  - With rails (decision 89720): at a rail the loft is the rail, so each rail must bend across the faces as they do at
    the section (its curvature into them within 1e-6 of theirs), or the loft fails with `modeling.loft-rail-against-end`
    before anything is built, naming the rail (`rail`) and how far it is off (`largest`); so does a rail fitted to the
    loft's spacing there (`RailsByHeight`, or crossings spaced too unevenly). Between the rails the loft without rails is
    corrected through the rails' maps, and refined, until the surface as made bends as the faces do, measured. Rails that
    carry circles about their centre carry them whatever the loft between them does, so there the rails and the centre
    must bend alike (a surface of revolution's meridians, translates of one curve), or the loft fails with
    `modeling.loft-rail-against-end`.
  - In a `NoOvershoot` loft every span is raised to degree 5 and the end span takes the faces' curvature exactly
    (decision 89711). Fritsch and Carlson's proof covers cubics only, so `OvershootReport.Proved` there is true only
    where the poles keep between their sections; elsewhere the overshoot is measured and warned, with no
    `largest-*-weight-without-overshoot` for a curvature end. Such a loft can stray as far as a Smooth loft or further
    (a dome at weight 2: 21%); its warning names the curvature end and, where the loft built again at a half, a quarter
    or a tenth of the curvature ends' weights is proved within its sections, the largest of those
    (`start-weight-proved-without-overshoot`, `end-weight-proved-without-overshoot`; at most three more builds, only
    where it warns) (decision 89721).
- **`SectionCondition.Perpendicular` takes a taper: the take-off (draft) angle** (decision 89701).
  - `Perpendicular(weight, taper)` leaves the section leaning off square by `taper` all round, with
    `ModelExtrudeOptions.Taper`'s sign: positive narrows the loft away from the section (a hole widens), negative widens
    it. At a corner the loft runs along the line where the two sides' leaning planes meet. The weight is the take-off
    weight. Met within 1e-7 rad, measured (`EndReport.AngleFromRequested`, against the leaning planes).
  - Within 90° of square less 1e-3 rad (`ArgumentOutOfRangeException` past it). A tapered open section or point fails
    with `modeling.loft-options-conflict`; a section that isn't planar with `not-planar`, as before.
  - **Breaking (binary only):** `Perpendicular`'s constructor gains the optional `taper`, so code compiled against the old
    constructor must be rebuilt; source is unchanged. Untapered, a loft builds exactly the poles it built before.
- **`ControlledLoft`: a Tangent end (and a taper) is measured as finely as it is made**: at every knot across each face
  and four points between each two (sixteen more across a span within half the tolerance), not nine points a face, so `EndReport.AngleFromRequested` can be larger than before
  and a loft whose field strays past 1e-7 rad between the nine points is now refused with `modeling.loft-inexact` (a
  torus cut at a slant, lofted Tangent, which built at 1.73e-7 rad). A Tangent field coming within half the tolerance
  between its points is checked at sixteen more and refined where it strays, so such a loft can have more poles (a
  square-to-circle loft's side at its square: 684). A field is refined only where it fails or comes within half the
  tolerance, and beside those, not across the whole face (decision 89710). Lofts whose field stays clear of it build the
  same poles.
- **`ControlledLoft`, a Curvature end with rails, after review 5** (decisions 89722–89725).
  - A rail drawn as several curves joined smoothly well within the end's span builds as the single curve does; it was
    refused as "cut". Each curve takes an equal share of the rail's parameter, so a join close to the section (a Bézier
    split at 1e-3 of it) still jumps the speed there and is refused, loudly. Only a rail fitted to the loft's spacing is refused there, and the message now says why it was fitted.
  - Each rail's derivatives at the end are exact (analytic, through its map), and far from the origin the swung surface
    is held about the loft's own origin: of 52 attack lofts that build at the origin, 27 build at an offset of 1e5 (5 to
    7 before), and the others are refused. Lofts within ten sizes of the origin build the same poles. The test is
    relative (ten of the loft's sizes), so railed lofts smaller than a millimetre that lie between ten of their sizes and
    10 mm from the origin are now swung about their own origin too, whatever their ends, and their poles change: their
    rails are followed as closely or more (a cylinder to a square at scale 0.01, 5 mm out: 8.17e-13 to 8.02e-13).
  - A loft whose faces' shared edge parts by more than 1e-7 mm because it is very large (1e-11 of its coordinates is
    more than that) says so, and to build it smaller and scale it after, instead of only "unorientable shape".
  - NoOvershoot's weight hint builds again only while it helps: not where the loft strays furthest away from a curvature
    end, and stopping at a trial that isn't built or strays no less than the one before.
  - After a fold, the search for end weights that build stops past 200,000 Bézier poles of work, refusing with the same
    code and saying no weights were searched for: lofts on fitted rails refused in 7–25 s, now in 0.9–4.9 s.
  - Lofts with rails and a Tangent or Along end allocate less (the degree search factors each basis once).
  - A Curvature end's G2 is searched across every span wherever it is judged (its refinements and
    `CurvatureFromRequested`): at Chebyshev points, then by golden section about every local largest. Evenly spaced
    points read as little as a sixth of a narrow bump between them, and lofts built at 1.13e-6 (and on the previous
    release at 1.22e-6) reporting under 1e-6; it is a search, not a proof. More than ten of the section's sizes from the
    origin, where the coordinates' rounding moves the curvature, a loft is held to 5e-7 and refused past it with
    `modeling.loft-inexact`, saying how far from the origin it lies (decision 89725). Curvature ends allocate up to a
    quarter more; nothing else changes but the small railed lofts above.
  - A rail ending on a section's plane far from the origin is found to cross it (the plane test allows the coordinates'
    rounding); a rail that comes within the section's tolerance without crossing its plane no longer says it "misses" it
    by that distance.
- **`ControlledLoft`, a Curvature end on B-spline faces, after review 7** (decision 89726).
  - A Curvature end's G2 is searched patch by patch of the faces it lies on: each span is broken wherever the section
    crosses one of the face's knot lines, and each piece searched with points for the loft's degree and the face's. A
    B-spline face whose bending varied between the search's points (a bump four of its 400 knot spans wide) built
    reporting 2e-16 and was 8.5e-6 off; such lofts are now refused with `modeling.loft-inexact`, or built within 1e-6 and
    reporting it. The knots are read from B-spline and Bézier faces and from trimmed, offset and swept faces over them;
    a face whose structure isn't read (a swept surface on an offset curve, or one known only by evaluating it) is
    searched as before, and a feature narrower than the points' spacing can still pass unseen there.
  - The search about local largest values starts at 0.17 of the tolerance (from the points' Lebesgue constant), not a
    quarter: 97 of 162 lofts across a narrow bump read under a quarter and were up to 16 times that.
  - Cost: none on analytic faces (the same poles); on B-spline faces of a few knots the same poles, allocating 20–40% more
    in up to 1.8 times the time; on faces of many knot spans along the section more, as each patch is searched: 400
    under a straight section about five times, and under a degree-20 section 57 about five and 400 about twenty. Lofts without a Curvature end are unchanged.
- **`ControlledLoft`, a Curvature end on faces whose parameter runs unevenly, after review 8** (decision 89727).
  - Each piece of the search is sampled in the face's own parameter as well as the loft's, and split where the face's
    parameter turns, the section changes face, or the parameter's speed varies more than twofold. A single Bézier face
    whose parameter bunched about a point of its edge packed a bump of its bending into a few hundredths of a millimetre:
    a loft onto it built reporting 1.0e-7 and was 1.5e-6 to 1.8e-6 off (42 of 228 variants); such lofts are now refused
    with `modeling.loft-inexact`, or built within 1e-6 and reporting it.
  - A section that crosses a knot line where the face is only C1 or C0 and comes back between two of the search's
    points is now looked for; a closed face not flagged periodic no longer counts every knot as crossed at its seam.
  - A Curvature end on the faces of a square-to-circle loft split at the circle's seam inside a square's edge, refused
    before as not proved, is now refused first for its bending 1.4e-5 mm from that joint (1.48e-6).
  - Cost: none on analytic faces and lofts without a Curvature end (the same poles); on B-spline faces the same poles,
    allocating 1.3 to 3.7 times as much in 1.3 to 2.9 times the time on a few knots (most where the section changes face
    or crosses the face's parameters unevenly), and 2.2 to 3.2 times in 2.8 to 3.8 times on 60 to 400 knot spans.
- **`Loft`, a Tangent or Curvature end on faces meeting along the section, after review 9** (decisions 89727 and 89728).
  - A face holds a point of the section only within its own boundary. A plane held every point of its plane, so a face
    tangent to it along the same edge (a blend beside a flat face, an insert in a plate) was taken over: a Curvature end
    built flat, reporting nought, 3e-6 off the face's bending (every case measured), and a Tangent end reported an
    angle of nought 1e-3 rad off. Such lofts now follow the face, or are refused with `modeling.loft-inexact`.
  - Each face's corners on the section are looked at, so a face narrower than the points the end is checked at is
    seen; a Tangent end onto faces creased against each other there is refused rather than built.
  - A section grazing a knot line where its face is only C1 or C0 is found wherever the face's parameter turns toward
    it between the search's points, and to a ten-thousandth of their spacing; both of the face's parameters are
    sampled where both run; past the search's limit on splitting, a piece keeps its points in the face's parameter.
  - Nothing costs more; Curvature ends on B-spline faces allocate 0.34 to 0.93 times what they did. Four lofts on
    B-spline faces build slightly different poles, now reporting what is measured.
- **`Loft`, a Tangent or Curvature end on faces either side of its section, after reviews 10 and 11** (decisions 89729,
  89730 and 89731).
  - An end carries on the faces beyond its section. A face given that runs on under the loft, on its own side of the
    section (the faces "at this edge" of a part split along it), was taken over the face beyond when they tied or were
    creased: the loft built flat along it, 3e-6 or 1e-3 rad off the face beyond. Where a face beyond holds the same
    points it is now passed over with a warning, `modeling.loft-face-under-loft`, however narrow it is (a strip under
    the loft narrower than three millionths of the section's size escaped the first fix and still built flat). Where
    only faces under the loft hold them (a cover rising over a dome's cap, a blend rising over a fillet face, a canopy
    over a deck from its edge) the loft continues them, as before, with the same warning saying which way the loft leaves
    the section, so a loft that turns back over its own part (two sections, the second beside the part) can be told to
    take a section that sets its way. A face whose side can't be told (a surface singular at the point) is refused
    with that code where another face holding the point carries on too.
  - Every face of every end is known when deciding which faces lie near a point: two ends sharing their first and last
    faces no longer lose the second end's others (a notch's face built flat, 3e-6 off).
  - A face as narrow as the hold distance along the section is looked at, so one creased against its neighbors is
    refused rather than built 1e-3 rad off.
  - An edge lying on a torus's seam line that the face uses once is part of its boundary: a fillet's torus face cut by a
    tilted plane builds again rather than being refused.
  - A graze of a soft knot line is measured against the face's own parameter range, not its surface's.
  - Lofts without a Tangent or Curvature end cost what they did; Curvature ends allocate at most 1.014 times what
    they did.
- **`Loft`, a Tangent or Curvature end on faces that disagree where they hold the same points, after review 12**
  (decision 89732).
  - Where two or more faces given hold the same points of an end's section and carry on across it, what each says
    there is compared: their normals, and for a Curvature end their bending across the section. Where they disagree
    past the end's tolerance the loft is refused, `modeling.loft-faces-disagree`, naming the point, the section and
    each face with how far off it is, whichever side of the section each lies. Each new way of choosing between them
    had been beaten by a new arrangement of faces: a strip under the loft with the section inside it built flat,
    1e-3 rad off the face beyond, and two walls under the loft 0.58 rad apart built along the first given.
  - Faces meeting smoothly along the section still build: a fillet face and its wall, a sphere and a torus either
    side of an equator (G1, bending as the face beyond), a cover over a dome's cap.
  - Behavior change: a face under the loft creased against the face beyond (by more than 1e-7 rad), passed over with a
    warning since review 10, is refused now; give only the faces the loft carries on.
  - A narrow face's side is told by its edge that another face meets, among its edges running along the section; a
    face whose side can't be told, taken alone, gets the `modeling.loft-face-under-loft` warning.
  - An end whose faces take turns holding its section, many times in one stretch (the section lying at the edge of
    the distance within which a face holds it), is refused `modeling.loft-inexact` in about a second; it ran for hours.
- **`Loft`, a Tangent or Curvature end's faces decided per run of its section, and picks, after review 12's round
  11** (decision 89733).
  - Each end's section is cut into runs, parts of its edges along which the same given faces lie the same ways,
    each face's way told by its edge along the section; each run is decided once: the face beyond (faces beyond that
    agree, the first given), else the faces under the loft, followed with the warning. Faces beyond that disagree are
    refused, `modeling.loft-faces-disagree`, naming them and saying how to pick one. Each run's face is reported:
    `LoftReport.EndReport.Runs` (`LoftReport.EndRun`, with its loop and edge, `LoftRunFound`). A face's edge that comes
    near the section between the points where the faces are read, with no corner on it, is read where it comes
    nearest. Known limit: that search filters a face's edge by the section's point spacing, not the edge's own chord,
    and assumes one dip between two of the edge's neighboring points, its sagitta an estimate, not a bound; so a face
    beyond touching the section on a long edge whose points lie far off it, or beside a shallower dip of the same
    edge, can be missed, and the loft built off it with no warning about it (as before this change).
  - Behavior change: a face under the loft creased against the face beyond, refused in round 11, is passed over again
    with the `modeling.loft-face-under-loft` warning, and the loft carries on the face beyond (faces creased either side
    of the section, a strip under the loft beside the face beyond, review 12's neck tilted).
  - Behavior change: a section lying between one and two of its tolerances from the edge of a face beyond that
    disagrees with the one taken is refused (`modeling.loft-faces-disagree`): whether the section is on that face is
    decided by rounding there.
  - A sliver, a face lying within the section's tolerance of it across its whole width (its edges either side both
    within the tolerance of the section, so at most twice it wide), is taken as part of the section: passed over where a face beyond holds the run, followed where none does, each with the new warning
    `modeling.loft-face-sliver`.
  - New `SectionCondition.Tangent.Picks` and `SectionCondition.Curvature.Picks` (`FacePick`): a face pinned to the run
    a point lies on (at a joint of two runs, those its face holds), or wherever it holds the section. Each end's picks
    are its own, where both ends are given one list of faces too. Picks naming one face twice are each used. A pick
    is never ignored: one of a face not given, two
    on one run naming different faces, and one without a point overruled on every run its face holds, fail with
    `modeling.loft-options-conflict`; one whose face doesn't hold the section there, or whose point is off it, with
    `modeling.loft-face-off-section`.
