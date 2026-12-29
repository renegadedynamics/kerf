using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// A point on one of a loft's sections (<see cref="Operations.Loft(IEnumerable{Shape}, ModelLoftOptions?)"/>): one of its vertices, or the
/// point of the section nearest a given point.
/// </summary>
public abstract record SectionPoint
{
    private SectionPoint()
    {
    }

    /// <summary>
    /// The section's vertex <paramref name="Index"/>, counted from 0 in the wire's own order: the vertex where its edge
    /// <paramref name="Index"/> starts, as the wire runs. A vertex the section hasn't (after an edit took one away) fails
    /// with <see cref="ModelingDiagnostics.LoftNoSuchVertex"/>.
    /// </summary>
    public sealed record Vertex(int Index) : SectionPoint;

    /// <summary>
    /// The point of the section nearest <paramref name="Point"/>, which must lie on it: one further off than a millionth of
    /// the section's size (at least 1e-6 mm) fails with <see cref="ModelingDiagnostics.LoftPointOffSection"/>. A point
    /// within 1e-9 of the section's length of a vertex is that vertex.
    /// </summary>
    public sealed record Near(Point3D Point) : SectionPoint;
}

/// <summary>
/// A point of section <paramref name="Section"/> joined to a point of the next section (<paramref name="Section"/> + 1, or
/// the first for a closed loft's last): the loft's surface runs straight from <paramref name="From"/> to
/// <paramref name="To"/>, an edge of the solid along it, whatever its own pairing would have joined.
/// </summary>
/// <remarks>
/// The connectors between two sections must keep their order round both: connectors that cross or meet fail with
/// <see cref="ModelingDiagnostics.LoftConnectorsCross"/>, as the loft would fold through itself between them.
/// </remarks>
public sealed record LoftConnector(int Section, SectionPoint From, SectionPoint To);

/// <summary>
/// The shape a loft takes between its sections (<see cref="ModelLoftOptions.Interpolation"/>), one rule for the
/// whole loft.
/// </summary>
public enum LoftInterpolation
{
    /// <summary>
    /// Curvature-continuous along the loft: each pole of the sections interpolated through them by one B-spline of degree
    /// up to 3 (a quadratic for three sections, ruled for two unless an end condition asks otherwise). It may bulge past its
    /// sections, and with sections unevenly spaced bulge far: <see cref="LoftReport.Overshoot"/> says how far, and past
    /// 5e-2 of the largest section the loft warns with <see cref="ModelingDiagnostics.LoftOvershoot"/>.
    /// </summary>
    Smooth,

    /// <summary>
    /// Straight (ruled) between neighboring sections, with an edge along each interior section. Each point lies on the
    /// segment between the two sections' points it joins, so it never strays past them. It takes no end conditions.
    /// </summary>
    Straight,

    /// <summary>
    /// Never past its sections where that can be proved, measured everywhere: slope-continuous (C1) between neighboring
    /// sections, so curvature may jump at a section (a smooth edge there), with each pole's way along the loft made
    /// monotone between sections (Fritsch and Carlson) in the loft's own frame. Proved, and said by
    /// <see cref="LoftReport.OvershootReport.Proved"/>, where neighboring sections are scaled about the loft's axis at one
    /// pace or moved along it, without turning about it, and keep their kind of curve and their rational weights.
    /// Elsewhere it is measured, not proved, and warned past 1e-6 of the largest section with
    /// <see cref="ModelingDiagnostics.LoftOvershoot"/>: sections stretched (an ellipse changing its aspect) measure nothing
    /// to rounding; sections that twist, sections moving sideways while they grow (5% in a case tested), and a circle
    /// beside a spline stray, by what the warning says. The guarantee covers straight lofts only: round a bend it can
    /// swing out (circles square to an arc at 0°, 20° and 90°, 16% of their radius), measured as Smooth is and warned past
    /// its own 1e-6, so any swing out warns (elbows of 5 and 9 circles over 90°: 3.5% and 0.96%). With a
    /// <see cref="SectionCondition.Curvature"/> end its spans are quintics, the end span bending as the faces ask as well as
    /// leaving along them, which Fritsch and Carlson's box doesn't cover: there it is proved only where the span's poles
    /// keep between its sections, and measured elsewhere, and it can stray past its sections as far as a Smooth loft, or
    /// further (a dome lofted to a circle at weight 2.7: 0.49 of its size, against Smooth's 0.22 at weight 1), with rails
    /// too. Where it warns, the warning names the curvature end as the cause and, where the loft built again at a half, a
    /// quarter or a tenth of the curvature ends' weights is proved within its sections, the largest of those weights
    /// (<c>start-weight-proved-without-overshoot</c>, <c>end-weight-proved-without-overshoot</c>): at most three more
    /// builds, only for a loft that warns. Not for a ring.
    /// </summary>
    NoOvershoot,
}

/// <summary>
/// A face pinned to a run of a <see cref="SectionCondition.Tangent"/> or <see cref="SectionCondition.Curvature"/> end's
/// section (<see cref="SectionCondition.Tangent.Picks"/>, decision 3279): the loft carries <see cref="Face"/> on along the
/// run <see cref="At"/> lies on (a run is a part of one of the section's edges along which the same faces lie the same
/// ways), or, with no point, wherever the face holds the section. The face must be one of those the end is given, and hold
/// the section there.
/// </summary>
public sealed record FacePick
{
    /// <summary>A pick of <paramref name="face"/>.</summary>
    /// <exception cref="ArgumentException">The face is null.</exception>
    public FacePick(Face face) => Face = face;

    /// <summary>The face carried on.</summary>
    /// <exception cref="ArgumentException">The face is null.</exception>
    public Face Face
    {
        get;
        init => field = value.IsDefault ? throw new LayerArgumentException("A pick's face can't be null.", nameof(value)) : value;
    }

    /// <summary>A point on the run of the section the face is pinned to (within a thousandth of the section's size of it);
    /// null, the default, for wherever the face holds the section.</summary>
    public Point3D? At { get; init; }
}

/// <summary>How a <see cref="SectionCondition.Tangent"/> or <see cref="SectionCondition.Curvature"/> end found the face it
/// carries on along a run of its section (<see cref="LoftReport.EndRun"/>, decision 3279).</summary>
public enum LoftRunFound
{
    /// <summary>An edge of the face runs along the section there, and the face lies beyond it.</summary>
    Edge,

    /// <summary>The section runs inside the face there.</summary>
    Inside,

    /// <summary>Only faces under the loft, on its own side of the section, hold it there: the loft continues the face, over
    /// it (<see cref="ModelingDiagnostics.LoftFaceUnderLoft"/>).</summary>
    UnderLoft,

    /// <summary>Only slivers hold it there, faces lying within the section's tolerance of it across their whole width:
    /// the loft continues the face (<see cref="ModelingDiagnostics.LoftFaceSliver"/>).</summary>
    Sliver,

    /// <summary>Picked (<see cref="SectionCondition.Tangent.Picks"/>).</summary>
    Picked,
}

/// <summary>
/// How a loft leaves its first section, or arrives at its last (<see cref="ModelLoftOptions.Start"/>,
/// <see cref="ModelLoftOptions.End"/>). Each condition's weight says how far the loft carries on as asked before it turns:
/// 1 leaves the section at the loft's mean speed, which, as the loft is parametrized by the distance between its sections'
/// partners, is every span's, the end span's included (in a <see cref="LoftInterpolation.NoOvershoot"/> loft the end span's
/// handle is then a third of the span); 0.5 half as fast, so it turns sooner, 2 twice. A weight that makes the loft fold is
/// refused, with the largest that builds.
/// </summary>
public abstract record SectionCondition
{
    private SectionCondition()
    {
    }

    /// <summary>No condition: the loft takes its own way from the sections alone.</summary>
    public sealed record Free : SectionCondition;

    /// <summary>
    /// Square to the section's plane, the section planar (one that isn't fails with
    /// <see cref="ModelingDiagnostics.NotPlanar"/>), or leaning off square by <see cref="Taper"/> all round: the take-off
    /// (draft) angle, as <see cref="ModelExtrudeOptions.Taper"/> leans an extrusion's sides. Square, it is met exactly;
    /// tapered, within 1e-7 rad, measured (<see cref="LoftReport.EndReport.AngleFromRequested"/>).
    /// </summary>
    /// <remarks>
    /// Unlike <see cref="Along"/>, one direction for the whole section, a taper leans each point of the section its own
    /// way: square to the section's edge there, towards the inside of the face or away from it. At a corner the loft runs
    /// along the line where the two sides' leaning planes meet, as a drafted box's corner does.
    /// </remarks>
    public sealed record Perpendicular : SectionCondition
    {
        /// <summary>A condition square to the section, with <paramref name="weight"/>, leaning by <paramref name="taper"/>.</summary>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite, or the taper isn't within
        /// 90° of square less 1e-3 rad.</exception>
        public Perpendicular(double weight = 1, Angle taper = default)
        {
            Weight = weight;
            Taper = taper;
        }

        /// <summary>How far the loft carries on square (or leaning): 1 is its mean speed; the take-off weight.</summary>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public double Weight
        {
            get;
            init => field = Weights.Checked(value);
        }

        /// <summary>
        /// The take-off (draft) angle: how far the loft leans off square as it leaves the section, with the sign of
        /// <see cref="ModelExtrudeOptions.Taper"/>: positive narrows the loft away from the section (its sides lean into the
        /// face it bounds, a hole's sides away from the hole), negative widens it; 0, the default, square. At the last section
        /// "away" is back along the loft, so a positive taper there widens the loft as it arrives. Within 90° less 1e-3 rad
        /// of square either way. A tapered end must be closed (an open section, or a point, fails with
        /// <see cref="ModelingDiagnostics.LoftOptionsConflict"/>).
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException">The taper isn't within 90° of square less 1e-3 rad.</exception>
        public Angle Taper
        {
            get;
            init => field = double.IsFinite(value.Radians) && Math.Abs(value.Radians) <= Math.PI / 2 - 1e-3
                ? value
                : throw new LayerArgumentOutOfRangeException(nameof(value), value.Degrees, "A loft's taper must lie within 90° of square, less 1e-3 rad.");
        }
    }

    /// <summary>
    /// Tangent (G1) to <see cref="Faces"/>, which the section's edges bound: the loft carries each face's surface on across
    /// the section, square to its edge, as a handle meets the boss it grows from. The section is cut into runs, parts of its
    /// edges along which the same faces lie the same ways, each face's way told by its edge along the section (decision
    /// 3279), and each run decided once: every face of the part the section lies on may be given (its caps, which carry on
    /// within the section's plane, are passed over); a run no face holds (further off than a millionth of the section's
    /// size) fails with <see cref="ModelingDiagnostics.LoftFaceOffSection"/>. The faces are those of the part beyond the
    /// section, the loft carrying on from them: a face that runs on under the loft, on its own side of the section, is passed
    /// over where a face beyond holds the same run, and where none does the loft continues it, over it (a cover rising over
    /// a dome's cap), each with a warning, <see cref="ModelingDiagnostics.LoftFaceUnderLoft"/>; a sliver, a face lying
    /// within the section's tolerance of it across its whole width, is taken as part of it, likewise, with
    /// <see cref="ModelingDiagnostics.LoftFaceSliver"/>.
    /// Where two or more faces lying the same way hold the same run their normals must agree there within 1e-7 rad, or the
    /// loft fails with <see cref="ModelingDiagnostics.LoftFacesDisagree"/> naming them, as it does where a disagreeing face's
    /// edge lies between one and two tolerances from the section; <see cref="Picks"/> settles either. The face carried on
    /// along each run is reported (<see cref="LoftReport.EndReport.Runs"/>). At a corner of the section the
    /// loft runs along the line both faces' tangent planes share there, so it is tangent to both. Met within 1e-7 rad,
    /// measured (<see cref="LoftReport.EndReport.AngleFromRequested"/>).
    /// </summary>
    public sealed record Tangent : SectionCondition
    {
        /// <summary>A condition tangent to <paramref name="faces"/>, with <paramref name="weight"/>.</summary>
        /// <exception cref="ArgumentException">No faces are given, or one is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public Tangent(IEnumerable<Face> faces, double weight = 1)
        {
            LayerArgumentNullException.ThrowIfNull(faces);
            Faces = [.. faces];
            Weight = weight;
        }

        /// <summary>The faces the loft carries on from.</summary>
        /// <exception cref="ArgumentException">No faces are given, or one is null.</exception>
        public ImmutableArray<Face> Faces
        {
            get;
            init => field = value.IsDefaultOrEmpty || value.Any(f => f.IsDefault)
                ? throw new LayerArgumentException("A tangent condition needs one face or more, none of them null.", nameof(value))
                : value;
        }

        /// <summary>
        /// Faces pinned to runs of the section (decision 3279): each pick's face is carried on along the run of the section
        /// its <see cref="FacePick.At"/> lies on (at a joint of two runs, those of them the face holds), or, without a point,
        /// along every run the face holds that no pick with a point lies on, in place of the face the loft would choose
        /// there. Where faces given that lie the same way along a run disagree, the loft is refused,
        /// <see cref="ModelingDiagnostics.LoftFacesDisagree"/>, and the message says how to pick one. A pick is never
        /// ignored: one whose face isn't among <see cref="Faces"/> fails with
        /// <see cref="ModelingDiagnostics.LoftOptionsConflict"/>, as do two picks on one run naming different faces and a
        /// pick without a point each run of whose face another pick settles; one whose face doesn't hold the section at its
        /// point, or anywhere, with <see cref="ModelingDiagnostics.LoftFaceOffSection"/>. Each end's picks are its own, where
        /// both ends are given the same faces too. Empty, the default: the loft chooses.
        /// </summary>
        /// <exception cref="ArgumentException">A pick is null.</exception>
        public ImmutableArray<FacePick> Picks
        {
            get;
            init => field = value.IsDefault ? [] : value.Any(p => p is null)
                ? throw new LayerArgumentException("A loft end's picks can't be null.", nameof(value))
                : value;
        } = [];

        /// <summary>How far the loft carries on along the faces: 1 is its mean speed.</summary>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public double Weight
        {
            get;
            init => field = Weights.Checked(value);
        }
    }

    /// <summary>
    /// Curvature-continuous (G2) to <see cref="Faces"/>: tangent to them as <see cref="Tangent"/> is, and bending as they
    /// bend across the section, so the faces' curvature carries on into the loft without a jump (reflections run on
    /// smoothly across the edge). Only the curvature square to the faces is matched; how the loft's speed changes along
    /// itself is left free (none). The faces' tangent planes are met within 1e-7 rad, and their normal curvature in every
    /// direction (across the edge and oblique to it) within 1e-6 of the larger of the face's largest principal curvature
    /// and one over the section's size (its furthest point from its center: a circle's radius), both measured
    /// (<see cref="LoftReport.EndReport.AngleFromRequested"/>, <see cref="LoftReport.EndReport.CurvatureFromRequested"/>); where
    /// the curvature can't be, the loft is refused with <see cref="ModelingDiagnostics.LoftInexact"/>, naming the section
    /// and the place. Two faces that meet smoothly at a point of the section but bend differently across it there fail with
    /// <see cref="ModelingDiagnostics.LoftFacesCurvatureDiffer"/>, as no surface can follow both. Faces holding the same
    /// run of the section lying the same way must agree in their bending across it too, or fail with
    /// <see cref="ModelingDiagnostics.LoftFacesDisagree"/>; a face under the loft where one beyond holds the run is passed
    /// over, not compared (a fillet face meets its wall G1 only): the loft bends as the one beyond. With rails the loft is
    /// the rail at each rail, so each rail must bend across the faces as they do there, or the loft is refused with
    /// <see cref="ModelingDiagnostics.LoftRailAgainstEnd"/> before anything is built, naming the rail and how far it is off
    /// (as it is for a rail fitted to the loft's spacing, as <see cref="ModelLoftOptions.RailsByHeight"/> fits every rail and
    /// crossings too uneven against the sections' spacing fit one; a rail drawn as several curves joined smoothly is taken
    /// as one where the join lies well inside the end's span, but each curve takes an equal share of the rail's parameter,
    /// so a join close to a section jumps its speed there and is refused); between the rails the loft without rails is corrected through the rails' maps until the surface as made
    /// bends as the faces do, measured. Rails that carry similar sections (circles about their centre) carry them
    /// whatever the loft between them does, so there the rails and the sections' centre must bend alike, as on a surface
    /// of revolution about the centre or as translates of one curve, or the loft is refused with
    /// <see cref="ModelingDiagnostics.LoftRailAgainstEnd"/>. Not with <see cref="LoftInterpolation.Straight"/>, nor at a
    /// point end (<see cref="ModelingDiagnostics.LoftOptionsConflict"/>). No open section (a half cylinder or half dome
    /// with straight rails) is known to build with rails and a Curvature or a Tangent end in this release: each tried is
    /// refused, by the angle it leaves the faces at (about half a degree) or because its rails don't move it as one.
    /// In a <see cref="LoftInterpolation.Smooth"/> loft it adds a row along the loft: two sections, both ends
    /// curvature-continuous, give cubics with two knots between them. In a <see cref="LoftInterpolation.NoOvershoot"/>
    /// loft every span is raised to degree 5 and the end span takes the curvature too, exactly; that span is proved to keep
    /// between its sections only where its poles show it (<see cref="LoftReport.OvershootReport.Proved"/>), and measured
    /// and warned elsewhere.
    /// </summary>
    public sealed record Curvature : SectionCondition
    {
        /// <summary>
        /// A condition curvature-continuous to <paramref name="faces"/>, with <paramref name="weight"/>: null, the default,
        /// for the loft's mean speed, which the loft may shorten (see <see cref="Weight"/>); a weight given is kept.
        /// </summary>
        /// <exception cref="ArgumentException">No faces are given, or one is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public Curvature(IEnumerable<Face> faces, double? weight = null)
        {
            LayerArgumentNullException.ThrowIfNull(faces);
            Faces = [.. faces];
            Weight = weight;
        }

        /// <summary>The faces the loft carries on from.</summary>
        /// <exception cref="ArgumentException">No faces are given, or one is null.</exception>
        public ImmutableArray<Face> Faces
        {
            get;
            init => field = value.IsDefaultOrEmpty || value.Any(f => f.IsDefault)
                ? throw new LayerArgumentException("A curvature condition needs one face or more, none of them null.", nameof(value))
                : value;
        }

        /// <summary>
        /// Faces pinned to runs of the section (decision 3279): each pick's face is carried on along the run of the section
        /// its <see cref="FacePick.At"/> lies on (at a joint of two runs, those of them the face holds), or, without a point,
        /// along every run the face holds that no pick with a point lies on, in place of the face the loft would choose
        /// there. Where faces given that lie the same way along a run disagree, the loft is refused,
        /// <see cref="ModelingDiagnostics.LoftFacesDisagree"/>, and the message says how to pick one. A pick is never
        /// ignored: one whose face isn't among <see cref="Faces"/> fails with
        /// <see cref="ModelingDiagnostics.LoftOptionsConflict"/>, as do two picks on one run naming different faces and a
        /// pick without a point each run of whose face another pick settles; one whose face doesn't hold the section at its
        /// point, or anywhere, with <see cref="ModelingDiagnostics.LoftFaceOffSection"/>. Each end's picks are its own, where
        /// both ends are given the same faces too. Empty, the default: the loft chooses.
        /// </summary>
        /// <exception cref="ArgumentException">A pick is null.</exception>
        public ImmutableArray<FacePick> Picks
        {
            get;
            init => field = value.IsDefault ? [] : value.Any(p => p is null)
                ? throw new LayerArgumentException("A loft end's picks can't be null.", nameof(value))
                : value;
        } = [];

        /// <summary>
        /// How far the loft carries on along the faces: 1 is its mean speed. Null, the default, builds as 1, except where
        /// that would carry the loft's end span past the loft's own size (the larger of its largest section's size and the
        /// span's length): there the loft shortens the tangent so the bend stays near the section, with the faces'
        /// curvature all the same, says so with <see cref="ModelingDiagnostics.LoftEndShortened"/>, and reports the weight
        /// used in <see cref="LoftReport.EndReport.Weight"/> (decision 3206). A weight given, 1 included, is never
        /// shortened: where it carries the loft past its sections, <see cref="ModelingDiagnostics.LoftOvershoot"/> warns.
        /// </summary>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public double? Weight
        {
            get;
            init => field = value is { } w ? Weights.Checked(w) : null;
        }
    }

    /// <summary>
    /// Along <see cref="Direction"/> everywhere on the section, the way the loft runs (from its first section towards its
    /// last, at either end); met exactly. A direction within 1e-3 of the section's plane, or against the loft's way, fails
    /// with <see cref="ModelingDiagnostics.LoftDirectionNotAlong"/>.
    /// </summary>
    public sealed record Along : SectionCondition
    {
        /// <summary>A condition along <paramref name="direction"/>, with <paramref name="weight"/>.</summary>
        /// <exception cref="ArgumentException">The direction is zero or not finite.</exception>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public Along(Vector3D direction, double weight = 1)
        {
            Direction = direction;
            Weight = weight;
        }

        /// <summary>The direction, of any length.</summary>
        /// <exception cref="ArgumentException">The direction is zero or not finite.</exception>
        public Vector3D Direction
        {
            get;
            init => field = double.IsFinite(value.X) && double.IsFinite(value.Y) && double.IsFinite(value.Z) && value.Magnitude > 0
                ? value
                : throw new LayerArgumentException("A loft's direction must be finite and not zero.", nameof(value));
        }

        /// <summary>How far the loft carries on along the direction: 1 is its mean speed.</summary>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public double Weight
        {
            get;
            init => field = Weights.Checked(value);
        }
    }

    private static class Weights
    {
        public static double Checked(double value) => double.IsFinite(value) && value > 0
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A loft's end weight must be positive and finite.");
    }
}

/// <summary>
/// How a loft joins the corners of one section to the next's where neither seams nor connectors are given (decision
/// 3310).
/// </summary>
public enum CornerPairing
{
    /// <summary>
    /// The default: corners matched by shape (decisions 3284, 3247 and 3310), each to the nearest in place round the
    /// loft and in how sharply it turns, over every way round, ties going to the least twist. Between sections with as
    /// many corners every corner is joined but a reflex one to a convex one; where the counts differ, a reflex corner only
    /// to a reflex corner and no join moving more than 0.15 of a turn in place. The same loft however the sections are
    /// turned, mirrored or drawn (from whichever vertex), but where two ways tie exactly as mirror images (a square to a
    /// square turned 45°, twisting 45° either way), which goes by the drawing; corners not joined land within the other
    /// section's edges, by arc length.
    /// </summary>
    Matched,

    /// <summary>
    /// As drawn: each section's seam at the vertex its outline is drawn from, and, where neighboring sections have as many
    /// vertices, each vertex joined to the one as far round from the start (corners and smooth joins alike, as the
    /// kernel's loft joins them); otherwise the rest paired by arc length from the seams.
    /// </summary>
    DrawingOrder,
}

/// <summary>
/// How a loft's side faces were made round a loop of its sections (<see cref="LoftReport.LateralFaces"/>,
/// <see cref="LoftReport.HoleChain.LateralFaces"/>; decisions 3511 and 3512).
/// </summary>
public enum LoftLateralFaces
{
    /// <summary>
    /// A face between each two neighboring breakpoints (decision 2712): where a section has a corner, or a smooth join where
    /// its shape changes (a rounded rectangle's, decision 3376), or a connector other than the seam is given (by
    /// <see cref="ModelLoftOptions.Connectors"/>, a tag or a rail); where the faces so cut meet at a crease between the
    /// sections (sections paired at paces in different ratios at a breakpoint: turned ellipses, a spline blob to a circle),
    /// or a face is a rational B-spline of several spans (by <see cref="LoftPairing.ArcLengthThroughout"/>), which one face
    /// smooth across couldn't hold exactly; for an open loft; and for a loop cut along the loft (beside a rail, or where it
    /// closes to a point at a middle section).
    /// </summary>
    Split,

    /// <summary>
    /// One face round the loop (in each band, for a <see cref="LoftInterpolation.Straight"/> or
    /// <see cref="LoftInterpolation.NoOvershoot"/> loft through more than two sections), with a seam edge where its first
    /// face starts: the faces it would be split into, their surfaces joined end to end, exactly (each step the same surface,
    /// no fitting), so the shape is the same, and smooth (C1) across where they met. Each section is one edge round it.
    /// Not given in 0.13.0 (decision 3513): the kernel's shell can't yet open every such face, so these loops stay
    /// <see cref="Split"/> until it can.
    /// </summary>
    Joined,

    /// <summary>
    /// As <see cref="Joined"/>, its sections all circles on one axis, joined without twist: each face on the exact
    /// cylinder, cone or surface of revolution the loft lies on, within the plain faces' tolerance (1e-8 mm, and 1e-12 of
    /// the loft's reach from the origin), and each section's edge its circle. In 0.13.0 only cylinders and cones (each
    /// band between two circles straight along the loft: two circles, a Straight loft); a loft whose surface of revolution
    /// would have a curved meridian is <see cref="Split"/> (decisions 3513, 3514).
    /// </summary>
    Revolved,
}

/// <summary>How a loft pairs the points of one section with the next's between the points it joins.</summary>
public enum LoftPairing
{
    /// <summary>
    /// By arc length: between two joined points (vertices, connectors and seams), equal fractions of each section's length
    /// are paired. Within each face the sections' own exact curves are paired by their parameters, which for a line is its
    /// length and for a circular arc its angle; elsewhere (an ellipse, a B-spline) that strays from equal arc length:
    /// <see cref="LoftReport.PairingDeviation"/> says how far, and past a thousandth of a face the loft warns with
    /// <see cref="ModelingDiagnostics.LoftPairingApproximate"/>. Connectors place points exactly where it matters.
    /// </summary>
    ArcLength,

    /// <summary>By each edge's own parameter: equal fractions of the edges' parameter ranges, summed round the section.</summary>
    Parameter,

    /// <summary>
    /// By arc length throughout, asked for: as <see cref="ArcLength"/> between the joined points, and within each face too,
    /// to 1e-5 of the face's width. Where the sections' own exact curves don't run evenly together (an ellipse, a
    /// B-spline), some are reparametrized: fitted within 1e-8 mm of the same curves run evenly, with more knots, at the
    /// face's own degree where that serves and higher where it doesn't (up to three times the curve's). That costs:
    /// roughly 7 to 25 times the poles and 1 to 6 times the time of the same loft by <see cref="ArcLength"/>, and later
    /// Booleans on the result take longer too. Where it can't be done (a curve approximated, a fit past 4096 poles, or the
    /// loft so made refused, most often as not shown free of folds), the faces are as by <see cref="ArcLength"/>, and past 1e-5
    /// the loft warns with <see cref="ModelingDiagnostics.LoftPairingApproximate"/>, its value <c>fell-back</c> 1 where the
    /// loft so made was refused.
    /// </summary>
    ArcLengthThroughout,
}

/// <summary>
/// What a loft did (<see cref="Operations.Loft(IEnumerable{Shape}, ModelLoftOptions?)"/>): the seams and connectors it joined, chosen or
/// given, how it paired the sections, how far each pair of sections twists, and how it leaves and arrives at its ends,
/// measured on the solid's own surfaces.
/// </summary>
public sealed record LoftReport
{
    /// <summary>A line the loft runs along between two sections: an edge of the solid.</summary>
    /// <param name="Section">The section it starts on; it ends on the next (the first, for a closed loft's last).</param>
    /// <param name="From">Where it starts.</param>
    /// <param name="To">Where it ends.</param>
    /// <param name="IsSeam">Whether it joins the two sections' seams.</param>
    /// <param name="IsChosen">Whether the loft chose it (no seams or connectors given for these sections), rather than the caller.</param>
    public sealed record Connector(int Section, Point3D From, Point3D To, bool IsSeam, bool IsChosen)
    {
        /// <summary>The tag whose points it joins (<see cref="ModelLoftOptions.Tags"/>, or a rail's tag); null for none.</summary>
        public string? Tag { get; init; }

        /// <summary>The rail whose crossings it joins, by its place in <see cref="ModelLoftOptions.Rails"/>; null for none.</summary>
        public int? Rail { get; init; }
    }

    /// <summary>
    /// How a loft followed one of its rails (<see cref="ModelLoftOptions.Rails"/>; decisions 3281 to 3283).
    /// </summary>
    public sealed record RailReport
    {
        /// <summary>Where the rail crosses each section, in the loft's order (a point section's point for a tip).</summary>
        public required ImmutableArray<Point3D> Crossings { get; init; }

        /// <summary>
        /// The largest distance between the loft's edge along the rail and the rail, measured: on every span of the edge and
        /// of the rail, at the degree plus two points a span (eight at least), each found on the rail by Newton's method,
        /// every local largest refined, and at every crossing. Past 1e-7 mm the loft is refused.
        /// <see cref="FigureBasis.Measured"/>, raised by its rounding (decisions 3515, 3516).
        /// </summary>
        public required Figure Deviation { get; init; }

        /// <summary>Whether the rail runs on before the first section, and was trimmed there.</summary>
        public required bool TrimmedStart { get; init; }

        /// <summary>Whether the rail runs on past the last section, and was trimmed there.</summary>
        public required bool TrimmedEnd { get; init; }

        /// <summary>
        /// The loft's sharpest bending beside the rail, over the sharpest of what it was made from there (the sections, the
        /// rails, the loft without rails): about 1 where the rail leads the loft as it would go, more where it forces a
        /// ridge. Past 5 the loft warns with <see cref="ModelingDiagnostics.LoftRailStrained"/>. A ratio of two figures each
        /// taken on a fixed grid: <see cref="FigureBasis.Estimate"/> (decision 3483).
        /// </summary>
        public required Figure Strain { get; init; }

        /// <summary>
        /// How far, along the loft's axis, the rail's point at a given place along the loft lies from its neighbors' (less
        /// their difference at the sections): rails drawn with their points spaced differently. Past 1e-7 of the loft's size the
            /// loft warns with <see cref="ModelingDiagnostics.LoftRailParametersDiffer"/>, as rails of one shape then shape it
        /// as rails that differ, with many more poles; rails drawn on one parameter don't. Taken at 201 even places along
        /// the loft and on every span of both rails, every local largest refined: <see cref="FigureBasis.Measured"/>, raised
        /// by its rounding (decisions 3515, 3516).
        /// </summary>
        public required Figure ParameterSpread { get; init; }

        /// <summary>
        /// The largest jump in curvature (relative to the curvature there) across a middle section of the loft's surface
        /// beside the rail, where the rail's crossings aren't spaced as the sections are and the loft can only be made
        /// slope-continuous there (decision 3283); 0 elsewhere. A <see cref="LoftInterpolation.Smooth"/> loft warns of any
        /// with <see cref="ModelingDiagnostics.LoftRailCurvatureBreak"/>. Taken on every span across each face beside the
        /// rail, every local largest refined: <see cref="FigureBasis.Measured"/>, raised by its rounding (decisions 3515,
        /// 3516).
        /// </summary>
        public required Figure CurvatureJump { get; init; }

        /// <summary>
        /// Whether the rail was fitted to the loft's spacing (within 5e-8 mm) rather than taken exactly: by
        /// <see cref="ModelLoftOptions.RailsByHeight"/>, or where its crossings are spaced too unevenly
        /// (<see cref="ModelingDiagnostics.LoftRailFitted"/>).
        /// </summary>
        public required bool Fitted { get; init; }
    }

    /// <summary>How the loft leaves its first section or arrives at its last; the angles are held in degrees.</summary>
    /// <param name="Requested">The condition asked.</param>
    /// <param name="AngleFromNormal">The largest angle between the loft's surface and the section's normal along the section:
    /// 0 where it meets the section square; null for a section that isn't planar (NaN before 0.11).</param>
    /// <param name="AngleFromRequested">The largest angle from what was asked, measured on the surface at nine points across
    /// each face (for <see cref="SectionCondition.Tangent"/>, <see cref="SectionCondition.Curvature"/> and a taper, at every
    /// knot across it and four points between each two, and sixteen more across a span where those come within half the
    /// tolerance, as finely as the end was made): for <see cref="SectionCondition.Perpendicular"/> square, the same as <paramref name="AngleFromNormal"/>, for
    /// <see cref="SectionCondition.Along"/> between the loft's surface and the direction, for
    /// <see cref="SectionCondition.Tangent"/> and <see cref="SectionCondition.Curvature"/> between the loft's surface and the
    /// faces' (within 1e-7 rad, else the loft is refused); for a tapered <see cref="SectionCondition.Perpendicular"/>, between
    /// the loft's surface and the leaning planes; null for <see cref="SectionCondition.Free"/>.</param>
    public sealed record EndReport(SectionCondition Requested, Angle? AngleFromNormal, Angle? AngleFromRequested)
    {
        /// <summary>
        /// For <see cref="SectionCondition.Curvature"/>, how far the loft's curvature at the section strays from the
        /// faces': the largest difference in normal curvature in any direction the loft sets (across the section's edge and
        /// every direction oblique to it; along the edge it is the section's own curve's), over the larger of the face's
        /// largest principal curvature there and one over the section's size (its furthest point from its center: a
        /// circle's radius), searched across each span of each face, broken wherever the section crosses a knot line of the
        /// face it lies on, and each piece at Chebyshev points in the loft's parameter and in the face's own (then about every
        /// local largest of them: a search, not a bound; on a face
        /// whose structure isn't read, a swept surface on an offset curve or one known only by evaluating it, a feature
        /// narrower than the points' spacing can pass unseen) and within 1e-6, else the loft is refused; within half that where the loft lies more
        /// than ten of the section's sizes from the origin, whose rounding moves the curvature; null for the other conditions.
        /// <see cref="FigureBasis.Measured"/> (decision 3483); where the search was spared and the proof decided the end,
        /// the proved bound, which says <see cref="FigureBasis.Measured"/> too until the proof's rounding is audited.
        /// </summary>
        public Figure? CurvatureFromRequested { get; init; }

        /// <summary>Where <see cref="CurvatureFromRequested"/> is largest; null where that is null.</summary>
        public Point3D? CurvatureFromRequestedAt { get; init; }

        /// <summary>
        /// For <see cref="SectionCondition.Curvature"/>, how far the loft's normal curvature along the section's edge
        /// differs from the faces', on the same scale as <see cref="CurvatureFromRequested"/>; null for the other
        /// conditions. Reported, never refused: along the edge the loft's curvature is the section's own curve's, which
        /// no loft can change, so it differs from the faces' only as far as the section isn't on them to second order (a
        /// section approximated where a face was cut, as a torus cut by a plane, differs by about 1e-5; one lying
        /// exactly on the faces, by rounding). It shows how closely the section given follows the faces it should meet.
        /// Searched as <see cref="CurvatureFromRequested"/> is: <see cref="FigureBasis.Measured"/> (decision 3483).
        /// </summary>
        public Figure? CurvatureAlongSection { get; init; }

        /// <summary>Where <see cref="CurvatureAlongSection"/> is largest; null where that is null.</summary>
        public Point3D? CurvatureAlongSectionAt { get; init; }

        /// <summary>
        /// For <see cref="SectionCondition.Curvature"/>, whether <see cref="CurvatureFromRequested"/> is proved within its
        /// tolerance at every point of the section, not only where it was measured (a Taylor-model bound across each span
        /// of each face; a loft that can't be shown to follow its faces is refused with
        /// <c>modeling.loft-not-proved</c>): false where a face's surface isn't one the proof reads (an offset, an
        /// extrusion or revolution, or one known only by evaluating it), whose end is the search's alone; null for the
        /// other conditions.
        /// </summary>
        public bool? Proved { get; init; }

        /// <summary>
        /// The proved bound on <see cref="CurvatureFromRequested"/> over the whole section, within the tolerance; null
        /// where <see cref="Proved"/> isn't true. It bounds the true value at every point: a value measured in double
        /// arithmetic, <see cref="CurvatureFromRequested"/> included, may read above it by that measure's own rounding
        /// (a few hundred units in the last place of the curvatures compared, so at a loft matching its face to rounding,
        /// a bound of 7e-29 beside a search's 1e-15). Its basis is <see cref="FigureBasis.Proved"/>: the proof's
        /// rounding is audited (decisions 3483 and 3589).
        /// </summary>
        public Figure? CurvatureFromRequestedBound { get; init; }

        /// <summary>
        /// For <see cref="SectionCondition.Tangent"/> and <see cref="SectionCondition.Curvature"/>, the face the loft carries
        /// on along each run of the section (decision 3279), in order round each loop (the outer's first, then each
        /// hole's, as <see cref="EndRun.Loop"/> says); empty for the other conditions.
        /// </summary>
        public ImmutableArray<EndRun> Runs { get; init; } = [];

        /// <summary>
        /// For <see cref="SectionCondition.Curvature"/>, how far the loft moved the section's edge onto the faces, in mm:
        /// where a piece of it lies off a B-spline or Bézier face it carries on by more than a ten-thousandth of the hold
        /// distance (1e-6 · max(1, the section's size)) but within it, the loft is built from that piece brought onto the
        /// face (within the section's plane where it is planar, so its cap stays flat; to within a ten-thousandth of the
        /// hold, and never further than the hold from the edge given), so its curvature can be proved there (decision
        /// 3221). The largest such move, over the section and its holes; 0 where nothing moved (a section on its faces,
        /// or on planes, spheres, cylinders, cones and tori, which are proved wherever it lies within the hold); null for
        /// the other conditions. Measured on every span of the fit and of the piece given, every local largest refined, and
        /// at the moved vertex: <see cref="FigureBasis.Measured"/>, raised by its rounding (decisions 3515, 3516); where
        /// nothing moved, an <see cref="FigureBasis.Exact"/> 0 (decision 3483).
        /// </summary>
        public Figure? SectionMoved { get; init; }

        /// <summary>The point of the section given that moved furthest (<see cref="SectionMoved"/>); null where nothing moved.</summary>
        public Point3D? SectionMovedAt { get; init; }

        /// <summary>
        /// The weight the end was built with. Equal to the condition's own (1 where a <see cref="SectionCondition.Curvature"/>
        /// end gives none), except for a Curvature end without a weight that the loft shortened (decision 3206), which
        /// <see cref="ModelingDiagnostics.LoftEndShortened"/> also notes. Null for conditions without a weight.
        /// </summary>
        public double? Weight { get; init; }
    }

    /// <summary>A run of a Tangent or Curvature end's section, a part of one of its edges along which the same faces lie
    /// the same ways, and the face the loft carries on along it (decision 3279).</summary>
    /// <param name="Loop">Which loop of the section the run lies on: 0 the outer, then 1 + the hole's place among the
    /// section's face's inner wires (as <c>InnerWires()</c> lists them).</param>
    /// <param name="Edge">Which edge of its loop the run lies on, from 0, in the order the loft runs round the loop.</param>
    /// <param name="From">Where the run starts, the way the loft runs round the loop.</param>
    /// <param name="To">Where it ends.</param>
    /// <param name="Face">The face carried on: its place among those the end is given, from 0.</param>
    /// <param name="How">How that face was found.</param>
    /// <param name="Passed">The faces given passed over along it (under the loft, or slivers), by their places among those
    /// given.</param>
    public sealed record EndRun(int Loop, int Edge, Point3D From, Point3D To, int Face, LoftRunFound How, ImmutableArray<int> Passed);

    /// <summary>
    /// A hole the loft carries through its sections (decision 3249): one hole of each face, matched section to section,
    /// lofted as its own loop of faces by the outer's rule and spacing, so it is a hole through the solid.
    /// </summary>
    /// <param name="InnerWires">Which inner wire of each section's face it is, as the face's <c>InnerWires()</c> lists them.</param>
    /// <param name="Seams">Its seam on each section, where its first face starts.</param>
    /// <param name="Connectors">The lines it runs along between sections, as <see cref="Connectors"/> says for the outer.</param>
    /// <param name="LateralFaceCount">How many faces round it, as <see cref="LateralFaceCount"/> counts them for the outer.</param>
    public sealed record HoleChain(ImmutableArray<int> InnerWires, ImmutableArray<Point3D> Seams, ImmutableArray<Connector> Connectors, int LateralFaceCount)
    {
        /// <summary>How its faces were made round it, as <see cref="LoftReport.LateralFaces"/> says for the outer.</summary>
        public LoftLateralFaces LateralFaces { get; init; }
    }

    /// <summary>
    /// How far a loft strays past its sections between neighbors (<see cref="Overshoot"/>). At each point across
    /// a span, the loft is compared with the two sections' points it runs between: in each coordinate of the loft's frame
    /// (its axis from the first section's center to the last's, and across it towards the first section's seam; for a
    /// ring, the span's own), how far past both; and how much further from the span's axis (the line through its two
    /// sections' centers) than both. Where the span's sections turn to each other (a bend), the loft is also compared with
    /// the region its two sections sweep round the bend (the first carried to the second by the screw motion between
    /// them, or cut across the corner as a straight loft cuts it), set by the sections alone and not by the loft's rule,
    /// and the smaller figure stands: like sections that follow the bend measure 0, and any departure from it is measured.
    /// </summary>
    public sealed record OvershootReport
    {
        /// <summary>
        /// The furthest, as a share of the largest section's size (its furthest point from its center); 0 where none is
        /// found. Where <see cref="Proved"/>, 0 on <see cref="FigureBasis.Measured"/> until the proof's rounding is audited;
        /// otherwise sampled on every span of every unproved cell, every local largest refined (past rounding's floor, 1e-12
        /// of the size): <see cref="FigureBasis.Measured"/>; either way raised by its rounding (decisions 3515, 3516).
        /// </summary>
        public required Figure Largest { get; init; }

        /// <summary>The span it is in, by its first section (from 0).</summary>
        public required int Span { get; init; }

        /// <summary>Where it is; where none is found, the first section's seam.</summary>
        public required Point3D At { get; init; }

        /// <summary>
        /// Whether the loft's surfaces prove there is none (within 1e-12 of the loft's size) on every span, by the straight
        /// comparison: always for <see cref="LoftInterpolation.Straight"/>, and for any loft where each pole's way between
        /// neighboring sections keeps between them, all at one pace or all the same way. Where it is false,
        /// <see cref="Largest"/> is measured (by sampling, refined about its peaks and where the two sections' coordinates
        /// cross), not proved.
        /// </summary>
        public required bool Proved { get; init; }

        // Each span's own largest (decision 3206), as Largest is: the worst span's is Largest, the others' as sampled (refined
        // along the loft, not across it). Default where not measured span by span (along a centerline)
        internal ImmutableArray<double> Spans { get; init; }

        // Each span's length, its two sections' centers apart, as a share of the largest section's size (decision 3206)
        internal ImmutableArray<double> Lengths { get; init; }
    }

    /// <summary>The pairing used.</summary>
    public required LoftPairing Pairing { get; init; }

    /// <summary>The rule the loft took between its sections.</summary>
    public required LoftInterpolation Interpolation { get; init; }

    /// <summary>Each section's seam, where its first face starts: an open section's start, a point section's point.</summary>
    public required ImmutableArray<Point3D> Seams { get; init; }

    /// <summary>Every line joined between consecutive sections, seams first, each pair of sections in turn.</summary>
    public required ImmutableArray<Connector> Connectors { get; init; }

    /// <summary>
    /// For each pair of consecutive sections (the last and the first too, for a closed loft), the mean angle that the
    /// loft turns about its way between them, each point of one taken to its partner, about their centers; positive
    /// anticlockwise looking along the loft; held in degrees. A pair with a point section doesn't twist: 0.
    /// </summary>
    public required ImmutableArray<Angle> Twists { get; init; }

    /// <summary>
    /// The largest share of a face's width by which the pairing within it strays from <see cref="Pairing"/>'s equal
    /// fractions: at a ruling across a face, the difference between two consecutive sections' fractions of their parts
    /// there. 0 for lines, under 1e-5 for circular arcs, more for ellipses and B-splines by arc length (two 12 × 4
    /// ellipses a quarter turn apart: 0.287). Past 1e-3 the loft warns, with
    /// <see cref="ModelingDiagnostics.LoftPairingApproximate"/>. By <see cref="LoftPairing.ArcLengthThroughout"/>, under
    /// 1e-5 where the curves can be reparametrized (the two ellipses: 2.4e-6), and the loft warns past 1e-5. Sampled
    /// at 64 even places and on every span of the sections' curves across each face, every local largest refined:
    /// <see cref="FigureBasis.Measured"/>, raised by its rounding (decisions 3515, 3516).
    /// </summary>
    public required Figure PairingDeviation { get; init; }

    /// <summary>How the loft leaves its first section; null for a closed loft.</summary>
    public required EndReport? Start { get; init; }

    /// <summary>How the loft arrives at its last section; null for a closed loft.</summary>
    public required EndReport? End { get; init; }

    /// <summary>
    /// The lateral faces round the loft (in each band, for a <see cref="LoftInterpolation.Straight"/> or
    /// <see cref="LoftInterpolation.NoOvershoot"/> loft): 1 where <see cref="LateralFaces"/> is
    /// <see cref="LoftLateralFaces.Revolved"/> (a loft of coaxial circles has one face with a seam edge, decisions 3511 to
    /// 3513); else one between each pair of neighboring joined points, a face also cut where a section's arc of a
    /// circle or an ellipse would span more than half a turn (decision 2712).
    /// </summary>
    public required int LateralFaceCount { get; init; }

    /// <summary>
    /// How the side faces were made round the outer loop (decisions 3511 and 3512): <see cref="LoftLateralFaces.Split"/> a face
    /// between each two breakpoints, <see cref="LoftLateralFaces.Joined"/> one face round, <see cref="LoftLateralFaces.Revolved"/> one
    /// face round on the exact cylinder, cone or surface of revolution. Each hole's is <see cref="HoleChain.LateralFaces"/>.
    /// </summary>
    public LoftLateralFaces LateralFaces { get; init; }

    /// <summary>
    /// How far the loft strays past its sections between neighbors, proved or measured; on every loft, whether it warns
    /// or not (<see cref="ModelingDiagnostics.LoftOvershoot"/>). Where none is found, 0 at the first section's seam.
    /// </summary>
    public required OvershootReport Overshoot { get; init; }

    /// <summary>The holes it carries through its sections, one chain for each hole of a face (decision 3249); empty for sections without holes, and empty where not set.</summary>
    public ImmutableArray<HoleChain> Holes { get; init; } = [];

    /// <summary>How it followed each rail, in the order <see cref="ModelLoftOptions.Rails"/> gives them; empty without rails.</summary>
    public ImmutableArray<RailReport> Rails { get; init; } = [];

    /// <summary>
    /// How a loft was held square to its centerline (<see cref="ModelLoftOptions.Centerline"/>; decisions 3232
    /// to 3237).
    /// </summary>
    public sealed record CenterlineReport
    {
        /// <summary>Where the centerline passes through each section's plane (a point section's foot on it), in the loft's order.</summary>
        public required ImmutableArray<Point3D> Crossings { get; init; }

        /// <summary>
        /// How far the loft strays from the squareness it keeps, not how far its sections as drawn are tilted (those are
        /// <see cref="Tilts"/>, and never counted here): the largest angle between a section of the loft and the plane square to the centerline it should lie in, on the
        /// spans between two square sections (decision 3241: beside a tilted one, <see cref="LargestBlendTilt"/>),
        /// measured at the square sections and at eight places along each span of the surface, at eight points of each span across,
        /// half the spread of their distances from the plane over the furthest reach from the centerline: rounding where the
        /// loft is exact, the fit's error elsewhere.
        /// </summary>
        public required Angle LargestTilt { get; init; }

        /// <summary>
        /// Each section's tilt (decision 3241): the angle between its plane and the plane square to the centerline where
        /// the centerline passes through it, in the loft's order (none for a point section). Within 1e-7 rad a section is
        /// square; past it, its tilt is blended out over the spans beside it, which <see cref="LargestBlendTilt"/> measures.
        /// </summary>
        public ImmutableArray<Angle> Tilts { get; init; } = [];

        /// <summary>
        /// The largest tilt on the spans beside a tilted section (decision 3241): the sections' own and the loft's, measured
        /// as <see cref="LargestTilt"/> is; none without a tilted section. <see cref="LargestTilt"/> measures only the spans
        /// between two square sections, where the loft is held square.
        /// </summary>
        public Angle LargestBlendTilt { get; init; }

        /// <summary>
        /// The largest distance between the loft as made and the loft as defined (its sections carried along the
        /// centerline), measured at the degree plus three places along each span from its poles, every local largest
        /// refined: rounding where exact, at most the tolerance (1e-9 of the loft's size, at least 5e-8 mm) where fitted, or
        /// the loft is refined further or refused. <see cref="FigureBasis.Measured"/>, raised by its rounding (decisions
        /// 3515, 3516).
        /// </summary>
        public required Figure Deviation { get; init; }

        /// <summary>Whether any stretch of the centerline was fitted (anything but lines and circular arcs).</summary>
        public required bool Fitted { get; init; }

        /// <summary>
        /// At the tightest bend found, how far the loft reaches towards the centerline's center of curvature over the radius
        /// there: under 1, or the loft would fold and is refused (<see cref="ModelingDiagnostics.LoftCenterlineTooTight"/>).
        /// Measured on the loft's own points at nine places of each stretch the bend proof tried and three of each span of
        /// the centerline's curve there: a measure, not a bound, close to the largest (0.926 where a dense measure finds
        /// 0.922 in the tests). 0 along a centerline without bends, or where the loft reaches only away from its bends.
        /// </summary>
        public required double TightestRatio { get; init; }

        /// <summary>The centerline's radius of curvature at the tightest bend found (infinite without bends).</summary>
        public required double TightestRadius { get; init; }

        /// <summary>The centerline's point at the tightest bend found.</summary>
        public required Point3D TightestPoint { get; init; }
    }

    /// <summary>How the loft was held square to its centerline; null without one.</summary>
    public CenterlineReport? Centerline { get; init; }

    /// <summary>
    /// The poles of all its lateral faces' surfaces, summed: what later operations on it carry. A loop whose faces are
    /// <see cref="LoftLateralFaces.Revolved"/> is counted as its joined B-spline surface would be, more than its cylinders, cones
    /// and meridians carry.
    /// </summary>
    public int PoleCount { get; init; }

    /// <summary>The largest degree of its lateral faces' surfaces, across (U) and along (V) the loft.</summary>
    public (int U, int V) LargestDegree { get; init; }

    /// <summary>
    /// The tolerance of the loft's inner fits, mm, and which term set it: what every section's curve, every curve on a
    /// surface and its edges are held to (a tenth of it for a reparametrized section's fit): <see cref="ModelLoftOptions.Tolerance"/>
    /// as given, or the loft rule's (<see cref="ModelingTolerances.Loft"/>, decision 3705), 1e-9 of the sections' size, at
    /// least 1e-7 mm, so a loft up to 100 mm across keeps 1e-7.
    /// </summary>
    public AppliedTolerance AppliedTolerance { get; init; }
}

/// <summary>A loft's part and its report (<see cref="Operations.Loft(IEnumerable{Shape}, ModelLoftOptions?)"/>).</summary>
public sealed record LoftedPart(Part Part, LoftReport Report);

/// <summary>
/// A surface loft's surface, one shell as a sketch (a sweep of a curve gives one too), and its report
/// (<see cref="Operations.SurfaceLoft"/>).
/// </summary>
public sealed record LoftedSurface(Sketch Surface, LoftReport Report) : IReported
{
    IReported IReported.Carrying(Func<ModelShape, ModelShape> carry) => this with { Surface = (Sketch)carry(Surface) };

    ModelShape IReported.Made => Surface;
}
