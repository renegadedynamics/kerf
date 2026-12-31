using System.Collections.Immutable;

namespace Kerf.Modeling;

// The options of the modeling layer's operations with more than a few settings, in place of long lists of optional
// parameters, as the kernel's operations take them: XxxOptions? options = null, null meaning XxxOptions.Default. Where the
// kernel has a record for the same operation, the modeling layer's is ModelXxxOptions (rename spec V8).

/// <summary>How <see cref="Operations.Extrude(IShape, double, ModelExtrudeOptions?)"/> extrudes.</summary>
public sealed record ModelExtrudeOptions : IHoldsPlaces
{
    object IHoldsPlaces.Moved(Placement by) =>
        RoundedCorners.IsDefaultOrEmpty ? this : this with { RoundedCorners = [.. RoundedCorners.Select(v => Relocation.Of(v, by))] };

    /// <summary>The defaults: along each face's normal, one way, no taper, cleaned.</summary>
    public static ModelExtrudeOptions Default { get; } = new();

    /// <summary>The direction to extrude in, instead of each face's normal; non-planar faces need it.</summary>
    public Vector3D? Direction { get; init; }

    /// <summary>Extrude both ways from the faces, the same each way; <see cref="SecondAmount"/> gives the second side a length of its own.</summary>
    public bool BothDirections { get; init; }

    /// <summary>
    /// How far the extrusion also runs the other way from the faces, away from its first side; null (the default) for one side only.
    /// The two sides are one solid. With an extrusion up to a target, the second side is this distance.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The length isn't a finite distance of zero or more.</exception>
    public double? SecondAmount
    {
        get;
        init => field = value is not { } second || double.IsFinite(second) && second >= 0 ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "The second side's length must be a distance of zero or more: it already runs the other way.");
    }

    /// <summary>
    /// The second side's taper, with <see cref="SecondAmount"/> or <see cref="BothDirections"/>: positive narrows it away from the
    /// face, as <see cref="Taper"/> does the first; null (the default) for the first's.
    /// </summary>
    public Angle? SecondTaper { get; init; }

    /// <summary>
    /// How far from the faces the extrusion starts, along each face's normal (or <see cref="Direction"/>); negative behind them. Each
    /// side's length is from there, and an extrusion up to a target looks for it from there.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The offset isn't finite.</exception>
    public double StartOffset
    {
        get;
        init => field = double.IsFinite(value) ? value : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A start offset must be finite.");
    }

    /// <summary>
    /// For an extrusion up to a target, how far past the face reached it ends, measured along the extrusion: the face's own shape
    /// moved on (positive) or stopped short of (negative). Zero, the default, ends on it.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The offset isn't finite.</exception>
    public double EndOffset
    {
        get;
        init => field = double.IsFinite(value) ? value : throw new LayerArgumentOutOfRangeException(nameof(value), value, "An end offset must be finite.");
    }

    /// <summary>
    /// For an extrusion up to a target that covers only part of the profile: end on the face reached carried on past its edges, as far as
    /// the profile needs. It can be carried on where it is a plane, or a cylinder, cone or sphere, of which only the side that is met is, and where what the
    /// profile meets is all one such surface; otherwise the extrusion is refused. Where the target covers all of the profile it changes nothing. A target that is a single face is carried on even where the profile
    /// misses it. False, the default, refuses a target that doesn't cover the profile
    /// (<see cref="ModelingDiagnostics.ExtentNotReached"/>).
    /// </summary>
    public bool ExtendTarget { get; init; }

    /// <summary>
    /// Extrude a wall along the profile's curves instead of filling them, the profile then being open or closed curves in a plane, or
    /// faces, whose outlines are walled; null (the default) to extrude the faces. Curves are extruded along the normal of their plane, on
    /// the side of their own placement's Z (or +Z), or along <see cref="Direction"/>, which curves in a plane seen from either side need.
    /// Walls of separate curves that meet are joined.
    /// </summary>
    public ThinWall? Thin { get; init; }

    /// <summary>
    /// A taper angle: positive narrows the extrusion away from the face, negative widens it. The sides are
    /// drafted where they are planes, cylinders or cones, which keeps sharp corners sharp, and otherwise ruled exactly,
    /// each edge's side to its own offset (decision 2927), or lofted where they can't be. A side extruded up to a
    /// target takes none, and is misuse with one. Each section is the face's outline moved in (or out) with sharp corners (or rounded where they open,
    /// with <see cref="TaperCorners"/>), so a taper past where that
    /// changes the outline's shape fails, as does a solid further from the taper than
    /// <see cref="MaxTaperDeviation"/> (<see cref="ModelingDiagnostics.TaperChangesShape"/>,
    /// <see cref="ModelingDiagnostics.TaperInexact"/>).
    /// </summary>
    public Angle Taper { get; init; }

    /// <summary>
    /// How far, in millimetres, a taper's sides that aren't drafted may stray from the taper's and still be built
    /// (decision 2934). Kerf rules a profile's free-form sides exactly, and lines and arcs where their draft fails
    /// (decision 2927), lofting a wire only where its sides can't be ruled, and measures the sides against the taper's:
    /// within Kerf.Modeling's tolerance it's built; beyond it, within this limit, it's built with the
    /// warning <see cref="ModelingDiagnostics.TaperApproximate"/>, saying how far; further, it fails with
    /// <see cref="ModelingDiagnostics.TaperInexact"/>. <see cref="DefaultMaxTaperDeviation"/> by default.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The limit isn't a finite distance of zero or more.</exception>
    public double MaxTaperDeviation
    {
        get;
        init => field = double.IsFinite(value) && value >= 0
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A deviation limit must be a distance of zero or more.");
    } = DefaultMaxTaperDeviation;

    /// <summary>
    /// The deviation limit a taper is built within unless a caller gives one: 0.05 mm (decision 2934). Under K3c's
    /// lofts it let through Liberation Sans's D at size 10 and 50 (2e-3 and 1.05e-2 off) and a Bézier
    /// arch at 20° (0.02), and refused lofts about half a millimeter off (the letters t, f and P); ruled, each of those is
    /// within 1e-7, so the limit now judges the loft a wire falls back on.
    /// </summary>
    public const double DefaultMaxTaperDeviation = 0.05;

    /// <summary>
    /// How a taper makes its outline's corners: <see cref="Kerf.Modeling.TaperCorners.Sharp"/> by default, or
    /// <see cref="Kerf.Modeling.TaperCorners.Rounded"/>, the true offset, which rounds each corner the taper opens out
    /// about the profile's vertex, so no side is carried on past its end there and such a corner never fails
    /// <see cref="ModelingDiagnostics.TaperCornerGap"/>. A corner the taper closes stays sharp either way.
    /// </summary>
    public TaperCorners TaperCorners { get; init; }

    /// <summary>
    /// With <see cref="TaperCorners"/> rounded, the profile's vertices whose corners are rounded; empty (the default, or
    /// a default array), every corner the taper opens out. A vertex is matched by its point, within Kerf.Modeling's
    /// tolerance. A vertex named at a corner the taper closes (a convex corner narrowing, a concave one widening) stays
    /// sharp, as the true offset is sharp there. One that isn't a vertex of a face extruded is refused, as is a list given
    /// with sharp corners, which would round nothing.
    /// </summary>
    public ImmutableArray<Vertex> RoundedCorners { get; init; } = [];

    /// <summary>
    /// The holes' walls taper the other way (decision 3045). By default a tapered face's holes take the taper so that the
    /// solid's walls all lean one way, as a draft does (a face narrowing upward has its holes widening); with this, each
    /// hole's wall takes the opposite angle, so the holes narrow with the outline. It was <c>ExtrudeTaper</c>'s
    /// <c>flipInner: false</c>. A face with no holes is the same either way.
    /// </summary>
    public bool ReverseHoleTaper { get; init; }

    /// <summary>Remove extraneous internal structure.</summary>
    public bool Clean { get; init; } = true;
}

/// <summary>How <see cref="Operations.Sweep{T}(IEnumerable{T}, IShape1D, ModelSweepOptions?)"/> sweeps.</summary>
public sealed record ModelSweepOptions
{
    /// <summary>The defaults: each section swept on its own, the minimal-twist frame, corners refused, cleaned.</summary>
    public static ModelSweepOptions Default { get; } = new();

    /// <summary>
    /// Sweep one solid through all the sections, each hole through its partners in every section: the holes must match, or
    /// the sweep is refused (<see cref="ModelingDiagnostics.SweepHolesDiffer"/>,
    /// <see cref="ModelingDiagnostics.SweepHolesAmbiguous"/>). The sweep covers the whole path, so sections placed short of
    /// its ends are run on past, with <see cref="ModelingDiagnostics.SweepRunsOn"/>; and it runs smoothly through the
    /// sections, so it may swell or narrow between them, with <see cref="ModelingDiagnostics.SweepOvershoot"/> past 5%. Round a closed
    /// path it isn't smooth across the path's start (<see cref="ModelingDiagnostics.SweepCreases"/>).
    /// </summary>
    public bool Multisection { get; init; }

    /// <summary>How the sections turn along the path: <see cref="ModelSweepFrame.MinimalTwist"/> by default.</summary>
    /// <exception cref="ArgumentNullException">Set to null.</exception>
    public ModelSweepFrame Frame { get; init => field = value ?? throw new LayerArgumentNullException(nameof(value)); } = ModelSweepFrame.MinimalTwist;

    /// <summary>What to do at a corner of the path: <see cref="SweepCorners.Refuse"/> by default.</summary>
    public SweepCorners Corners { get; init; } = SweepCorners.Refuse;

    /// <summary>
    /// The largest distance, in mm, the swept surfaces' fit may be from the true sweep (the approximation tolerance), as
    /// given, for every size of section; null (the default) for the rule in force (<see cref="ModelingTolerances.Sweep"/>,
    /// decision 3704): 1e-5 of the sections' reach from the path or 1e-7 of the part's size (the path's and sections' box
    /// diagonal), whichever is smaller, never below 1e-6 and the numeric floor, no ceiling (a default over 1e-3 mm warned
    /// of); <see cref="SweepReport.AppliedTolerance"/> states it. Surfaces a sweep makes exactly (planes,
    /// cylinders, cones and tori, from lines and arcs along lines and arcs) aren't fitted. Each swept face's tolerance is
    /// at least the error its fit reached, which may be more than this, saying so with a warning. Tighter costs little:
    /// a tube along a helix is 2.2e-5 from the true surface at 1e-4, 1.1e-6 at 1e-5 and 3e-9 at 1e-8, in about the same time.
    /// Looser than the kernel's own ceiling gives the ceiling's result, not a coarser one: the helix tube at 1e-3 comes out
    /// identical to 1e-4. The path's joins are judged continuous at this tolerance but never finer than 1e-4 (a difference
    /// in the sections' turn, without a unit), so a larger one also widens which turns count as continuous and are swept
    /// round rather than cut as corners: along an open path, at 1e-3 a turn of about 7e-4 rad is swept through, valid and
    /// honest, but coarser than the exact miter the default makes there. A closed path can be refused near such turns
    /// (<c>construction.sweep-folds</c>), as before. A mitered turn just past the join tolerance can't be cut for a section
    /// reaching 0.011 or less, and is refused.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that isn't finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is not { } t || (double.IsFinite(t) && t > 0)
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A sweep's tolerance must be finite and more than zero.");
    }

    /// <summary>Remove extraneous internal structure.</summary>
    public bool Clean { get; init; } = true;
}

/// <summary>How <see cref="Operations.Fillet(IShape, IEnumerable{Edge}, double, ModelFilletOptions?)"/> rounds edges.</summary>
public sealed record ModelFilletOptions : IHoldsNoPlace
{
    /// <summary>The defaults: the kernel's fit tolerance.</summary>
    public static ModelFilletOptions Default { get; } = new();

    /// <summary>
    /// The largest distance, in mm, a round's fit may be from the rolling ball's true surface (the approximation
    /// tolerance, the kernel's <c>FilletTolerances.Approximation3D</c>), as given; null (the default) for the rule in force
    /// (<see cref="ModelingTolerances.Fillet"/>, decision 3704): 1e-5 of the radius or 1e-7 of the part's size (its box's
    /// diagonal), whichever is smaller, at least 1e-7 mm and the numeric floor, so a 100 mm part is fitted to 1e-5 mm as
    /// before and a 10 mm one to 1e-6; with no ceiling, a default over 1e-3 mm warned of. The default applied is stated in
    /// the info <see cref="ModelingDiagnostics.ToleranceApplied"/>. Rounds that are planes, cylinders, cones, spheres or tori are exact and aren't fitted.
    /// Each round's face tolerance is at least the error its fit reached. Tighter costs little down to about 1e-6, below which
    /// a round between curved faces may stop improving and then fail to build (a cylinder-to-cylinder tee's round of 2:
    /// 1.0e-5 from the true surface at 1e-4, 1.5e-6 at 1e-5, 1.1e-6 at 1e-6, and at 1e-7 it fails with
    /// <see cref="ModelingDiagnostics.FilletFailed"/>).
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that isn't finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is not { } t || (double.IsFinite(t) && t > 0)
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A fillet's tolerance must be finite and more than zero.");
    }

    /// <summary>
    /// The round's section: the rolling ball's arc (<see cref="Kerf.Fillets.FilletSection.Circular"/>, the default), or one that leaves each
    /// face with that face's own curvature (<see cref="Kerf.Fillets.FilletSection.Curvature"/>, G2). The radius means the same for both,
    /// the ball whose contacts the round runs between, so it isn't the radius of a curvature-continuous section, which is tightest in
    /// two bands, one near each face (about 0.60 of it between square flat faces), and flatter between them. Where the kernel doesn't build such a round the fillet fails,
    /// saying which edge and why; it is never made circular instead. So it does at a corner that could be collapsed, tighter than the radius, with <see cref="TightCorners"/> set to collapse.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that is neither.</exception>
    public Kerf.Fillets.FilletSection Section
    {
        get;
        init => field = value is Kerf.Fillets.FilletSection.Circular or Kerf.Fillets.FilletSection.Curvature
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A fillet's section is circular or curvature continuous.");
    }

    /// <summary>What to do where the edges run round a convex arc of a planar face, its wall square to it, whose radius is less than the
    /// fillet's, as round a box's top whose upright edges are rounded by less: refuse (the default), saying the most that fits, or collapse
    /// the corner, using the arc up and carrying the rounds beside it on until they meet. Where it can't be built, the refusal says why.
    /// <see cref="Shape3DExtensions.FindMaximumFilletRadius"/> answers for the default. Collapsing is made with the circular <see cref="Section"/>
    /// only: with a curvature-continuous one a corner that could be collapsed is refused, naming both options.</summary>
    public Kerf.Fillets.TightCorners TightCorners { get; init; } = Kerf.Fillets.TightCorners.Refuse;

    // The kernel's options for these, the tolerance the one given or the rule's for this radius on this part (decision 3704),
    // a default stated, but not by a search's tries, which build with the same (decision 4055)
    internal Kerf.Fillets.FilletOptions KernelFor(Shape part, double radius, bool state = true) =>
        Shape3DExtensions.FilletOptionsFor(part, radius, Tolerance, state) with { Section = Section, TightCorners = TightCorners };
}

/// <summary>How <see cref="Operations.Revolve(IShape, Axis3D, Angle?, ModelRevolveOptions?)"/> revolves.</summary>
/// <remarks>A record, so that a revolve's further settings (an extent up to a reference, say) can come without another
/// change to its signature.</remarks>
public sealed record ModelRevolveOptions : IHoldsNoPlace
{
    /// <summary>The defaults: one way from the profile, cleaned.</summary>
    public static ModelRevolveOptions Default { get; } = new();

    /// <summary>
    /// Revolve both ways from the profile, the angle given each way: twice it in all, which mustn't pass a full turn. Up to a target,
    /// both ways up to it. <see cref="SecondAngle"/> gives the second side an angle of its own.
    /// </summary>
    public bool BothDirections { get; init; }

    /// <summary>
    /// How far the revolution also turns the other way from the profile, away from its first side; null (the default) for one side
    /// only. The two sides are one solid, and together mustn't pass a full turn. With a revolution up to a target, the second side is
    /// this angle.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The angle isn't from zero to a full turn.</exception>
    public Angle? SecondAngle
    {
        get;
        init => field = value is not { } second || second.Degrees is >= 0 and <= 360 ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "The second side's angle must be from zero to a full turn: it already turns the other way.");
    }

    /// <summary>Remove extraneous internal structure.</summary>
    public bool Clean { get; init; } = true;
}

/// <summary>How a hole ends: <see cref="Operations.CutHole"/>, <see cref="Operations.CutCounterBoreHole"/> and
/// <see cref="Operations.CutCounterSinkHole"/>.</summary>
public sealed record ModelHoleOptions
{
    /// <summary>The defaults: a flat floor, and the head where the hole starts.</summary>
    public static ModelHoleOptions Default { get; } = new();

    /// <summary>
    /// The included angle of the point a drill leaves at the bottom of a blind hole, 118° (<see cref="UsualDrillPoint"/>) for most drills
    /// and 135° for hard metals; null (the default) for a flat floor. The hole's depth is to the end of its full width, as drawings give it, and the point goes
    /// on beyond it by the radius over the tangent of half the angle: 0.6 of the radius at 118°.
    /// </summary>
    public Angle? DrillPoint { get; init; }

    /// <summary>
    /// Put the counterbore or countersink on the far side, where the hole's axis last leaves the part, instead of where it starts. For
    /// holes right through the part.
    /// </summary>
    public bool FarSide { get; init; }

    /// <summary>The point of most drills: 118°.</summary>
    public static Angle UsualDrillPoint => Angle.FromDegrees(118);
}

/// <summary>How <see cref="Operations.Rib"/> and <see cref="Operations.Web"/> fill.</summary>
public sealed record ModelRibOptions : IHoldsNoPlace
{
    /// <summary>The defaults: one way from the line, to the part's faces, ending where the line does.</summary>
    public static ModelRibOptions Default { get; } = new();

    /// <summary>Fill both ways from the line, each to the part's faces: a wall between two others, its line drawn between them. Both must
    /// meet the part.</summary>
    public bool BothDirections { get; init; }

    /// <summary>
    /// The farthest the rib fills from its line, ending flat there where the part hasn't stopped it; null (the default) to fill to the part's
    /// faces. The rib must still join the part.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The depth isn't finite and more than zero.</exception>
    public double? Depth
    {
        get;
        init => field = value is not { } depth || double.IsFinite(depth) && depth > 0 ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A rib's depth must be finite and more than zero.");
    }

    /// <summary>
    /// Run the line's ends on, straight, to the part's next faces, for a line that stops short of them or ends on a curved or slanting one. An
    /// end that meets nothing is refused, and so is one that meets something narrower than the rib, which would run on past it.
    /// </summary>
    public bool ExtendEnds { get; init; }
}

/// <summary>How <see cref="Operations.Offset{T}(IEnumerable{T}, double, ModelOffsetOptions?)"/> offsets.</summary>
public sealed record ModelOffsetOptions : IHoldsPlaces
{
    object IHoldsPlaces.Moved(Placement by) =>
        Openings.IsDefaultOrEmpty ? this : this with { Openings = [.. Openings.Select(f => Relocation.Of(f, by))] };

    /// <summary>The defaults: arcs at the corners, both sides of an edge, closed, nothing left open.</summary>
    public static ModelOffsetOptions Default { get; } = new();

    /// <summary>Faces of the solids to leave open (a hollow box with no lid).</summary>
    public ImmutableArray<Face> Openings { get; init; } = [];

    /// <summary>The transition at corners.</summary>
    public JoinKind Join { get; init; } = JoinKind.Arc;

    /// <summary>For edges, which side to offset to.</summary>
    public Side Side { get; init; } = Side.Both;

    /// <summary>For edges offset to one side, close the offset back to the edges.</summary>
    public bool Closed { get; init; } = true;

    /// <summary>Remove edges of the offset wires shorter than this, which an offset can degenerate into.</summary>
    public double? MinEdgeLength { get; init; }

    /// <summary>
    /// For solids offset or hollowed, the coincidence tolerance, mm, used as given: what the offset counts as the same
    /// where its faces meet, the tolerance its edges are made to, the fit of the arc join's rolling faces where tighter than
    /// 1e-4, and how far a shell's faces may stand off the thickness before its check refuses it (decision 3710). Null, the
    /// default, for the rule in force
    /// (<see cref="ModelingTolerances.Offset"/>, decision 3704): 1e-5 of the thickness or 1e-7 of the part's size (its box's
    /// diagonal), whichever is smaller, at least 1e-6 mm and the numeric floor (OCCT's 1e-4 before 0.13); a default over
    /// 1e-3 mm is warned of, and the default applied stated in the info <see cref="ModelingDiagnostics.ToleranceApplied"/>.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that isn't finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is not { } t || (double.IsFinite(t) && t > 0)
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "An offset's tolerance must be finite and more than zero.");
    }
}

/// <summary>How <see cref="Operations.Thicken(IShape, double, ModelThickenOptions?)"/> thickens.</summary>
public sealed record ModelThickenOptions
{
    /// <summary>The defaults: along each face's normal, one way, cleaned.</summary>
    public static ModelThickenOptions Default { get; } = new();

    /// <summary>
    /// Which way is up: faces whose normals point the other way (by more than 90°) are flipped, so that faces with
    /// different normals all go the same way.
    /// </summary>
    public Vector3D? NormalOverride { get; init; }

    /// <summary>Thicken both ways from the faces.</summary>
    public bool BothDirections { get; init; }

    /// <summary>Remove extraneous internal structure.</summary>
    public bool Clean { get; init; } = true;

    /// <summary>
    /// The coincidence tolerance, mm, used as given: what the thickening counts as the same where its faces meet, and the
    /// tolerance its edges are made to. Null, the default, for the rule in force (<see cref="ModelingTolerances.Offset"/>,
    /// decision 3704): 1e-5 of the thickness or 1e-7 of the faces' size, whichever is smaller, at least 1e-6 mm and the
    /// numeric floor (1e-5 before 0.13); the default applied is stated in the info
    /// <see cref="ModelingDiagnostics.ToleranceApplied"/>, and warned of over 1e-3 mm.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Set to a value that isn't finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is not { } t || (double.IsFinite(t) && t > 0)
            ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A thickening's tolerance must be finite and more than zero.");
    }
}
