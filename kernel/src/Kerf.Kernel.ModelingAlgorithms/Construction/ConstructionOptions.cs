// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>A sphere's angles, for a part of one (OCCT's <c>BRepPrimAPI_MakeSphere</c>), in radians.</summary>
public sealed record SphereOptions
{
    /// <summary>The whole sphere.</summary>
    public static SphereOptions Default { get; } = new();

    /// <summary>The lowest latitude, from -π/2.</summary>
    public Angle MinLatitude { get; init; } = Angle.FromRadians(-Math.PI / 2);

    /// <summary>The highest latitude, up to π/2.</summary>
    public Angle MaxLatitude { get; init; } = Angle.FromRadians(Math.PI / 2);

    /// <summary>The sweep about the axis, up to 2π.</summary>
    public Angle SweepAngle { get; init; } = Angle.FromRadians(2 * Math.PI);
}

/// <summary>A torus's angles, for a part of one, in radians.</summary>
public sealed record TorusOptions
{
    /// <summary>The whole torus.</summary>
    public static TorusOptions Default { get; } = new();

    /// <summary>
    /// Where the minor circle starts, about its centre from the side away from the axis. Part of a minor circle makes a
    /// slice of the tube: the section is that arc closed by a straight line across its ends. (OCCT's
    /// <c>BRepPrimAPI_MakeTorus</c> makes the solid under the arc instead, closed by flat discs to the axis.)
    /// </summary>
    public Angle MinorStartAngle { get; init; }

    /// <summary>Where the minor circle ends, up to <see cref="MinorStartAngle"/> + 2π.</summary>
    public Angle MinorEndAngle { get; init; } = Angle.FromRadians(2 * Math.PI);

    /// <summary>The sweep about the axis, up to 2π.</summary>
    public Angle MajorAngle { get; init; } = Angle.FromRadians(2 * Math.PI);
}

/// <summary>A wedge's top face (OCCT's <c>BRepPrimAPI_MakeWedge</c>): either its X length (<see cref="TopLengthX"/>), or its
/// extent in X and Z (<see cref="TopMinimum"/>, <see cref="TopMaximum"/>), at Y = dy.</summary>
public sealed record WedgeOptions
{
    /// <summary>The top face's length in X, from 0 (a prism with a triangular end) to dx (a box).</summary>
    public double? TopLengthX { get; init; }

    /// <summary>The top face's (X, Z) minimum corner, with <see cref="TopMaximum"/>.</summary>
    public (double X, double Z)? TopMinimum { get; init; }

    /// <summary>The top face's (X, Z) maximum corner, with <see cref="TopMinimum"/>.</summary>
    public (double X, double Z)? TopMaximum { get; init; }
}

/// <summary>How <see cref="Sweeps.Extrude"/> extrudes (OCCT's <c>BRepPrimAPI_MakePrism</c>).</summary>
public sealed record ExtrudeOptions
{
    /// <summary>Check the profile, the only way an extrusion comes out invalid, and if it isn't valid, the result; fail with <c>kerf.invalid-result</c>, carrying it, if that isn't valid either: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults.</summary>
    public static ExtrudeOptions Default { get; } = new();

    /// <summary>Simplify the swept surfaces to planes, cylinders… where they are (OCCT's <c>Canonize</c>).</summary>
    public bool UseAnalyticSurfaces { get; init; } = true;
}

/// <summary>How a sweep keeps its profile's orientation along the spine (OCCT's <c>BRepOffsetAPI_MakePipeShell.SetMode</c>).</summary>
public enum SweepFrame
{
    /// <summary>The corrected Frenet frame, which doesn't twist where the curvature vanishes (OCCT's default).</summary>
    CorrectedFrenet,

    /// <summary>The Frenet frame.</summary>
    Frenet,

    /// <summary>The discrete frame, for spines with sharp turns.</summary>
    Discrete,

    /// <summary>A fixed frame (<see cref="SweepOptions.FixedFrame"/>): the profile is translated, not turned.</summary>
    Fixed,

    /// <summary>A constant binormal (<see cref="SweepOptions.Binormal"/>), as for a helix.</summary>
    Binormal,

    /// <summary>The normal follows an auxiliary spine (<see cref="SweepOptions.AuxiliaryPath"/>).</summary>
    Auxiliary,

    /// <summary>
    /// Kerf (decision 3381): the rotation-minimizing frame, which doesn't turn about the spine's tangent (the corrected
    /// Frenet frame only approximates it, turning 10% too far on a helix). Round a closed spine the turn it comes back with
    /// is spread evenly along the spine's length, so that the section meets itself (decision 3382).
    /// </summary>
    MinimalTwist,
}

/// <summary>How <see cref="Sweeps.Sweep(Shape, Wire, SweepOptions?, IProgress{double}?, CancellationToken)"/> sweeps.</summary>
public sealed record SweepOptions
{
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid (a sweep that folds over itself): true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: a solid where the profiles are closed, the minimal-twist frame, right corners.</summary>
    public static SweepOptions Default { get; } = new();

    /// <summary>Close the result into a solid when the profiles are closed (ignored for open profiles).</summary>
    public bool MakeSolid { get; init; } = true;

    /// <summary>
    /// How the corners of a spine that isn't tangent-continuous are treated: <see cref="TransitionMode.RightCorner"/> by
    /// default (Kerf, decision 3385; OCCT's default is <see cref="TransitionMode.Transformed"/>). Transformed turns the
    /// section round a corner, so the solid's volume there is wrong (a disc round a 90° corner came out 50% short there), and
    /// a sweep that meets a corner with it carries the warning <see cref="ConstructionDiagnostics.SweepTransformedCorner"/>.
    /// </summary>
    public TransitionMode Transition { get; init; } = TransitionMode.RightCorner;

    /// <summary>
    /// How the profile's orientation follows the spine: <see cref="SweepFrame.MinimalTwist"/> by default (Kerf, decision
    /// 3381; OCCT's default is <see cref="SweepFrame.CorrectedFrenet"/>, which turns the section where the spine's curvature
    /// changes direction).
    /// </summary>
    public SweepFrame Frame { get; init; } = SweepFrame.MinimalTwist;

    /// <summary>
    /// If a sweep with the corrected Frenet frame fails, try the Frenet frame and then the discrete one, and take the first
    /// valid result, with a warning saying which (<see cref="ConstructionDiagnostics.SweptWithFrenet"/>, <see cref="ConstructionDiagnostics.SweptWithDiscrete"/>).
    /// Otherwise, or if none works, the first failure is the result. The other frames are left as they are.
    /// </summary>
    public bool TryOtherFrames { get; init; } = true;

    /// <summary>The binormal, for <see cref="SweepFrame.Binormal"/>.</summary>
    public Direction3D? Binormal { get; init; }

    /// <summary>The frame, for <see cref="SweepFrame.Fixed"/>.</summary>
    public Frame3D? FixedFrame { get; init; }

    /// <summary>The auxiliary spine, for <see cref="SweepFrame.Auxiliary"/>.</summary>
    public Wire? AuxiliaryPath { get; init; }

    /// <summary>For <see cref="SweepFrame.Auxiliary"/>: the auxiliary spine's points matched to the spine's by the fraction
    /// of their lengths (OCCT's <c>CurvilinearEquivalence</c>) rather than by the planes normal to the spine.</summary>
    public bool MatchAuxiliaryPathByLength { get; init; }

    /// <summary>Translate each profile to touch the spine.</summary>
    public bool MoveProfileToPath { get; init; }

    /// <summary>Rotate each profile to be orthogonal to the spine's tangent.</summary>
    public bool TurnProfileNormalToPath { get; init; }

    /// <summary>
    /// The 3D tolerance of the approximation: how far the swept surfaces may be from the true sweep; 1e-5 by default (Kerf,
    /// decision 93201 (placeholder); OCCT's is 1e-4). Each swept face's tolerance is at least the error its fit reached
    /// (decision 93202 (placeholder)).
    /// </summary>
    public double Tolerance { get; init; } = 1e-5;

    /// <summary>
    /// Kerf (decision 3385): the smallest turn of the spine treated as a corner by <see cref="Transition"/>, which is also
    /// the angular tolerance of the sweep. Null for OCCT's 1e-2 radians (0.57°), below which a turn is made continuous by
    /// tilting the section, whatever the transition.
    /// </summary>
    public Angle? CornerAngle { get; init; }

    /// <summary>
    /// Kerf (decision 83201): whether whole circles among several sections are turned about their own axes, so that each
    /// pairs with the next without a twist that would thin the sweep between them. True turns them, false pairs them as they
    /// are given, and null, the default, turns them and falls back to them as given where the sweep then fails. Paired as
    /// given, circles whose seams stand turned to each other swell or thin between them, by several per cent at worst, and
    /// nothing says so here: <see cref="SweepThrough.Spans"/>, measured with false, says by how much.
    /// </summary>
    public bool? TurnCircles { get; init; }
}

/// <summary>
/// Kerf (decisions 3381, 3382): the frames a sweep places its sections in (<see cref="Sweeps.PathFrames"/>): for each
/// edge of the spine in order, its frames evenly over its parameter range; the turn a minimal-twist frame came back with
/// round a closed spine, spread along it, in radians (null for an open spine or another frame); and the spine's length.
/// </summary>
/// <param name="Edges">For each edge of the spine, in order, its frames.</param>
/// <param name="ClosingTwist">The closing turn spread along a closed spine, in radians, in (−π, π].</param>
/// <param name="Length">The spine's length.</param>
public sealed record SweepPathFrames(ImmutableArray<ImmutableArray<CurveFrame>> Edges, Angle? ClosingTwist, double Length);

/// <summary>Kerf (decision 3384): what a sweep will meet, from <see cref="Sweeps.Measure"/>.</summary>
/// <param name="Reach">The sections' furthest point from the spine.</param>
/// <param name="Tightest">The tightest bend: the first found at or past a ratio of 1, or else the largest ratio met.</param>
/// <param name="Joins">Each join of the spine's edges, in order (and the closing one of a closed spine).</param>
/// <param name="EdgeLengths">Each edge's length along the spine.</param>
/// <param name="LargestTwist">The largest angle between the frames used and the rotation-minimizing frame carried from the
/// first, unwrapped as it accumulates, so it may be more than a turn.</param>
/// <param name="ClosingTwist">For a minimal-twist frame round a closed spine, the closing turn spread along it, in radians.</param>
public sealed record SweepMeasure(double Reach, SweepBend Tightest, ImmutableArray<SweepJoin> Joins, ImmutableArray<double> EdgeLengths,
                                  Angle LargestTwist, Angle? ClosingTwist)
{
    /// <summary>
    /// The largest angle between the section's normal, carried by the frames from a section square to the path where it
    /// starts, and the path's tangent: 0 in the minimal-twist frame; under <see cref="SweepFrame.Binormal"/> the tilt a
    /// section keeps where the path's slope against the binormal changes. Sampled, 64 to an edge.
    /// </summary>
    public Angle LargestTilt { get; init; }

    /// <summary>Where <see cref="LargestTilt"/> is, on the spine.</summary>
    public Point3D TiltPoint { get; init; }

    /// <summary>
    /// For <see cref="SweepFrame.Binormal"/>, a lower bound on the angle between the spine's tangent and the binormal, shown
    /// from evaluations and the curvature's bound between them, refined where that bound is loose; 0 where the tangent
    /// couldn't be shown to stay off the binormal (a bound, not the least angle itself); null for other frames.
    /// </summary>
    public Angle? UpClearance { get; init; }

    /// <summary>
    /// Kerf (decision 83202): what the sweep does between its sections and past the first and the last; null for one
    /// section, or where the sections can't be laid along the spine (two at one place).
    /// </summary>
    public SweepThrough? Through { get; init; }

    /// <summary>
    /// Kerf (decision 83204): for <see cref="SweepFrame.Auxiliary"/> matched by length, the sharpest place where the
    /// auxiliary spine passes so near the spine that the sections turn over: by 90° or more within
    /// <see cref="Reach"/>, the auxiliary spine there nearer than half its furthest; null for none.
    /// </summary>
    public SweepRailPass? RailPass { get; init; }
}

/// <summary>
/// Kerf (decisions 83202, 83203): what a sweep through several sections does between them and past them, measured on the
/// surface through the sections it carries, before it is built.
/// </summary>
/// <param name="Before">How far along the spine the sweep runs before its first section, from the spine's start; 0 round a
/// closed spine.</param>
/// <param name="After">How far it runs past its last section, to the spine's end; 0 round a closed spine.</param>
/// <param name="Spans">Each two neighboring sections, in order along the spine; empty for open sections, which enclose
/// nothing to measure.</param>
/// <param name="LargestLean">The furthest the outline between two sections leans off square to the spine, past the more
/// tilted of the two as they were given: 0 in the minimal-twist frame.</param>
/// <param name="LeanPoint">Where <paramref name="LargestLean"/> is, on the spine.</param>
public sealed record SweepThrough(double Before, double After, ImmutableArray<SweepSpan> Spans, Angle LargestLean, Point3D LeanPoint)
{
    /// <summary>
    /// Kerf (decision 83206): round a closed spine, the crease the sweep makes where the spine closes: the surface through the
    /// sections is smooth from the spine's start round to its end, not across the two. Null on an open spine.
    /// </summary>
    public SweepCrease? Crease { get; init; }

    /// <summary>What the sweep carries along its spine; null for open sections.</summary>
    internal SweepCarried? Carried { get; init; }

    /// <summary>
    /// Kerf (decision 83205): the wall between this sweep and <paramref name="other"/>, along the same spine in the same
    /// frame through as many sections: an outline and a hole in it, or two holes. A failure,
    /// <see cref="ConstructionDiagnostics.SweepFailed"/>, where the two can't be compared: open sections, sections that stand
    /// at other places, or that don't lie in one plane of the frame.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="other"/> is null.</exception>
    public Result<SweepWalls> WallsTo(SweepThrough other)
    {
        KernelArgumentNullException.ThrowIfNull(other);
        return SweepWallBetween.Between(Carried, other.Carried);
    }
}

/// <summary>
/// The wall between two sweeps along one spine, from <see cref="SweepThrough.WallsTo"/>: the thinnest found, which the wall
/// comes down to, and the thickness proved, which it keeps everywhere. Both are measured in the frame's plane at each place
/// along the spine, on the surfaces the sweeps carry: not square to the walls where they slope along the spine, and without
/// the error of the swept surfaces' fit, which can bring two walls nearer by as much as it reaches on each.
/// </summary>
/// <param name="Least">The thinnest it is anywhere along the spine, past the first and last sections too; less than 0, by how
/// far one goes through the other, where they cross, and 0 where they only touch, to 1e-7 of their reach. Within half a per cent, or 4% where it
/// is as thin at a section; only the thinnest seen where the search gave up, which <paramref name="Proved"/> far under it says.</param>
/// <param name="Proved">What the wall is proved to be at least, everywhere: 0 or less, down to minus infinity, where it isn't
/// proved to keep the two apart.</param>
/// <param name="Abscissa">Where <paramref name="Least"/> is, along the spine.</param>
/// <param name="Point">The spine's point there.</param>
/// <param name="Spans">The wall between each two neighboring sections, in order along the spine.</param>
public sealed record SweepWalls(double Least, double Proved, double Abscissa, Point3D Point, ImmutableArray<SweepWall> Spans);

/// <summary>The wall between two sweeps between two neighboring sections.</summary>
/// <param name="First">The section the span starts at, from 0, as given; -1 for one made where a closed spine closes.</param>
/// <param name="Second">The section it ends at.</param>
/// <param name="Share">The share by which the wall is thinner between them than at the thinner of the two.</param>
/// <param name="Size">The wall at its thinnest, as <see cref="SweepWalls.Least"/>.</param>
/// <param name="FirstSize">The wall at the first section.</param>
/// <param name="SecondSize">The wall at the second.</param>
/// <param name="Abscissa">Where it is thinnest, along the spine.</param>
/// <param name="Point">The spine's point there.</param>
public sealed record SweepWall(int First, int Second, double Share, double Size, double FirstSize, double SecondSize, double Abscissa, Point3D Point);

/// <summary>The crease of a sweep where its closed spine starts and ends.</summary>
/// <param name="Bend">The largest angle between the sweep's two directions along the spine, over the outline there, sampled
/// as its widths are; the spine's own corner there, if it has one, not counted.</param>
/// <param name="Point">Where it is, on the sweep.</param>
public sealed record SweepCrease(Angle Bend, Point3D Point);

/// <summary>A sweep between two neighboring sections. Sampled between every two knots, each peak refined: measured, not
/// proved.</summary>
/// <param name="First">The section the span starts at, from 0, as given; -1 for one made where a closed spine closes.</param>
/// <param name="Second">The section it ends at.</param>
/// <param name="Swell">The furthest the sweep swells past the larger of the two.</param>
/// <param name="Pinch">The furthest it narrows below the smaller of the two.</param>
/// <param name="Turn">How far the second section is turned against the first in the frame that carries them, paired as the
/// sweep pairs them: a straight blend between two alike turned by θ narrows by 1 − cos(θ/2).</param>
public sealed record SweepSpan(int First, int Second, SweepStray Swell, SweepStray Pinch, Angle Turn);

/// <summary>How far a sweep strays between two sections.</summary>
/// <param name="Share">The share by which it passes the larger section's size, or falls short of the smaller's: 0 for a
/// sweep that keeps between them; for an area, of the side of a square as large.</param>
/// <param name="Measure">The size that strays the most.</param>
/// <param name="Size">That size where the sweep strays the most, across the spine.</param>
/// <param name="FirstSize">That size of the first section.</param>
/// <param name="SecondSize">That size of the second.</param>
/// <param name="Abscissa">The distance along the spine.</param>
/// <param name="Point">The spine's point.</param>
public sealed record SweepStray(double Share, SweepSize Measure, double Size, double FirstSize, double SecondSize, double Abscissa, Point3D Point);

/// <summary>A size of a section, as <see cref="SweepStray"/> measures it.</summary>
public enum SweepSize
{
    /// <summary>The area enclosed.</summary>
    Area,

    /// <summary>The width: the greatest for a swell, the least for a pinch.</summary>
    Width,
}

/// <summary>A place where a sweep's auxiliary spine passes so near its spine that the sections turn over.</summary>
/// <param name="Turn">How far the sections turn there, against the least turning the spine's bends make.</param>
/// <param name="Within">The length of the spine they turn that far in.</param>
/// <param name="Distance">The auxiliary spine's distance from the spine at its nearest there.</param>
/// <param name="Abscissa">The distance along the spine.</param>
/// <param name="Point">The spine's point.</param>
public sealed record SweepRailPass(Angle Turn, double Within, double Distance, double Abscissa, Point3D Point);

/// <summary>A bend of a sweep's spine against its sections' reach.</summary>
/// <param name="Ratio">κ times <paramref name="Extent"/>: 1 or more folds the sweep back through itself, unless the bend
/// <see cref="Touches"/>.</param>
/// <param name="Radius">The spine's radius of curvature there.</param>
/// <param name="Extent">The sections' reach towards the centre of curvature.</param>
/// <param name="Edge">The spine's edge, from 0.</param>
/// <param name="Abscissa">The distance along the spine.</param>
/// <param name="Point">The spine's point.</param>
/// <param name="Proven">False where the ratio is a bound that couldn't be brought below 1 nor shown reached.</param>
public sealed record SweepBend(double Ratio, double Radius, double Extent, int Edge, double Abscissa, Point3D Point, bool Proven)
{
    /// <summary>
    /// Kerf (decision 92701): the sections reach the centre of a bend to within <c>Precision.Confusion</c>, either side of
    /// it, and are proved not to pass it by more (<see cref="Ratio"/> then 1): the sweep pinches to a point or a line on the
    /// bend's axis, as a horn torus does, and is a valid solid, where past the centre it would fold.
    /// </summary>
    public bool Touches { get; init; }
}

/// <summary>A join of a sweep's spine.</summary>
/// <param name="Index">The edge the join ends, from 0.</param>
/// <param name="Point">Where.</param>
/// <param name="Turn">The angle the tangent turns by, in radians.</param>
/// <param name="ReachBefore">The sections' reach towards the inside of the turn, in the frame before it.</param>
/// <param name="ReachAfter">The same in the frame after it.</param>
public sealed record SweepJoin(int Index, Point3D Point, Angle Turn, double ReachBefore, double ReachAfter);

/// <summary>How <see cref="Sweeps.Loft"/> passes surfaces through its sections (OCCT's <c>BRepOffsetAPI_ThruSections</c>).</summary>
public sealed record LoftOptions
{
    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid: true by default.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>The defaults: a smooth solid.</summary>
    public static LoftOptions Default { get; } = new();

    /// <summary>Close the result into a solid (the first and last sections closed wires, or vertices).</summary>
    public bool MakeSolid { get; init; } = true;

    /// <summary>Ruled surfaces between consecutive sections, rather than one smooth surface through them all.</summary>
    public bool Ruled { get; init; }

    /// <summary>The tolerance of the approximation.</summary>
    public double Tolerance { get; init; } = 1e-6;

    /// <summary>Check the sections' orientation and starting points, and match them.</summary>
    public bool CheckCompatibility { get; init; } = true;

    /// <summary>The continuity of the smooth surface.</summary>
    public Continuity Continuity { get; init; } = Continuity.C2;

    /// <summary>The highest degree of the smooth surface.</summary>
    public int MaxDegree { get; init; } = 8;

    /// <summary>How the sections are given parameters.</summary>
    public ParametrizationKind Parametrization { get; init; } = ParametrizationKind.ChordLength;

    /// <summary>Smooth the approximation (OCCT's <c>SetSmoothing</c>).</summary>
    public bool Smoothing { get; init; }
}

/// <summary>How <see cref="Sweeps.Helix(in Frame3D, double, double, double, HelixOptions?)"/> builds a helix (OCCT's
/// <c>HelixBRep_BuilderHelix</c>; its defaults).</summary>
public sealed record HelixOptions
{
    /// <summary>The defaults: a cylindrical helix.</summary>
    public static HelixOptions Default { get; } = new();

    /// <summary>The radius at the top, for a conical helix; null for the start radius (a cylindrical one).</summary>
    public double? EndRadius { get; init; }

    /// <summary>
    /// The 3D tolerance of the approximation: how far the helix's B-splines may be from the true helix; 1e-5 by default
    /// (Kerf, decision 93201 (placeholder); OCCT's is 1e-4). Each edge's tolerance is the error the fit reached, as OCCT
    /// gives it.
    /// </summary>
    public double Tolerance { get; init; } = 1e-5;

    /// <summary>The highest degree of the approximating B-splines.</summary>
    public int MaxDegree { get; init; } = 8;

    /// <summary>The continuity of the approximation, and between its edges.</summary>
    public Continuity Continuity { get; init; } = Continuity.C1;
}
