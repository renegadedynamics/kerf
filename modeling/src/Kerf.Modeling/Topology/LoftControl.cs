using System.Collections.Immutable;

namespace Kerf.Modeling;

/// <summary>
/// A point on one of a controlled loft's sections (<see cref="Operations.ControlledLoft"/>): one of its vertices, or the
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

/// <summary>How a controlled loft leaves its first section, or arrives at its last.</summary>
public abstract record LoftEnd
{
    private LoftEnd()
    {
    }

    /// <summary>No condition: the loft takes its own way from the sections alone.</summary>
    public sealed record Free : LoftEnd;

    /// <summary>
    /// Square to the section's plane, the section planar (one that isn't fails with
    /// <see cref="ModelingDiagnostics.NotPlanar"/>). <see cref="Weight"/> scales how far the loft carries on square before
    /// it turns: 1 is the loft's mean speed between its sections, 0.5 half as far, 2 twice.
    /// </summary>
    public sealed record Normal : LoftEnd
    {
        /// <summary>A condition square to the section, with <paramref name="weight"/>.</summary>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public Normal(double weight = 1) => Weight = weight;

        /// <summary>How far the loft carries on square: 1 is its mean speed.</summary>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public double Weight
        {
            get;
            init => field = Weights.Checked(value);
        }
    }

    /// <summary>
    /// Tangent (G1) to <see cref="Faces"/>, which the section's edges bound: the loft carries each face's surface on across
    /// the section, square to its edge, as a handle meets the boss it grows from. Each point of the section takes the
    /// nearest of the faces, which must hold it (one further off than a millionth of the section's size fails with
    /// <see cref="ModelingDiagnostics.LoftFaceOffSection"/>). At a corner of the section the loft runs along the line both
    /// faces' tangent planes share there, so it is tangent to both. <see cref="Weight"/> is as <see cref="Normal.Weight"/>.
    /// </summary>
    public sealed record Tangent : LoftEnd
    {
        /// <summary>A condition tangent to <paramref name="faces"/>, with <paramref name="weight"/>.</summary>
        /// <exception cref="ArgumentException">No faces are given, or one is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">The weight isn't positive and finite.</exception>
        public Tangent(IEnumerable<Face> faces, double weight = 1)
        {
            ArgumentNullException.ThrowIfNull(faces);
            Faces = [.. faces];
            Weight = weight;
        }

        /// <summary>The faces the loft carries on from.</summary>
        /// <exception cref="ArgumentException">No faces are given, or one is null.</exception>
        public ImmutableArray<Face> Faces
        {
            get;
            init => field = value.IsDefaultOrEmpty || value.Any(f => f.IsDefault)
                ? throw new ArgumentException("A tangent condition needs one face or more, none of them null.", nameof(value))
                : value;
        }

        /// <summary>How far the loft carries on along the faces: 1 is its mean speed.</summary>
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
            : throw new ArgumentOutOfRangeException(nameof(value), value, "A loft's end weight must be positive and finite.");
    }
}

/// <summary>How a controlled loft pairs the points of one section with the next's between the points it joins.</summary>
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
    /// B-spline), some are reparametrized: the same curves, of a higher degree (9 or 12 across a conic) and with more
    /// knots. That costs: roughly 4 to 36 times the time and memory of the same loft by <see cref="ArcLength"/>, and later
    /// Booleans on the result up to 75 times as long. Where it can't be done (a composed degree past 25, a curve approximated, or the loft
    /// so made refused, most often as not shown free of folds), the faces are as by <see cref="ArcLength"/>, and past 1e-5
    /// the loft warns with <see cref="ModelingDiagnostics.LoftPairingApproximate"/>, its value <c>fell-back</c> 1 where the
    /// loft so made was refused.
    /// </summary>
    ArcLengthThroughout,
}

/// <summary>
/// What a controlled loft did (<see cref="Operations.ControlledLoft"/>): the seams and connectors it joined, chosen or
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
    public sealed record Connector(int Section, Point3D From, Point3D To, bool IsSeam, bool IsChosen);

    /// <summary>How the loft leaves its first section or arrives at its last; the angles are held in degrees.</summary>
    /// <param name="Requested">The condition asked.</param>
    /// <param name="AngleFromNormal">The largest angle between the loft's surface and the section's normal along the section:
    /// 0 where it meets the section square; null for a section that isn't planar (NaN before 0.11).</param>
    /// <param name="AngleFromRequested">The largest angle from what was asked: for <see cref="LoftEnd.Normal"/> the same as
    /// <paramref name="AngleFromNormal"/>, for <see cref="LoftEnd.Tangent"/> between the loft's surface and the faces'; null for
    /// <see cref="LoftEnd.Free"/>.</param>
    public sealed record EndReport(LoftEnd Requested, Angle? AngleFromNormal, Angle? AngleFromRequested);

    /// <summary>The pairing used.</summary>
    public required LoftPairing Pairing { get; init; }

    /// <summary>Each section's seam, where its first face starts.</summary>
    public required ImmutableArray<Point3D> Seams { get; init; }

    /// <summary>Every line joined between consecutive sections, seams first, each pair of sections in turn.</summary>
    public required ImmutableArray<Connector> Connectors { get; init; }

    /// <summary>
    /// For each pair of consecutive sections (the last and the first too, for a closed loft), the mean angle that the
    /// loft turns about its way between them, each point of one taken to its partner, about their centers; positive
    /// anticlockwise looking along the loft; held in degrees.
    /// </summary>
    public required ImmutableArray<Angle> Twists { get; init; }

    /// <summary>
    /// The largest share of a face's width by which the pairing within it strays from <see cref="Pairing"/>'s equal
    /// fractions: at a ruling across a face, the difference between two consecutive sections' fractions of their parts
    /// there. 0 for lines, under 1e-5 for circular arcs, more for ellipses and B-splines by arc length (two 12 × 4
    /// ellipses a quarter turn apart: 0.287). Past 1e-3 the loft warns, with
    /// <see cref="ModelingDiagnostics.LoftPairingApproximate"/>. By <see cref="LoftPairing.ArcLengthThroughout"/>, under
    /// 1e-5 where the curves can be reparametrized (the two ellipses: 2.4e-6), and the loft warns past 1e-5.
    /// </summary>
    public required double PairingDeviation { get; init; }

    /// <summary>How the loft leaves its first section; null for a closed loft.</summary>
    public required EndReport? Start { get; init; }

    /// <summary>How the loft arrives at its last section; null for a closed loft.</summary>
    public required EndReport? End { get; init; }

    /// <summary>The lateral faces round the loft, one between each pair of neighboring joined points.</summary>
    public required int LateralFaceCount { get; init; }
}

/// <summary>A controlled loft's part and its report (<see cref="Operations.ControlledLoft"/>).</summary>
public sealed record LoftedPart(Part Part, LoftReport Report);
