using Kerf.Construction;
using System.Collections.Immutable;

namespace Kerf.Modeling;

// The options of the operations with more than a few settings, in place of long lists of optional parameters, as the
// kernel's operations take them: XxxOptions? options = null, null meaning XxxOptions.Default. They are nested in
// Operations because the kernel has records of the same names (Kerf.Construction.ExtrudeOptions and others): with
// `using static Kerf.Modeling.Operations;` they are in scope by their short names.
public static partial class Operations
{
    /// <summary>How <see cref="Chamfer(IShape, IEnumerable{Edge}, double, double?, double?, Face?, Kerf.Fillets.ChamferOptions?)"/> chamfers.</summary>
    public sealed record ChamferOptions
    {
        /// <summary>The defaults: a chamfer longer than a convex arc's radius on its face is refused.</summary>
        public static Kerf.Fillets.ChamferOptions Default { get; } = new();

        /// <summary>
        /// What to do at a convex arc whose radius is no more than the length on its face: refuse, or let the corner
        /// collapse to a point (a Kerf addition). Only a chamfer with such an arc is affected.
        /// </summary>
        public Kerf.Fillets.TightCorners TightCorners { get; init; } = Kerf.Fillets.TightCorners.Refuse;

        /// <summary>
        /// How long the kernel's own construction may take where OCCT's chamfer fails or is invalid and the chamfer's faces
        /// are carried on until they meet instead (a Kerf addition): 20 s by default; any positive time up to 49 days, or
        /// <see cref="Timeout.InfiniteTimeSpan"/> for no limit. Past it the chamfer fails, saying the limit. It's wall-clock
        /// time, so a chamfer close to it can build on a quiet machine and fail on a busy one. Zero, a negative time or one
        /// over 49 days is refused.
        /// </summary>
        public TimeSpan Timeout { get; init; } = Kerf.Fillets.ChamferOptions.Default.Timeout;
    }

    /// <summary>How <see cref="Extrude(IShape, double, ModelExtrudeOptions?)"/> extrudes.</summary>
    public sealed record ModelExtrudeOptions
    {
        /// <summary>The defaults: along each face's normal, one way, no taper, cleaned.</summary>
        public static ModelExtrudeOptions Default { get; } = new();

        /// <summary>The direction to extrude in, instead of each face's normal; non-planar faces need it.</summary>
        public Vector3D? Direction { get; init; }

        /// <summary>Extrude both ways from the faces.</summary>
        public bool BothDirections { get; init; }

        /// <summary>
        /// A taper angle in degrees: positive narrows the extrusion away from the face, negative widens it. The sides are
        /// drafted where they are planes, cylinders or cones, which keeps sharp corners sharp, and otherwise ruled exactly,
        /// each edge's side to its own offset (decision 2927), or lofted where they can't be. Only applied when extruding by
        /// an amount. Each section is the face's outline moved in (or out) with sharp corners (or rounded where they open,
        /// with <see cref="TaperCorners"/>), so a taper past where that
        /// changes the outline's shape fails, as does a solid further from the taper than
        /// <see cref="MaxTaperDeviation"/> (<see cref="ModelingDiagnostics.TaperChangesShape"/>,
        /// <see cref="ModelingDiagnostics.TaperInexact"/>).
        /// </summary>
        public double Taper { get; init; }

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
                : throw new ArgumentOutOfRangeException(nameof(value), value, "A deviation limit must be a distance of zero or more.");
        } = DefaultMaxTaperDeviation;

        /// <summary>
        /// The deviation limit a taper is built within unless a caller gives one: 0.05 mm (decision 2934, for the owner's
        /// ruling). Under K3c's lofts it let through Liberation Sans's D at size 10 and 50 (2e-3 and 1.05e-2 off) and a Bézier
        /// arch at 20° (0.02), and refused lofts about half a millimetre off (the letters t, f and P); ruled, each of those is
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

        /// <summary>Remove extraneous internal structure.</summary>
        public bool Clean { get; init; } = true;
    }

    /// <summary>How <see cref="Sweep(IEnumerable{Shape}, Shape, ModelSweepOptions?)"/> sweeps.</summary>
    public sealed record ModelSweepOptions
    {
        /// <summary>The defaults: each section swept on its own, corrected Frenet frames, transformed corners, cleaned.</summary>
        public static ModelSweepOptions Default { get; } = new();

        /// <summary>Sweep one solid through all the sections (their outer wires).</summary>
        public bool Multisection { get; init; }

        /// <summary>Use the path's Frenet frame.</summary>
        public bool IsFrenet { get; init; }

        /// <summary>How a section turns a corner of the path.</summary>
        public TransitionMode Transition { get; init; } = TransitionMode.Transformed;

        /// <summary>A fixed normal for the sections.</summary>
        public Vector3D? Normal { get; init; }

        /// <summary>An edge or wire guiding the rotation of the sections along the path.</summary>
        public IShape1D? Binormal { get; init; }

        /// <summary>Remove extraneous internal structure.</summary>
        public bool Clean { get; init; } = true;
    }

    /// <summary>How <see cref="Offset(IEnumerable{Shape}, double, ModelOffsetOptions?)"/> offsets.</summary>
    public sealed record ModelOffsetOptions
    {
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
    }

    /// <summary>How <see cref="Thicken(IShape, double, ModelThickenOptions?)"/> thickens.</summary>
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
    }
}
