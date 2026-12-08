// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Analysis;
using Kerf.Healing;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;
using Kerf.Engine;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Booleans;

/// <summary>How a Boolean operation runs (docs/api/booleans.md; OCCT's <c>BRepAlgoAPI</c> options).</summary>
public sealed record BooleanOptions
{
    /// <summary>The defaults: exact, no glue, parallel, the result simplified.</summary>
    public static BooleanOptions Default { get; } = new();

    /// <summary>An extra tolerance for the intersections (0: exact; OCCT's <c>SetFuzzyValue</c>).</summary>
    public double FuzzyValue { get; init; }

    /// <summary>Speeds up shapes known to touch only by coinciding faces (OCCT's <c>SetGlue</c>); wrong if they don't.</summary>
    public GlueMode Glue { get; init; } = GlueMode.Off;

    /// <summary>Run the intersections in parallel; the result is the same either way.</summary>
    public bool Parallel { get; init; } = true;

    /// <summary>Check the input solids for being inside out.</summary>
    public bool CheckInverted { get; init; } = true;

    /// <summary>Filter the intersections with oriented bounding boxes.</summary>
    public bool UseObb { get; init; }

    /// <summary>Unify the result's coplanar faces and collinear edges (OCCT's <c>SimplifyResult</c>), its history composed
    /// into the operation's. Not for <c>Split</c>, <c>Partition</c> or <c>Section</c>, whose pieces it would join again.</summary>
    public bool Simplify { get; init; } = true;

    /// <summary>Check the result, and fail with <c>result.invalid</c>, carrying it, if it isn't valid or if its volume breaks a rule
    /// of <see cref="BooleanVolumes"/>: true by default. The validity check costs about 15% of a small Boolean; a caller that checks
    /// a later step can leave it out.</summary>
    public bool CheckResult { get; init; } = true;

    /// <summary>
    /// Integrate the volumes of <see cref="CheckResult"/>'s check, 16 faces or more, on several threads (true), or on one
    /// (false), the result the same either way; null, the default, follows <see cref="Kerf.ParallelVolumes"/>, which is off
    /// unless a scope turns it on. For one large part on a processor otherwise idle, not for parts built side by side
    /// (decision 2092).
    /// </summary>
    public bool? ParallelVolumes { get; init; }

    /// <summary>For <see cref="BooleanOperations.Section"/>: approximate the section curves by B-splines: true by default,
    /// where OCCT's is false, as without it a section can lose most of a curve with no error (#1124; decision 1836).</summary>
    public bool ApproximateSection { get; init; } = true;

    /// <summary>Whether a section's edges get their curves on the faces of both inputs (OCCT's <c>ComputePCurveOn1</c> and
    /// <c>ComputePCurveOn2</c>): true by default.</summary>
    public bool SectionCurvesOnFaces { get; init; } = true;
}

/// <summary>
/// The Boolean operations (docs/api/booleans.md; OCCT's <c>BRepAlgoAPI</c>), as static methods and extension members:
/// <c>BooleanOperations.Cut(block, hole)</c> or <c>block.Cut(hole)</c>. They never change their inputs (OCCT's
/// non-destructive mode, always), and return the result with its history; the engine's alerts become diagnostics,
/// with the sub-shapes they name (<c>boolean.self-interfering-shape</c>…), and its warnings stay on a success.
/// </summary>
public static class BooleanOperations
{
    /// <summary>The operation failed without saying why: <c>boolean.failed</c>.</summary>
    public static DiagnosticCode Failed => OperationDiagnostics.BooleanFailed;

    /// <summary>A warning: the result is empty (a common of disjoint shapes): <c>boolean.empty-result</c>.</summary>
    public static DiagnosticCode EmptyResult { get; } = new("boolean.empty-result");

    /// <summary>A warning: the first attempt was proved wrong, and this result was made with its inputs the other way round: <c>boolean.other-way-round</c>.</summary>
    public static DiagnosticCode BuiltOtherWayRound { get; } = new("boolean.other-way-round");

    /// <summary>A warning: the first attempt was proved wrong, and this result was made with a fuzzy value, which the message
    /// names: <c>boolean.fuzzy-value</c>.</summary>
    public static DiagnosticCode BuiltWithFuzzyValue { get; } = new("boolean.fuzzy-value");

    /// <summary>A warning: the first attempt was proved wrong, and this result was made with each crossing near a vertex given a
    /// vertex of its own, where OCCT grows the one over them: <c>boolean.crossings-apart</c>.</summary>
    public static DiagnosticCode BuiltWithCrossingsApart { get; } = new("boolean.crossings-apart");

    /// <summary>
    /// A warning: the first result's faces had gaps in their boundaries inside a vertex's tolerance that its inputs' hadn't, so
    /// it was made again with its crossings held apart, up to four ways, each checked and measured, which is slow; the message
    /// says how many gaps, and whether one of those ways closed them or the first result stands (decision 7703):
    /// <c>boolean.made-again-closed</c>. A face crossed almost tangentially, as a thin feature grazing a curved face, is the
    /// usual cause.
    /// </summary>
    public static DiagnosticCode MadeAgainClosed { get; } = new("boolean.made-again-closed");

    /// <summary>A warning: the result's edges' tolerance grew far past its inputs' (decision 2955), so its faces meet, and its volume
    /// and area are sure, only to within that tolerance; the message names both: <c>boolean.tolerance-grown</c>. Inputs nearly
    /// coincident, as spheres 1e-3 apart (OCCT #1766), make such results.</summary>
    public static DiagnosticCode ToleranceGrown { get; } = new("boolean.tolerance-grown");

    /// <summary>
    /// The warning <see cref="ToleranceGrown"/> if <paramref name="result"/>, a Boolean of <paramref name="arguments"/> and
    /// <paramref name="tools"/>, has a tolerance grown far past theirs (decision 2955); null otherwise. The kernel's checked
    /// Booleans attach it themselves; this is for a caller that makes its own result of them, as Kerf.Modeling does.
    /// </summary>
    public static Diagnostic? ToleranceGrowth(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        return BooleanVolumes.ToleranceGrowth(arguments, tools, result);
    }

    /// <summary>A warning: the result wasn't simplified, as merging its faces would have moved its boundary; it is the result as
    /// made, which the check judged (decision 2823): <c>boolean.not-simplified</c>.</summary>
    public static DiagnosticCode NotSimplified { get; } = new("boolean.not-simplified");

    /// <summary>A warning: this result was made with the inputs' spheres turned, their poles and seams away from where the inputs
    /// cross, the same solids, as the first attempt was wrong or its tolerance grew over a pole (decision 2820). The result's
    /// spherical faces have new seams and poles, so its edges and vertices on them differ from the inputs': an edge a caller
    /// chose may come back split where a new seam crosses it, and the old seams and poles are gone (removed in the history):
    /// <c>boolean.spheres-turned</c>.</summary>
    public static DiagnosticCode BuiltWithSpheresTurned { get; } = new("boolean.spheres-turned");

    /// <summary>
    /// Where <paramref name="result"/>, a Boolean of <paramref name="arguments"/> and <paramref name="tools"/> by
    /// <paramref name="rule"/>, has an edge or vertex whose tolerance grew past ten times its inputs', and a pole of an input's
    /// sphere lies on the other inputs
    /// within ten times their tolerances, the Boolean made again with those spheres turned so that their poles and
    /// seams lie away from where the inputs cross, with the warning <see cref="BuiltWithSpheresTurned"/>, if that passes the check
    /// of volumes and is valid with no edge's tolerance grown so, and no vertex's past twice the given result's; null otherwise
    /// (decision 2820). Its spherical faces have new seams and poles, so edges and vertices on them differ from the inputs': an
    /// edge may come back split where a new seam crosses it. The kernel's checked Booleans do this themselves; this is for a
    /// caller that makes its own result of them, as Kerf.Modeling does.
    /// </summary>
    public static Result<Built<Shape>>? Turned(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result,
                                               BooleanOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        if (OverAPole(arguments, tools, result) is not { } why)
        {
            return null;
        }
        using ParallelVolumes.Scope parallel = ParallelVolumes.Enter(options?.ParallelVolumes);
        using Cancellation.Scope cancel = Cancellation.Enter(Cancellation.Effective(cancellationToken));
        Result<Built<Shape>> made = InexactFits.Watched(() => WithSpheresTurned(rule, arguments, tools, options, cancellationToken, why ? result : null, result) ?? Result<Built<Shape>>.Failure(Failure));
        return made.IsFailure ? (Result<Built<Shape>>?)null : made;
    }

    // Whether a result that passed the check is made again with the spheres turned (decision 2820), where an input's sphere has a
    // pole: true where its tolerance grew past the margin of tolerance, which a crossing over the pole makes, any edge's or
    // vertex's, approximated edges' too, over ten times the inputs' (spheres 1e-3 apart along (1, 1, 0) kept their edges at 1e-7,
    // grew a vertex to 1.2e-3, and their common was the whole first sphere); null otherwise. A result the check passed with its
    // tolerance as made is returned untouched, whatever it says of the inputs: a ball inscribed in a box, whose common is the ball,
    // made again turned had its poles and vertices moved, and cost five times as much (review 2 of the lane). Only shapes with a
    // sphere's pole are measured
    private static bool? OverAPole(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        if (result.IsNull || !TurnedSpheres.HasPoles(arguments.Concat(tools)))
        {
            return null;
        }
        return result.Children.Any() && Grown(arguments, tools, result) ? true : null;
    }

    // Whether an exact edge or a vertex of a result has a tolerance past ten times its inputs' largest, or an approximated edge past
    // three hundred times (decision 2820); a vertex may reach
    // twice the largest a first attempt's had (vertices), as a clean may in Kerf.Modeling (decision 2277), the growth of the inputs' own crossings, not the turning's: a sphere cut by a
    // plane and moved 1e-5 along x grows a vertex to 8.75e-4 where the two planes' circles cross nearly tangentially, made as given
    // or turned, while turned its edges stay at 1e-7
    private static bool Grown(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double vertices = 0)
    {
        double band = TurnedSpheres.Band * Math.Max(BooleanVolumes.LargestTolerance(arguments, tools, null), Kerf.Geometry.Tolerances.Confusion);
        for (var edges = new Engine.Topology.Explorer(result, ShapeType.Edge); edges.More(); edges.Next())
        {
            Edge edge = Engine.Topology.ShapeCasts.Edge(edges.Current());
            double tolerance = Engine.Topology.Brep.Tool.Tolerance(edge);
            if (tolerance > band && !Engine.Topology.Brep.Tool.Degenerated(edge)
                && (tolerance > Approximated * band / TurnedSpheres.Band || BooleanVolumes.IsExact(edge)))
            {
                return true;
            }
        }
        // and no more than a hundred-thousandth of the result's size, so a first attempt's vertex grown over the whole shape (205
        // on a sphere of 100) allows nothing. The size is asked only of a vertex past the band, as a box costs an ordinary
        // Boolean with a sphere a tenth more of what it allocates
        double largest = Vertices(result);
        if (largest <= band)
        {
            return false;
        }
        Kerf.Geometry.BoundingBox box = result.BoundingBox();
        return largest > Math.Max(band, Math.Min(2 * vertices, box.IsEmpty ? 0 : SizeOfVertex * box.Min.DistanceTo(box.Max)));
    }

    // How far an approximated edge's tolerance, its fit's error, may reach in a result made with its spheres turned, in its inputs'
    // tolerance: decision 2955's 300, past which no Boolean of OCCT's corpus grew. A ball inscribed in a torus's tube, turned off
    // the circle it touches, has its B-spline sections at 30 times; OCCT #245's sphere, turned, had one at 17,500 times
    private const double Approximated = 300;

    // The largest tolerance of a shape's edges, 0 for none
    private static double EdgesTolerance(Shape shape)
    {
        double largest = 0;
        for (var edges = new Engine.Topology.Explorer(shape, ShapeType.Edge); edges.More(); edges.Next())
        {
            largest = Math.Max(largest, Engine.Topology.Brep.Tool.Tolerance(Engine.Topology.ShapeCasts.Edge(edges.Current())));
        }
        return largest;
    }

    // The most of a result's size a vertex grown by a first attempt's crossings may reach in one made with its spheres turned
    private const double SizeOfVertex = 1e-5;

    // The largest tolerance of a shape's vertices, 0 for none
    private static double Vertices(Shape? shape)
    {
        double largest = 0;
        if (shape is { IsNull: false } s)
        {
            for (var points = new Engine.Topology.Explorer(s, ShapeType.Vertex); points.More(); points.Next())
            {
                largest = Math.Max(largest, Engine.Topology.Brep.Tool.Tolerance(Engine.Topology.ShapeCasts.Vertex(points.Current())));
            }
        }
        return largest;
    }

    private static readonly Diagnostic Failure = Diagnostic.Error(OperationDiagnostics.BooleanFailed, "The Boolean operation failed.");

    extension<TShape>(TShape a) where TShape : struct, IShape<TShape>
    {
        /// <summary>The union of <paramref name="a"/> and <paramref name="b"/>.</summary>
        public Result<Built<Shape>> Fuse<TOther>(TOther b, BooleanOptions? options = null,
                                                 IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Run(new EngineFuse(), [a.AsShape()], [b.AsShape()], options, progress, cancellationToken);

        /// <summary><paramref name="a"/> minus <paramref name="b"/>.</summary>
        public Result<Built<Shape>> Cut<TOther>(TOther b, BooleanOptions? options = null,
                                                IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Run(new EngineCut(), [a.AsShape()], [b.AsShape()], options, progress, cancellationToken);

        /// <summary>The common part of <paramref name="a"/> and <paramref name="b"/>.</summary>
        public Result<Built<Shape>> Common<TOther>(TOther b, BooleanOptions? options = null,
                                                   IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Run(new EngineCommon(), [a.AsShape()], [b.AsShape()], options, progress, cancellationToken);

        /// <summary>The section of <paramref name="a"/> by <paramref name="b"/>: the edges and vertices where they meet,
        /// with p-curves on both.</summary>
        public Result<Built<Shape>> Section<TOther>(TOther b, BooleanOptions? options = null,
                                                    IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Section([a.AsShape()], [b.AsShape()], options, progress, cancellationToken);
    }

    /// <summary>The union of <paramref name="arguments"/> and <paramref name="tools"/>.</summary>
    public static Result<Built<Shape>> Fuse(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Run(new EngineFuse(), arguments, tools, options, progress, cancellationToken);

    /// <summary>The union of all of <paramref name="shapes"/>, in one operation.</summary>
    /// <exception cref="ArgumentException">Fewer than two shapes.</exception>
    public static Result<Built<Shape>> FuseAll(IReadOnlyList<Shape> shapes, BooleanOptions? options = null,
                                               IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(shapes);
        if (shapes.Count < 2)
        {
            throw new KernelArgumentException("FuseAll needs at least two shapes.", nameof(shapes));
        }
        return Run(new EngineFuse(), [shapes[0]], [.. shapes.Skip(1)], options, progress, cancellationToken);
    }

    /// <summary><paramref name="arguments"/> minus <paramref name="tools"/>.</summary>
    public static Result<Built<Shape>> Cut(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Run(new EngineCut(), arguments, tools, options, progress, cancellationToken);

    /// <summary>The common part of <paramref name="arguments"/> and <paramref name="tools"/>.</summary>
    public static Result<Built<Shape>> Common(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                              IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Run(new EngineCommon(), arguments, tools, options, progress, cancellationToken);

    /// <summary>The section of <paramref name="arguments"/> by <paramref name="tools"/>.</summary>
    public static Result<Built<Shape>> Section(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                               IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        options ??= BooleanOptions.Default;
        var warnings = new List<Diagnostic>();
        if (MeshesAsSolids(ref arguments, ref tools, warnings) is { } refused)
        {
            return refused;
        }

        var section = new SectionOperation();
        section.Approximation(options.ApproximateSection);
        section.ComputePCurveOn1(options.SectionCurvesOnFaces);
        section.ComputePCurveOn2(options.SectionCurvesOnFaces);
        Result<Built<Shape>> result = Run(section, arguments, tools, options with { Simplify = false }, progress, cancellationToken);
        if (options.CheckResult && result.TryGetValue(out Built<Shape>? built)
            && SectionStopsShort(arguments, tools, built.Shape, options.FuzzyValue) is { } wrong)
        {
            return WithWarnings(Result<Built<Shape>>.Invalid(built, wrong, result.Diagnostics), warnings);
        }
        return WithWarnings(result, warnings);
    }

    /// <summary>
    /// The operands with every mesh in them made the solid it bounds (Swarf's request 38, decision 2808), at any depth, its
    /// warnings added to <paramref name="warnings"/>; or the failure where one bounds none, with the mesh's own code.
    /// </summary>
    private static Result<Built<Shape>>? MeshesAsSolids(ref IReadOnlyList<Shape> arguments, ref IReadOnlyList<Shape> tools, List<Diagnostic> warnings)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        Result<Built<Shape>>? refused = null;
        IReadOnlyList<Shape> Converted(IReadOnlyList<Shape> shapes)
        {
            Shape[]? changed = null;
            for (int i = 0; i < shapes.Count && refused is null; i++)
            {
                if (shapes[i].IsNull || !MeshParts.Of(shapes[i]).HasMesh)
                {
                    continue;
                }

                Result<Shape> solid = MeshParts.SolidOf(shapes[i]);
                if (!solid.TryGetValue(out Shape made))
                {
                    refused = Result<Built<Shape>>.Failure([.. solid.Diagnostics]);
                    break;
                }

                warnings.AddRange(solid.Diagnostics.Where(d => !d.IsError));

                changed ??= [.. shapes];
                changed[i] = made;
            }

            return changed ?? shapes;
        }

        arguments = Converted(arguments);
        tools = Converted(tools);
        return refused;
    }

    // A result with the meshes' warnings before its own
    private static Result<Built<Shape>> WithWarnings(Result<Built<Shape>> result, List<Diagnostic> warnings)
    {
        if (warnings.Count == 0)
        {
            return result;
        }

        if (result.TryGetValue(out Built<Shape>? value))
        {
            return Result<Built<Shape>>.Success(value, [.. warnings, .. result.Diagnostics]);
        }

        return result.TryGetInvalid(out Built<Shape>? invalid)
            ? Result<Built<Shape>>.Invalid(invalid, [.. warnings, .. result.Diagnostics])
            : Result<Built<Shape>>.Failure([.. warnings, .. result.Diagnostics]);
    }

    // A section's curve ends only where it leaves a face, and goes on over the next face unless that edge is one a single
    // face has. So an end of the section that nothing else uses, and that isn't on such an edge of an input, is a curve with a
    // piece missing: OCCT #1124's disc and cylinders, sections of 0.96 to 16.8 for curves of 38 to 43 where they aren't
    // approximated, each a success before (decision 2301). Each end costs a distance to the inputs' free edges.
    private static Diagnostic? SectionStopsShort(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape section, double fuzzyValue)
    {
        List<Shape> ends = FreeEndVertices(section);
        if (ends.Count == 0)
        {
            return null;
        }

        var free = new List<Shape>();
        foreach (Shape input in arguments.Concat(tools))
        {
            var faces = new Engine.Collections.IndexedMap<Shape, global::Kerf.Engine.NCollection_List<Shape>>(Engine.Topology.ShapeHasher.Instance);
            Engine.Topology.Exploration.MapShapesAndAncestors(input, ShapeType.Edge, ShapeType.Face, faces);
            for (int i = 0; i < faces.Count; i++)
            {
                if (faces.ValueAt(i).Extent() < 2)
                {
                    free.Add(faces.KeyAt(i));
                }
            }
        }

        Compound border = Compound.Create(free);
        int short_ = 0;
        foreach (Shape end in ends)
        {
            double reach = 10 * Math.Max(Math.Max(Engine.Topology.Brep.Tool.Tolerance(Engine.Topology.ShapeCasts.Vertex(end)), fuzzyValue), global::Kerf.Geometry.Tolerances.Confusion);
            if (free.Count == 0 || !(end.Distance(border) is { IsSuccess: true } distance && distance.Value.Value <= reach))
            {
                short_++;
            }
        }

        return short_ == 0
            ? null
            : Diagnostic.Error(DiagnosticCode.InvalidResult,
                $"The section stops inside the faces it crosses at {short_} of its ends, where a curve between two faces can't end: a piece of it is missing."
                + " If ApproximateSection is off, a section made with it on may be whole.");
    }

    /// <summary><paramref name="arguments"/> split by <paramref name="tools"/>: the arguments' pieces, without the tools'. Never
    /// simplified, whatever <see cref="BooleanOptions.Simplify"/> says: unifying would join the pieces again.</summary>
    public static Result<Built<Shape>> Split(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                             IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(tools);
        var splitter = new SplitterOperation();
        splitter.SetTools(List(tools, nameof(tools)));
        return Run(splitter, arguments, Unsimplified(options), progress, cancellationToken);
    }

    // Split and Partition keep their pieces apart: OCCT's SimplifyResult unifies same-domain faces and edges, which joins the
    // pieces of a face split by edges lying in it into the face again, and a partition of overlapping faces into one (a plane
    // face split by a frame and a line across it came back whole, a success; native OCCT does the same after SimplifyResult;
    // decision 2473)
    private static BooleanOptions Unsimplified(BooleanOptions? options) =>
        options is { Simplify: false } ? options : (options ?? BooleanOptions.Default) with { Simplify = false };

    /// <summary>All of <paramref name="shapes"/> split by each other (OCCT's General Fuse): every piece, shared where
    /// they meet. Never simplified, whatever <see cref="BooleanOptions.Simplify"/> says: unifying would join the pieces again.</summary>
    public static Result<Built<Shape>> Partition(IReadOnlyList<Shape> shapes, BooleanOptions? options = null,
                                                 IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        options = Unsimplified(options);
        Result<Built<Shape>> result = Run(new BuilderAlgo(), shapes, options, progress, cancellationToken);
        if (options is { CheckResult: false } || !result.TryGetValue(out Built<Shape>? built))
        {
            return result;
        }

        // Every piece of every shape is in a partition, so where two faces cross, the edge between them ends on an edge of one
        // of them or on another crossing, at a vertex other edges use. A result with more ends of edges that go nowhere than
        // its shapes had has a crossing that stopped short, and faces it should have split left whole: OCCT #905's sheets
        // through a disc, one solid for two and a success, where one crossing ends 3.1e-5 from the next with vertices of 5e-6
        // (decision 2300). Made again with a fuzzy value as a Boolean proved wrong is, and a failure if that has them too.
        int ends = shapes.Sum(FreeEnds);
        if (FreeEnds(built.Shape) <= ends)
        {
            return result;
        }

        options ??= BooleanOptions.Default;
        var analysis = new ShapeToleranceAnalysis();
        double tolerance = shapes.Max(s => analysis.Tolerance(s, 1));
        double size = shapes.Max(static s => s.BoundingBox() is { IsEmpty: false } box ? box.Min.DistanceTo(box.Max) : 0);
        foreach (double times in FuzzyOfTolerance)
        {
            double fuzzy = times * tolerance;
            if (!(fuzzy > options.FuzzyValue) || (times > FuzzyOfTolerance[0] && !(fuzzy <= FuzzyOfSize * size)))
            {
                continue;
            }

            Result<Built<Shape>> again = Run(new BuilderAlgo(), shapes, options with { FuzzyValue = fuzzy }, null, cancellationToken);
            if (again.TryGetValue(out Built<Shape>? other) && FreeEnds(other.Shape) <= ends)
            {
                string value = fuzzy.ToString("G3", System.Globalization.CultureInfo.InvariantCulture);
                return Result<Built<Shape>>.Success(other, [.. again.Diagnostics,
                    Diagnostic.Warning(BuiltWithFuzzyValue, $"The first attempt at this partition left a crossing of two faces short of where it should end, and this one was made with a fuzzy value of {value}.")]);
            }
        }

        return Result<Built<Shape>>.Invalid(built, Diagnostic.Error(DiagnosticCode.InvalidResult,
            "The partition has an edge where two faces cross that stops short of the edge it should end on, so faces it should have split are whole; a fuzzy value didn't mend it."),
            result.Diagnostics);
    }

    // The vertices of a shape that one edge alone uses, and once: the ends of edges that go nowhere
    private static int FreeEnds(Shape shape) => FreeEndVertices(shape).Count;

    private static List<Shape> FreeEndVertices(Shape shape)
    {
        var uses = new Dictionary<Shape, int>(Engine.Topology.ShapeHasher.Instance);
        var edges = new HashSet<Shape>(Engine.Topology.ShapeHasher.Instance);
        for (var edge = new Engine.Topology.Explorer(shape, ShapeType.Edge); edge.More(); edge.Next())
        {
            if (!edges.Add(edge.Current()))
            {
                continue;
            }
            for (var vertex = new Engine.Topology.Explorer(edge.Current(), ShapeType.Vertex); vertex.More(); vertex.Next())
            {
                uses[vertex.Current()] = uses.GetValueOrDefault(vertex.Current()) + 1;
            }
        }
        return [.. uses.Where(static use => use.Value == 1).Select(static use => use.Key)];
    }

    private static Result<Built<Shape>> Run(BooleanOperation operation, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                            BooleanOptions? options, IProgress<double>? progress, CancellationToken cancellationToken)
    {
        KernelArgumentNullException.ThrowIfNull(tools);
        var warnings = new List<Diagnostic>();
        if (MeshesAsSolids(ref arguments, ref tools, warnings) is { } refused)
        {
            return refused;
        }

        // The volumes' check and the closing of gaps run after the Boolean's own scope: watched too (decision 2990)
        Result<Built<Shape>> made = InexactFits.Watched(() => RunSolids(operation, arguments, tools, options, progress, cancellationToken));
        // A checked Boolean says where its result's tolerance grew far past its inputs' (decision 2955)
        if (options is not { CheckResult: false } && RuleOf(operation) is not null && made.TryGetValue(out Built<Shape>? built)
            && BooleanVolumes.ToleranceGrowth(arguments, tools, built.Shape) is { } grown)
        {
            warnings.Add(grown);
        }
        return WithWarnings(made, warnings);
    }

    private static Result<Built<Shape>> RunSolids(BooleanOperation operation, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                  BooleanOptions? options, IProgress<double>? progress, CancellationToken cancellationToken)
    {
        using ParallelVolumes.Scope parallel = ParallelVolumes.Enter(options?.ParallelVolumes);
        // The check and the attempts made again obey the operation's token, as the Boolean itself does (decision 1855)
        using Cancellation.Scope cancel = Cancellation.Enter(Cancellation.Effective(cancellationToken));
        operation.SetTools(List(tools, nameof(tools)));
        Result<Built<Shape>> result = Run((BuilderAlgo)operation, arguments, options, progress, cancellationToken);
        if (result.IsFailure && result.Error?.Code == MeasureOperations.ClassificationUnknown)
        {
            return NamingInvalidInputs(result, arguments, tools);
        }

        // A fuse holds all of what it was given, so an empty one is wrong whatever the check says of it: OCCT #1567, where a
        // sphere touches a torus along a circle, reports success with nothing (decision 1818)
        if (operation is EngineFuse && result.TryGetValue(out Built<Shape>? built) && !built.Shape.Children.Any()
            && arguments.Concat(tools).Any(s => s.Children.Any()))
        {
            return Result<Built<Shape>>.Invalid(built, Diagnostic.Error(DiagnosticCode.InvalidResult, "The fuse of these shapes came out empty."),
                                                result.Diagnostics);
        }
        if (options is not { CheckResult: false } && result.TryGetValue(out built) && RuleOf(operation) is { } rule
            && BooleanVolumes.Check(rule, arguments, tools, built.Shape, options?.FuzzyValue ?? 0) is { } wrong)
        {
            return Again(rule, arguments, tools, options, cancellationToken, built.Shape) is { } again
                ? ClosedAtTheSource(rule, arguments, tools, options, again, cancellationToken)
                : Result<Built<Shape>>.Invalid(built, wrong, result.Diagnostics);
        }
        // An invalid result is made again as one proved wrong is, and fails as it did if none of those ways mends it: equal
        // cylinders of radius 50000, the tool's axis in the other's end plane 3e-4 past crossing its axis, whose cut has a wire
        // that crosses itself, and is valid and right made the other way round (decision 2366)
        if (options is not { CheckResult: false } && result.TryGetInvalid(out Built<Shape>? invalidMade) && RuleOf(operation) is { } unmade
            && Again(unmade, arguments, tools, options, cancellationToken, invalidMade.Shape) is { } mended)
        {
            return ClosedAtTheSource(unmade, arguments, tools, options, mended, cancellationToken);
        }
        // A result right only to a tolerance grown over a sphere's pole, or saying an input with a pole on the other lies inside it,
        // is made again with the spheres turned (decision 2820)
        if (options is not { CheckResult: false } && RuleOf(operation) is { } overPole && result.TryGetValue(out built)
            && OverAPole(arguments, tools, built.Shape) is { } why
            && WithSpheresTurned(overPole, arguments, tools, options, cancellationToken, why ? built.Shape : null, built.Shape) is { } turned)
        {
            return turned;
        }
        return RuleOf(operation) is { } made ? ClosedAtTheSource(made, arguments, tools, options, result, cancellationToken) : result;
    }

    // Kerf (decision 2942): a Boolean that failed as a point couldn't be decided says which of its inputs isn't valid, if one
    // isn't, with the first of its problems: an invalid input (a face reaching far beyond the rest) is the usual cause, and
    // validating inputs before every Boolean would cost every Boolean, so they are validated only on this failure
    private static Result<Built<Shape>> NamingInvalidInputs(Result<Built<Shape>> failed, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools)
    {
        var said = new List<Diagnostic>();
        foreach (var (shapes, kind) in new[] { (arguments, "object"), (tools, "tool") })
        {
            for (int i = 0; i < shapes.Count; i++)
            {
                if (shapes[i].IsNull || shapes[i].Validate() is not { IsValid: false } report || report.Problems.IsDefaultOrEmpty)
                {
                    continue;
                }

                ShapeProblem first = report.Problems[0];
                said.Add(Diagnostic.Error(first.Code, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The Boolean's {kind} {i + 1} isn't valid, which may be why the point couldn't be decided: {first.Message}")).WithShapes(shapes[i]));
            }
        }

        return said.Count == 0 ? failed : Result<Built<Shape>>.Failure([.. failed.Diagnostics, .. said]);
    }

    // How far from a vertex, in tolerances, a crossing may be and still be covered by growing the vertex, when a result open
    // inside a vertex is made again (decision 2276)
    private const double CrossingsApart = 10;

    // What two volumes of one Boolean made two ways may differ by, of the larger
    private const double SameVolume = 1e-6;

    /// <summary>
    /// A result whose faces are open in their parameters inside a vertex's tolerance, where its inputs' aren't, is made again
    /// with each crossing as a vertex of its own (<see cref="Engine.Booleans.PaveFiller.SetCrossingsApart"/>), and that one is
    /// kept if it has fewer gaps, is valid, passes the check of volumes and has the first one's volume and area; otherwise the first is,
    /// which the public measurements read across the gaps (decisions 2257, 2276 and 2288). OCCT grows one vertex over crossings near it and
    /// drops the pieces between, which leaves each face's boundary open there: valid, and read as area missing by anything
    /// that integrates round the boundary as OCCT's own <c>BRepGProp</c> does.
    /// </summary>
    private static Result<Built<Shape>> ClosedAtTheSource(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                          BooleanOptions? options, Result<Built<Shape>> first, CancellationToken cancellationToken)
    {
        // One made with its spheres turned was closed so on the inputs turned, as its intersections are theirs (decision 2820)
        if (!first.TryGetValue(out Built<Shape>? built) || built is null || first.Diagnostics.Any(static d => d.Code == BuiltWithSpheresTurned))
        {
            return first;
        }

        int open = Gaps(built.Shape);
        if (open == 0)
        {
            return first;
        }

        int given = 0;
        foreach (Shape input in arguments.Concat(tools))
        {
            given += Gaps(input);
        }
        if (open <= given)
        {
            return first;
        }

        // Four ways, as none closes all the others do (decisions 2288 and 2368). The one with the fewest gaps is kept, the first of
        // them to have none the inputs didn't
        Result<Built<Shape>> best = first;
        int gaps = open;
        // Whether one was kept, and whether one that left fewer gaps was turned away: not valid, or not passing the check, or
        // without the first's volume or area
        bool remade = false, refused = false;
        bool otherWayRound = arguments.Count == 1 && tools.Count == 1 && first.Diagnostics.Any(static d => d.Code == BuiltOtherWayRound);
        double before = double.NaN, areaBefore = double.NaN;
        foreach ((double Apart, bool Touches, bool SmallPieces) way in WaysApart)
        {
            Result<Built<Shape>> result = MadeApart(rule, arguments, tools, options, way, otherWayRound, cancellationToken);
            if (!result.TryGetValue(out Built<Shape>? closed) || closed is null || !closed.Shape.Children.Any())
            {
                continue;
            }

            int left = Gaps(closed.Shape);
            if (left >= open)
            {
                continue;
            }
            if ((options is { CheckResult: false } && !closed.Shape.Validate().IsValid)
                || BooleanVolumes.CheckAgain(rule, arguments, tools, closed.Shape, options?.FuzzyValue ?? 0) is not null)
            {
                refused = true;
                continue;
            }

            if (double.IsNaN(before))
            {
                before = MeasureOperations.VolumeOrNaN(built.Shape, SameVolumeMeasured);
            }
            // The check alone isn't enough: over the sweep five results made again were valid and passed it, 14% to 42% out
            // (decision 2291). The volume doesn't depend on a tolerance, and nor does the area, asked as well. A volume or area
            // that couldn't be confirmed is NaN, which no comparison here passes (decision 2460)
            double after = MeasureOperations.VolumeOrNaN(closed.Shape, SameVolumeMeasured);
            if (!(Math.Abs(after - before) <= SameVolume * Math.Max(Math.Abs(before), Math.Abs(after))))
            {
                refused = true;
                continue;
            }

            if (double.IsNaN(areaBefore))
            {
                areaBefore = MeasureOperations.AreaOrNaN(built.Shape, SameVolumeMeasured);
            }
            double areaAfter = MeasureOperations.AreaOrNaN(closed.Shape, SameVolumeMeasured);
            if (!(Math.Abs(areaAfter - areaBefore) <= SameVolume * Math.Max(Math.Abs(areaBefore), Math.Abs(areaAfter))))
            {
                refused = true;
            }
            else
            {
                // One that stands in for a result made again says so as that did: made the other way round too, or else with
                // its crossings apart, where that one had a fuzzy value this one hasn't
                (best, open) = (otherWayRound
                    ? Result<Built<Shape>>.Success(closed, [.. result.Diagnostics, .. first.Diagnostics.Where(static d => d.Code == BuiltOtherWayRound)])
                    : first.Diagnostics.Any(static d => d.Code == BuiltWithFuzzyValue || d.Code == BuiltWithCrossingsApart)
                        ? Result<Built<Shape>>.Success(closed, [.. result.Diagnostics,
                            Diagnostic.Warning(BuiltWithCrossingsApart, "The first attempt at this Boolean was wrong, and this one was made with each crossing near a vertex given a vertex of its own.")])
                        : result, left);
                remade = true;
                if (left <= given)
                {
                    break;
                }
            }
        }
        // Kerf (decision 7703, the owner's perf decision 5): it says so, as this is slow, and its author may want to know why
        return best.TryGetValue(out Built<Shape>? kept) && kept is not null
            ? Result<Built<Shape>>.Success(kept, [.. best.Diagnostics, Diagnostic.Warning(MadeAgainClosed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The first result had {Count(gaps, "gap")} in its faces' boundaries inside a vertex's tolerance, where its inputs had {given}, so it was made again with its crossings held apart, up to four ways, each checked and measured, which is slow; {(remade ? $"one of those ways left {open}, was valid, passed the check and had the first's volume and area, and is the result" : refused ? "a way that left fewer wasn't valid, failed the check or hadn't the first's volume or area, so the first stands" : "none of those ways left fewer, so the first stands")}. A face crossed almost tangentially, as a thin feature grazing a curved face, is the usual cause."))])
            : best;
    }

    private static readonly MassOptions SameVolumeMeasured = new() { Tolerance = 1e-8 };

    // "1 gap", "4 gaps"
    private static string Count(int n, string what) => string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{n} {what}{(n == 1 ? "" : "s")}");

    // The gaps the faces' boundaries have in their parameters inside a vertex's tolerance
    private static int Gaps(Shape shape)
    {
        int gaps = 0;
        for (var faces = new Explorer(shape, ShapeType.Face); faces.More(); faces.Next())
        {
            gaps += GapClosures.Of(ShapeCasts.Face(faces.Current()))?.Count ?? 0;
        }
        return gaps;
    }

    /// <summary>
    /// A common, cut or fuse whose result <see cref="BooleanVolumes.Check"/> proved wrong, or which is invalid, made again as
    /// the checked Booleans do: with its two inputs the other way round (<c>boolean.other-way-round</c>), then with a fuzzy
    /// value of ten times their largest tolerance and of a thousand times it (<c>boolean.fuzzy-value</c>), the second only up
    /// to a hundred-thousandth of the largest input's size, then with each crossing near a vertex given a vertex of its own
    /// (<c>boolean.crossings-apart</c>), kept where two ways of that agree. The first that passes the same check, at the fuzzy
    /// value asked for, with the warning; a failure, <c>boolean.failed</c>, if none does. For a caller that leaves out
    /// <see cref="BooleanOptions.CheckResult"/> and checks a later step of its own (Kerf.Modeling, after its clean).
    /// </summary>
    public static Result<Built<Shape>> Retry(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                             BooleanOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        using ParallelVolumes.Scope parallel = ParallelVolumes.Enter(options?.ParallelVolumes);
        using Cancellation.Scope cancel = Cancellation.Enter(Cancellation.Effective(cancellationToken));
        return InexactFits.Watched(() => Again(rule, arguments, tools, options, cancellationToken) is { } again
            ? ClosedAtTheSource(rule, arguments, tools, options, again, cancellationToken)
            : Result<Built<Shape>>.Failure(Diagnostic.Error(OperationDiagnostics.BooleanFailed,
                                                            "This Boolean was wrong, and wrong again made the other way round and with fuzzy values.")));
    }

    // The ways of making again a Boolean proved wrong, in turn: the first that passes, or null
    private static Result<Built<Shape>>? Again(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                               BooleanOptions? options, CancellationToken cancellationToken, Shape? first = null) =>
        WithSpheresTurned(rule, arguments, tools, options, cancellationToken, first: first)
        ?? OtherWayRound(rule, arguments, tools, options, cancellationToken) ?? WithFuzzyValue(rule, arguments, tools, options, cancellationToken)
        ?? WithCrossingsApart(rule, arguments, tools, options, cancellationToken);

    // A Boolean made with the inputs' spheres turned, where a pole of one lies on the other inputs within ten times their
    // tolerances (decision 2820), kept if it's valid, passes the same check against the inputs as given, no edge's or vertex's
    // tolerance, approximated edges' too, grew past the margin of tolerance (OCCT #245's sphere, its seam in a flat face, cut right
    // so had a section approximated to 1.75e-3, where the fuzzy way keeps 5e-6), and, standing in for a result right only to its grown tolerance, its
    // volume is that one's to within what that tolerance over its faces holds; its history from the inputs as given, through the
    // turning. It costs a look at the poles of the inputs' spheres, and a Boolean only where one lies on the other inputs
    private static Result<Built<Shape>>? WithSpheresTurned(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                           BooleanOptions? options, CancellationToken cancellationToken, Shape? grown = null, Shape? first = null)
    {
        if (TurnedSpheres.Turn(arguments, tools, options?.FuzzyValue ?? 0) is not { } turned)
        {
            return null;
        }
        BooleanOperation again = rule switch
        {
            BooleanVolumeRule.Common => new EngineCommon(),
            BooleanVolumeRule.Fuse => new EngineFuse(),
            _ => new EngineCut(),
        };
        again.SetTools(List(turned.Tools, nameof(tools)));
        // Closed at the source on the inputs turned, which are the same solids, its gaps in crossings brought to one vertex made
        // again the ways a result made as given is
        Result<Built<Shape>> result = ClosedAtTheSource(rule, turned.Arguments, turned.Tools, options,
                                                        Run((BuilderAlgo)again, turned.Arguments, options, null, cancellationToken), cancellationToken);
        if (!result.TryGetValue(out Built<Shape>? built) || built is null || !built.Shape.Children.Any()
            || (options is { CheckResult: false } && !built.Shape.Validate().IsValid)
            || Grown(arguments, tools, built.Shape, Vertices(grown ?? first))
            || (grown is { } grownFirst && !WithinTolerance(grownFirst, built.Shape))
            || !Consistent(rule, turned.Arguments, turned.Tools, built.Shape, options, cancellationToken)
            || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options?.FuzzyValue ?? 0) is not null)
        {
            return null;
        }
        return Result<Built<Shape>>.Success(new Built<Shape>(built.Shape, turned.History.Then(built.History)), [.. result.Diagnostics,
            Diagnostic.Warning(BuiltWithSpheresTurned, "This Boolean was made with its inputs' spheres turned, their poles and seams away from where the inputs cross: made as given, it was wrong, or its tolerance grew over a pole. Its spherical faces have new seams and poles, so edges and vertices on them differ from the inputs': an edge may be split where a new seam crosses it.")]);
    }

    // Whether a result made with the spheres turned agrees with another Boolean of the same turned inputs, by their volumes (a
    // union and a difference from the common, a common from the difference), to a tenth of what the inputs' tolerance over
    // their faces holds (decision 2820): the two share their intersections, and right they agree far closer (spheres 1e-5 apart
    // to 1e-11). A ball in a torus's tube 1e-5 off its circle, turned, was cut right and fused 60% of the difference out. One
    // more Boolean, only where a turned result is about to be kept; one of several on a side isn't asked
    private static bool Consistent(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result,
                                   BooleanOptions? options, CancellationToken cancellationToken)
    {
        if (arguments.Count != 1 || tools.Count != 1)
        {
            return true;
        }
        BooleanOperation other = rule == BooleanVolumeRule.Common ? new EngineCut() : new EngineCommon();
        other.SetTools(List(tools, nameof(tools)));
        Result<Built<Shape>> made = Run((BuilderAlgo)other, arguments, (options ?? BooleanOptions.Default) with { CheckResult = false }, null, cancellationToken);
        if (!made.TryGetValue(out Built<Shape>? built) || built is null)
        {
            return false;
        }
        double a = BooleanVolumes.VolumeOf(arguments[0]), b = BooleanVolumes.VolumeOf(tools[0]);
        double r = MeasureOperations.VolumeOrNaN(result, SameVolumeMeasured);
        double o = built.Shape.Children.Any() ? MeasureOperations.VolumeOrNaN(built.Shape, SameVolumeMeasured) : 0;
        double expected = rule == BooleanVolumeRule.Fuse ? a + b - o : a - o;
        double band = Math.Max(BooleanVolumes.LargestTolerance(arguments, tools, null), Kerf.Geometry.Tolerances.Confusion)
                      * (MeasureOperations.AreaOrNaN(arguments[0], SameVolumeMeasured) + MeasureOperations.AreaOrNaN(tools[0], SameVolumeMeasured));
        return Math.Abs(r - expected) <= 0.1 * band + SameVolumeMeasured.Tolerance * (a + b);
    }

    // Whether a result's volume is a first one's to within what the first's largest tolerance over its faces holds: the band a
    // result right only to that tolerance may be off by (decision 2952's 63 for the spheres 1e-3 apart), and the precision the
    // volumes are measured to. NaN, unconfirmed, fails
    private static bool WithinTolerance(Shape first, Shape result)
    {
        double before = MeasureOperations.VolumeOrNaN(first, SameVolumeMeasured), after = MeasureOperations.VolumeOrNaN(result, SameVolumeMeasured);
        double band = Validity.LargestTolerance(first) * MeasureOperations.AreaOrNaN(first, SameVolumeMeasured);
        return Math.Abs(after - before) <= band + SameVolumeMeasured.Tolerance * Math.Max(Math.Abs(before), Math.Abs(after));
    }

    // The ways a Boolean is made again with its crossings held apart (decision 2288): with each touch that hides two crossings
    // given as the two; with it left as one; and with no crossing held apart at all, OCCT's vertices, closed by the steps that
    // bring each edge's pieces and each section's curves to one point of them
    // and, last, that again with each piece of an edge too small to keep taken into its neighbour (decision 2368)
    private static readonly (double Apart, bool Touches, bool SmallPieces)[] WaysApart =
        [(CrossingsApart, true, false), (CrossingsApart, false, false), (double.PositiveInfinity, false, false), (double.PositiveInfinity, false, true)];

    // A Boolean made with its crossings held apart one of those ways; with its inputs the other way round where the result
    // it's to stand in for was made so, as the intersections depend on the order (decision 2365)
    private static Result<Built<Shape>> MadeApart(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options,
                                                  (double Apart, bool Touches, bool SmallPieces) way, bool otherWayRound, CancellationToken cancellationToken)
    {
        BooleanOperation again = rule switch
        {
            BooleanVolumeRule.Common => new EngineCommon(),
            BooleanVolumeRule.Fuse => new EngineFuse(),
            _ => new EngineCut(),
        };
        if (otherWayRound && rule == BooleanVolumeRule.Cut)
        {
            again.SetOperation(Engine.Booleans.Operation.CUT21);
        }
        again.SetTools(otherWayRound ? List(arguments, nameof(arguments)) : List(tools, nameof(tools)));
        again.SetCrossingsApart(way.Apart, way.Touches, way.SmallPieces);
        return Run((BuilderAlgo)again, otherWayRound ? tools : arguments, options, null, cancellationToken);
    }

    // A Boolean still proved wrong is made with its crossings held apart, the three ways a result open inside a vertex is, and
    // one of them kept if it's valid, passes the same check, and another of them has its volume and area: equal cylinders of
    // radius 50000, the tool's axis in the other's end plane 1e-7 short of crossing its axis, whose cut removes nothing as
    // OCCT's vertices have it, the other way round and at each fuzzy value, and is right two of these ways (decision 2364).
    // The first result can't vouch for one made again here, being wrong, so two made differently have to agree: the check
    // alone measures against the result's tolerance, and can pass what it shouldn't where that's wide (decision 2277). It
    // costs up to three more Booleans, only on a result that would have failed.
    private static Result<Built<Shape>>? WithCrossingsApart(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                            BooleanOptions? options, CancellationToken cancellationToken)
    {
        var made = new List<(Result<Built<Shape>> Result, double Volume, double Area)>(WaysApart.Length);
        // Not the last of the ways, which is the third again wherever no piece is too small to keep, and would agree with it
        foreach ((double Apart, bool Touches, bool SmallPieces) way in WaysApart.AsSpan(0, 3))
        {
            Result<Built<Shape>> result = MadeApart(rule, arguments, tools, options, way, false, cancellationToken);
            if (!result.TryGetValue(out Built<Shape>? built) || built is null || !built.Shape.Children.Any()
                || (options is { CheckResult: false } && !built.Shape.Validate().IsValid)
                || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options?.FuzzyValue ?? 0) is not null)
            {
                continue;
            }

            // NaN where unconfirmed, which matches nothing (decision 2460)
            double volume = MeasureOperations.VolumeOrNaN(built.Shape, SameVolumeMeasured), area = MeasureOperations.AreaOrNaN(built.Shape, SameVolumeMeasured);
            foreach ((Result<Built<Shape>> other, double otherVolume, double otherArea) in made)
            {
                if (Math.Abs(volume - otherVolume) <= SameVolume * Math.Max(Math.Abs(volume), Math.Abs(otherVolume))
                    && Math.Abs(area - otherArea) <= SameVolume * Math.Max(Math.Abs(area), Math.Abs(otherArea)))
                {
                    // The earlier of the two, as a result open inside a vertex is made these ways in this order
                    return Result<Built<Shape>>.Success(other.Value, [.. other.Diagnostics,
                        Diagnostic.Warning(BuiltWithCrossingsApart, "The first attempt at this Boolean was wrong, and this one was made with each crossing near a vertex given a vertex of its own.")]);
                }
            }
            made.Add((result, volume, area));
        }
        return null;
    }

    // A Boolean proved wrong is tried with its two inputs the other way round, as the intersections depend on the order, and it's
    // kept if that passes the same check: OCCT #1643's lofts give an empty common one way and the right one the other, for a reason
    // not found (decision 1937). It costs a second Boolean, only on a result that would have failed.
    private static Result<Built<Shape>>? OtherWayRound(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                       BooleanOptions? options, CancellationToken cancellationToken)
    {
        if (arguments.Count != 1 || tools.Count != 1)
        {
            return null;
        }

        BooleanOperation other = rule switch
        {
            BooleanVolumeRule.Common => new EngineCommon(),
            BooleanVolumeRule.Fuse => new EngineFuse(),
            _ => new EngineCut(),
        };
        if (rule == BooleanVolumeRule.Cut)
        {
            other.SetOperation(Engine.Booleans.Operation.CUT21);
        }
        other.SetTools(List(arguments, nameof(arguments)));
        Result<Built<Shape>> again = Run((BuilderAlgo)other, tools, options, null, cancellationToken);
        if (!again.TryGetValue(out Built<Shape>? built) || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options?.FuzzyValue ?? 0) is not null)
        {
            return null;
        }

        return Result<Built<Shape>>.Success(built, [.. again.Diagnostics,
            Diagnostic.Warning(BuiltOtherWayRound, "The first attempt at this Boolean was wrong, and this one was made with its inputs the other way round.")]);
    }

    // Ten of the inputs' largest tolerance, as in the margin of decision 1861, then a thousand
    private static readonly double[] FuzzyOfTolerance = [10, 1000];

    // A later step's fuzzy value isn't tried past this share of the largest input's size (its box's diagonal)
    private const double FuzzyOfSize = 1e-5;

    // A Boolean still proved wrong is tried with a fuzzy value of ten times the inputs' largest tolerance, and kept if that passes the
    // same check. OCCT #1629's thread ends tangent to its core's end, which leaves a face of the tool joined across the bore's wall
    // by a neck about 1e-5 wide; the exact intersections don't split it there, so the faces' classification carries the state of
    // the thread's wall over the neck to the core's end, in the air of the bore, and the cut keeps it as a cap, with a solid inside
    // out. A fuzzy value of 1e-6 or more makes it right (decision 2103). Then with a thousand times it: OCCT #245's sphere has its
    // seam in a flat face of the other solid, and the intersection that runs along the seam, with a tolerance of 5e-6, isn't
    // joined to it, so the cut removes nothing; any fuzzy value from 1e-5 to 1e-2 joins them, and ten tolerances is 1e-6
    // (decision 2117). Each costs one more Boolean, only on a result that would have failed.
    private static Result<Built<Shape>>? WithFuzzyValue(BooleanVolumeRule rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                        BooleanOptions? options, CancellationToken cancellationToken)
    {
        options ??= BooleanOptions.Default;
        var analysis = new ShapeToleranceAnalysis();
        double tolerance = arguments.Concat(tools).Max(s => analysis.Tolerance(s, 1));
        double size = -1;
        foreach (double times in FuzzyOfTolerance)
        {
            double fuzzy = times * tolerance;
            if (!(fuzzy > options.FuzzyValue))
            {
                continue;
            }
            if (times > FuzzyOfTolerance[0])
            {
                if (size < 0)
                {
                    size = arguments.Concat(tools).Max(static s => s.BoundingBox() is { IsEmpty: false } box ? box.Min.DistanceTo(box.Max) : 0);
                }
                if (!(fuzzy <= FuzzyOfSize * size))
                {
                    break;
                }
            }

            BooleanOperation again = rule switch
            {
                BooleanVolumeRule.Common => new EngineCommon(),
                BooleanVolumeRule.Fuse => new EngineFuse(),
                _ => new EngineCut(),
            };
            again.SetTools(List(tools, nameof(tools)));
            Result<Built<Shape>> result = Run((BuilderAlgo)again, arguments, options with { FuzzyValue = fuzzy }, null, cancellationToken);
            // Checked at the fuzzy value asked for, not the one it was made with: that one is how it's made, not a wider idea of right,
            // and it would let through what the first attempt was proved wrong for (gdml_public/A5's cut, which removes nothing at
            // 0.0112 as at 0; unit 15AH)
            // A fuzzy value the caller didn't ask for may not make the inputs one inside the other, where the difference is no
            // more than it over the faces of the one inside: that is what one as large as near-coincident inputs' offset makes of
            // them (a cut sphere's right common 1e-3 along z, 30 from the object's volume, is more than 1e-4 over its faces), which the check's points, a grid on each face, can miss where the
            // difference is a thin sliver of one face (a ball 0.01 along a torus's tube it fills; a filleted box 1e-5 along its
            // diagonal; decision 2822)
            // Nor may its edges grow past ten times it: the check can't see past such a tolerance, and a fuzzy value of 1e-4 cut a
            // torus by a ball in its tube, 1e-4 along it, with edges of 0.157 and the ball's sliver past the tube lost. Its vertices
            // may: OCCT #245's right cut, made with 1e-4, has its edges at 5e-6 and a vertex of 1.11
            if (!result.TryGetValue(out Built<Shape>? built) || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options.FuzzyValue) is not null
                || BooleanVolumes.ClaimsInside(rule, arguments, tools, built.Shape, fuzzy)
                || EdgesTolerance(built.Shape) > TurnedSpheres.Band * (fuzzy + tolerance))
            {
                continue;
            }

            string value = fuzzy.ToString("G3", System.Globalization.CultureInfo.InvariantCulture);
            return Result<Built<Shape>>.Success(built, [.. result.Diagnostics,
                Diagnostic.Warning(BuiltWithFuzzyValue, $"The first attempt at this Boolean was wrong, and this one was made with a fuzzy value of {value}.")]);
        }
        return null;
    }

    private static BooleanVolumeRule? RuleOf(BooleanOperation operation) => operation switch
    {
        EngineCommon => BooleanVolumeRule.Common,
        EngineCut => BooleanVolumeRule.Cut,
        EngineFuse => BooleanVolumeRule.Fuse,
        _ => null,
    };

    private static Result<Built<Shape>> Run(BuilderAlgo operation, IReadOnlyList<Shape> arguments, BooleanOptions? options,
                                            IProgress<double>? progress, CancellationToken cancellationToken)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        options ??= BooleanOptions.Default;
        KernelArgumentOutOfRangeException.ThrowIfNegative(options.FuzzyValue, nameof(options));
        operation.SetArguments(List(arguments, nameof(arguments)));
        operation.SetFuzzyValue(options.FuzzyValue);
        operation.SetGlue(options.Glue);
        operation.SetUseOBB(options.UseObb);
        operation.SetCheckInverted(options.CheckInverted);
        operation.SetRunParallel(options.Parallel);
        operation.SetNonDestructive(true);
        operation.SetToFillHistory(true);

        bool unsimplified = false;
        Result<Built<Shape>> result = EngineOperation.Run<Shape>(range =>
        {
            operation.Build(range);
            bool done = operation.IsDone && !operation.HasErrors;
            if (done && options.Simplify)
            {
                // The simplification only tidies: where it moved the boundary of a valid result into another valid one, the result
                // as made is returned, and it's that one the check judges. Where either isn't valid, the simplified one is judged,
                // as before: a ball cut by a torus, the ball moved 0.01 along the tube, was 36% out as made and invalid simplified,
                // and a sphere with a hole cut by its copy 1e-3 along (1, 1, 1) was invalid as made and right simplified
                // (decision 2823)
                Shape made = operation.InternalShape();
                History? madeHistory = operation.InternalHistory() is { } history ? new History(history) : null;
                try
                {
                    operation.SimplifyResult();
                }
                catch (Exception e) when (Refusal.IsFailure(e))
                {
                    // A simplification that fails leaves the result as made, which is what's judged: a sphere cut by a plane
                    // and moved 1e-3 along y, made with its sphere turned, failed in the union of two edges' curves on a face
                    // (decision 2823)
                    unsimplified = true;
                    made.TShape()?.FreezeGraph();
                    return new EngineOutcome(done, () => made, madeHistory, operation.GetReport());
                }
                // Both measured frozen, as published: the unifier copied the result as made at its entry, so it's done with
                made.TShape()?.FreezeGraph();
                if (!Unified.Kept(made, operation.Shape(), () => InputsTolerance(operation) + options.FuzzyValue)
                    && Validity.Problem(operation.Shape(), "The simplified result") is null && Validity.Problem(made, "The result as made") is null)
                {
                    unsimplified = true;
                    return new EngineOutcome(done, () => made, madeHistory, operation.GetReport());
                }
            }
            return new EngineOutcome(done, operation.Shape, done ? operation.History() : null, operation.GetReport());
        }, Failure, progress, cancellationToken, options.CheckResult ? "The Boolean's result" : null);

        if (unsimplified)
        {
            result = WithWarnings(result, [Diagnostic.Warning(NotSimplified, "The result wasn't simplified: merging its faces would have moved its boundary.")]);
        }
        if (result.TryGetValue(out Built<Shape>? built) && !built.Shape.Children.Any())
        {
            return Result<Built<Shape>>.Success(built, [.. result.Diagnostics, Diagnostic.Warning(EmptyResult, "The result is empty.")]);
        }
        return result;
    }

    // The largest tolerance of an operation's arguments and tools, at least the kernel's confusion
    private static double InputsTolerance(BuilderAlgo operation)
    {
        double largest = Kerf.Geometry.Tolerances.Confusion;
        foreach (Shape shape in operation.Arguments().Concat(operation is BooleanOperation boolean ? boolean.Tools() : []))
        {
            largest = Math.Max(largest, Validity.LargestTolerance(shape));
        }
        return largest;
    }

    private static NCollection_List<Shape> List(IReadOnlyList<Shape> shapes, string name)
    {
        var list = new NCollection_List<Shape>();
        foreach (Shape shape in shapes)
        {
            MakerOutcome.NotNull(shape, name);
            list.Append(shape);
        }
        if (list.IsEmpty())
        {
            throw new KernelArgumentException("There are no shapes.", name);
        }
        return list;
    }
}
