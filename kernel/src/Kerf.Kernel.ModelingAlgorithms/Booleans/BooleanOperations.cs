// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing.Analysis;
using Kerf.Healing;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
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
    public double FuzzyTolerance { get; init; }

    /// <summary>Speeds up shapes known to touch only by coinciding faces (OCCT's <c>SetGlue</c>); wrong if they don't.</summary>
    public CoincidentFaces CoincidentFaces { get; init; } = CoincidentFaces.None;

    /// <summary>Run the intersections in parallel; the result is the same either way.</summary>
    public bool Parallel { get; init; } = true;

    /// <summary>Check the input solids for being inside out.</summary>
    public bool CheckInsideOutInputs { get; init; } = true;

    /// <summary>Filter the intersections with oriented bounding boxes.</summary>
    public bool UseOrientedBoxes { get; init; }

    /// <summary>Unify the result's coplanar faces and collinear edges (OCCT's <c>SimplifyResult</c>), its history composed
    /// into the operation's. Not for <c>Split</c>, <c>Partition</c> or <c>Section</c>, whose pieces it would join again.</summary>
    public bool Simplify { get; init; } = true;

    /// <summary>Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid or if its volume breaks a rule
    /// of <see cref="BooleanVolumes"/>: true by default. The validity check costs about 15% of a small Boolean; a caller that checks
    /// a later step can leave it out. Left out, a common, cut or fuse of solids can still fail: one whose result lost an edge
    /// where the inputs' faces cross is proved wrong, not merely unchecked, and fails with
    /// <c>boolean.section-edge-lost</c>, carrying the result as made for <c>TryGetInvalid</c> (decision 3342).</summary>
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
public static partial class BooleanOperations
{

    /// <summary>
    /// The warning <see cref="BooleanDiagnostics.ToleranceGrown"/> if <paramref name="result"/>, a Boolean of <paramref name="arguments"/> and
    /// <paramref name="tools"/>, has a tolerance grown far past theirs (decision 2955); null otherwise. The kernel's checked
    /// Booleans attach it themselves; this is for a caller that makes its own result of them, as Kerf.Modeling does.
    /// </summary>
    public static Diagnostic? CheckToleranceGrowth(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        // An expected failure on the way is the verdict, an error (decision 3008)
        return ExpectedFailures.Verdict((arguments, tools, result), static a => BooleanVolumes.ToleranceGrowth(a.arguments, a.tools, a.result));
    }

    /// <summary>
    /// Where <paramref name="result"/>, a Boolean of <paramref name="arguments"/> and <paramref name="tools"/> by
    /// <paramref name="kind"/>, has an edge or vertex whose tolerance grew past ten times its inputs', and a pole of an input's
    /// sphere lies on the other inputs
    /// within ten times their tolerances, the Boolean made again with those spheres turned so that their poles and
    /// seams lie away from where the inputs cross, with the warning <see cref="BooleanDiagnostics.RetriedWithSpheresTurned"/>, if that passes the check
    /// of volumes and is valid with no edge's tolerance grown so, and no vertex's past twice the given result's; null otherwise
    /// (decision 2820). Where a fit was kept past its tolerance on the way (deciding whether to make it again bounds the
    /// faces again) and no retried result is given, a failure carrying that warning
    /// (<see cref="Kerf.Geometry.GeometryDiagnostics.ConversionInexact"/>) instead of null, so the warning is never dropped. Where the retry met a curve that runs
    /// round a surface many times over and <paramref name="result"/> couldn't be proved right, an invalid result holding it
    /// (<see cref="DiagnosticCode.InvalidResult"/>), which the caller refuses; so too where an edge's or a vertex's tolerance grew
    /// past a thousandth of the size of the smallest input or of a face beside it, points say the result is wrong and nothing better was made (decision 87403);
    /// where they say it is wrong by little beside what the operation changes, a failure carrying the warning
    /// <see cref="BooleanDiagnostics.ToleranceGrown"/>, and <paramref name="result"/> stands (decision 87407). Its spherical faces have new seams and poles, so edges and vertices on them differ from the inputs': an
    /// edge may come back split where a new seam crosses it. The kernel's checked Booleans do this themselves; this is for a
    /// caller that makes its own result of them, as Kerf.Modeling does.
    /// </summary>
    public static Result<ShapeWithHistory<Shape>>? RetryWithSpheresTurned(BooleanKind kind, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result,
                                               BooleanOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        // Whether to make it again bounds the inputs' and the result's faces, which can make a curve on a face on the fly: inside
        // a scope, as every public boundary is (A1b-K reviews 1 and 2, decision 3010). A fit kept past its tolerance there is
        // carried on what this returns: the retried result's warning, or, where none is given, a failure carrying it
        using InexactFits.Scope fits = InexactFits.Watch();
        bool? overPole = OverAPole(arguments, tools, result);
        bool loose = IsLoose(arguments, tools, result);
        if (overPole is null && !loose)
        {
            return NoneMade(fits, null, null);
        }
        // Where none is made the caller keeps the result it gave, which is judged in its place
        Result<ShapeWithHistory<Shape>> made = InexactFits.Watched(() => Judged(kind, arguments, tools, options, cancellationToken,
            () => (overPole is { } why ? WithSpheresTurned(kind, arguments, tools, options, cancellationToken, why ? result : null, result) : null)
                  ?? (loose ? Tighter(kind, arguments, tools, result, options, cancellationToken) : null) ?? Result<ShapeWithHistory<Shape>>.Failure(Failure), kept: result));
        if (made.TryGetInvalid(out _))
        {
            return made;
        }
        if (KeptSaying(made) is { } little)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(made.Error!, fits.Recorded.Warning() is { } unfitted ? [little, unfitted] : [little]);
        }
        if (made.IsFailure)
        {
            return NoneMade(fits, made.Error, made.Diagnostics.FirstOrDefault(TurnedSeams.IsFault));
        }
        return fits.Recorded.Warning() is { } inexact ? made.WithWarning(inexact) : made;
    }

    // No retried result: null, or, where a fit was kept past its tolerance on the way, a failure carrying it as a warning. A
    // bug met in the turning (kerf.engine-fault carrying turning, any of the failure's errors) is never "no retry": the caller
    // would keep its first result, unchecked near the poles, which Kerf.Modeling does (review 5's M1: spheres 1e-3 apart, the
    // common the whole first sphere). Any other failure, a bug met in a Boolean itself too, is "no retry", as before (review 6's
    // S1, N2)
    private static Result<ShapeWithHistory<Shape>>? NoneMade(in InexactFits.Scope fits, Diagnostic? error, Diagnostic? turningFault)
    {
        Diagnostic? inexact = fits.Recorded.Warning();
        if (turningFault is { } fault)
        {
            return inexact is null ? Result<ShapeWithHistory<Shape>>.Failure(fault) : Result<ShapeWithHistory<Shape>>.Failure(fault, [inexact]);
        }
        return inexact is not null
            ? Result<ShapeWithHistory<Shape>>.Failure(error ?? Diagnostic.Error(BooleanDiagnostics.Failed,
                  "The Boolean wasn't made again with its spheres turned."), [inexact])
            : (Result<ShapeWithHistory<Shape>>?)null;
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
        if (result.IsDefault || !TurnedSpheres.HasPoles(arguments.Concat(tools)))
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
        double band = TurnedSpheres.Band * Math.Max(BooleanVolumes.LargestTolerance(arguments, tools, null), Kerf.Geometry.Tolerances.Linear);
        for (var edges = new Engine.Topology.Explorer(result, ShapeKind.Edge); edges.More(); edges.Next())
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
        Kerf.Geometry.BoundingBox box = result.BoundsOrThrow(optimal: false);
        return largest > Math.Max(band, Math.Min(2 * vertices, box.IsEmpty ? 0 : SizeOfVertex * box.Minimum.DistanceTo(box.Maximum)));
    }

    // How far an approximated edge's tolerance, its fit's error, may reach in a result made with its spheres turned, in its inputs'
    // tolerance: decision 2955's 300, past which no Boolean of OCCT's corpus grew. A ball inscribed in a torus's tube, turned off
    // the circle it touches, has its B-spline sections at 30 times; OCCT #245's sphere, turned, had one at 17,500 times
    private const double Approximated = 300;

    // The largest tolerance of a shape's edges, 0 for none
    private static double EdgesTolerance(Shape shape)
    {
        double largest = 0;
        for (var edges = new Engine.Topology.Explorer(shape, ShapeKind.Edge); edges.More(); edges.Next())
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
        if (shape is { IsDefault: false } s)
        {
            for (var points = new Engine.Topology.Explorer(s, ShapeKind.Vertex); points.More(); points.Next())
            {
                largest = Math.Max(largest, Engine.Topology.Brep.Tool.Tolerance(Engine.Topology.ShapeCasts.Vertex(points.Current())));
            }
        }
        return largest;
    }

    private static readonly Diagnostic Failure = Diagnostic.Error(BooleanDiagnostics.Failed, "The Boolean operation failed.");

    // The engine's BOPAlgo_AlertSolidBuilderFailed, by the alerts' own map of codes (decision 3476)
    private static readonly DiagnosticCode SolidBuilderFailed = Engine.Topology.AlertDiagnostics.CodeOf(new Engine.Booleans.AlertSolidBuilderFailed());

    extension<TShape>(TShape a) where TShape : struct, IShape<TShape>
    {
        /// <summary>The union of <paramref name="a"/> and <paramref name="b"/>.</summary>
        public Result<ShapeWithHistory<Shape>> Fuse<TOther>(TOther b, BooleanOptions? options = null,
                                                 IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Run(new EngineFuse(), [a.AsShape()], [b.AsShape()], options, progress, cancellationToken);

        /// <summary><paramref name="a"/> minus <paramref name="b"/>.</summary>
        public Result<ShapeWithHistory<Shape>> Cut<TOther>(TOther b, BooleanOptions? options = null,
                                                IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Run(new EngineCut(), [a.AsShape()], [b.AsShape()], options, progress, cancellationToken);

        /// <summary>The common part of <paramref name="a"/> and <paramref name="b"/>.</summary>
        public Result<ShapeWithHistory<Shape>> Intersect<TOther>(TOther b, BooleanOptions? options = null,
                                                   IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Run(new EngineCommon(), [a.AsShape()], [b.AsShape()], options, progress, cancellationToken);

        /// <summary>The section of <paramref name="a"/> by <paramref name="b"/>: the edges and vertices where they meet,
        /// with p-curves on both.</summary>
        public Result<ShapeWithHistory<Shape>> Section<TOther>(TOther b, BooleanOptions? options = null,
                                                    IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther> =>
            Section([a.AsShape()], [b.AsShape()], options, progress, cancellationToken);
    }

    /// <summary>The union of <paramref name="arguments"/> and <paramref name="tools"/>.</summary>
    public static Result<ShapeWithHistory<Shape>> Fuse(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Run(new EngineFuse(), arguments, tools, options, progress, cancellationToken);

    /// <summary>The union of all of <paramref name="shapes"/>, in one operation.</summary>
    /// <exception cref="ArgumentException">Fewer than two shapes.</exception>
    public static Result<ShapeWithHistory<Shape>> FuseAll(IReadOnlyList<Shape> shapes, BooleanOptions? options = null,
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
    public static Result<ShapeWithHistory<Shape>> Cut(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                           IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Run(new EngineCut(), arguments, tools, options, progress, cancellationToken);

    /// <summary>The common part of <paramref name="arguments"/> and <paramref name="tools"/>.</summary>
    public static Result<ShapeWithHistory<Shape>> Intersect(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                              IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Run(new EngineCommon(), arguments, tools, options, progress, cancellationToken);

    /// <summary>The section of <paramref name="arguments"/> by <paramref name="tools"/>.</summary>
    public static Result<ShapeWithHistory<Shape>> Section(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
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
        Result<ShapeWithHistory<Shape>> result = Run(section, arguments, tools, options with { Simplify = false }, progress, cancellationToken);
        if (options.CheckResult && result.TryGetValue(out ShapeWithHistory<Shape>? built)
            && SectionStopsShort(arguments, tools, built.Shape, options.FuzzyTolerance) is { } wrong)
        {
            return WithWarnings(Result<ShapeWithHistory<Shape>>.Invalid(built, wrong, result.Diagnostics), warnings);
        }
        // A tangential contact the intersector didn't trace, on faces that aren't elementary: proved, not suspected (decision
        // 3359); checked or not, as a section is an end result no later check sees whole
        if (result.TryGetValue(out built) && SectionContacts.Find(arguments, tools, built.Shape, options.FuzzyTolerance) is { } missed)
        {
            return WithWarnings(Result<ShapeWithHistory<Shape>>.Invalid(built, missed, result.Diagnostics), warnings);
        }
        return WithWarnings(result, warnings);
    }

    /// <summary>
    /// The operands with every mesh in them made the solid it bounds (Swarf's request 38, decision 2808), at any depth, its
    /// warnings added to <paramref name="warnings"/>; or the failure where one bounds none, with the mesh's own code.
    /// </summary>
    private static Result<ShapeWithHistory<Shape>>? MeshesAsSolids(ref IReadOnlyList<Shape> arguments, ref IReadOnlyList<Shape> tools, List<Diagnostic> warnings)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        Result<ShapeWithHistory<Shape>>? refused = null;
        IReadOnlyList<Shape> Converted(IReadOnlyList<Shape> shapes)
        {
            Shape[]? changed = null;
            for (int i = 0; i < shapes.Count && refused is null; i++)
            {
                if (shapes[i].IsDefault || !MeshParts.Of(shapes[i]).HasMesh)
                {
                    continue;
                }

                Result<Shape> solid = MeshParts.SolidOf(shapes[i]);
                if (!solid.TryGetValue(out Shape made))
                {
                    refused = Result<ShapeWithHistory<Shape>>.Failure([.. solid.Diagnostics]);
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
    private static Result<ShapeWithHistory<Shape>> WithWarnings(Result<ShapeWithHistory<Shape>> result, List<Diagnostic> warnings)
    {
        if (warnings.Count == 0)
        {
            return result;
        }

        if (result.TryGetValue(out ShapeWithHistory<Shape>? value))
        {
            return Result<ShapeWithHistory<Shape>>.Success(value, [.. warnings, .. result.Diagnostics]);
        }

        return result.TryGetInvalid(out ShapeWithHistory<Shape>? invalid)
            ? Result<ShapeWithHistory<Shape>>.Invalid(invalid, [.. warnings, .. result.Diagnostics])
            : Result<ShapeWithHistory<Shape>>.Failure([.. warnings, .. result.Diagnostics]);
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
            Engine.Topology.Exploration.MapShapesAndAncestors(input, ShapeKind.Edge, ShapeKind.Face, faces);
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
            double reach = 10 * Math.Max(Math.Max(Engine.Topology.Brep.Tool.Tolerance(Engine.Topology.ShapeCasts.Vertex(end)), fuzzyValue), global::Kerf.Geometry.Tolerances.Linear);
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
    public static Result<ShapeWithHistory<Shape>> Split(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options = null,
                                             IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Splitting(arguments, tools, options, progress, cancellationToken, turnSeams: true);

    // The split, its seams near the other side moved away first or (for the tests of the check, which need the split as OCCT
    // makes it) not
    internal static Result<ShapeWithHistory<Shape>> Splitting(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options,
                                             IProgress<double>? progress, CancellationToken cancellationToken, bool turnSeams)
    {
        KernelArgumentNullException.ThrowIfNull(tools);
        KernelArgumentNullException.ThrowIfNull(arguments);
        // A periodic face's seam that runs within a few tolerances of the other side is moved away from it first: the sliver
        // between them is narrower than a tolerance, and the pave filler can't hold it (decisions 3346 and 3350).
        // The history runs from the shapes as given, through the new seams; a bug met in the turning fails the split (review 4's S1)
        Diagnostic? fault = null;
        var turned = turnSeams ? TurnedSeams.Turn(arguments, tools, options?.FuzzyTolerance ?? 0, alongPlanes: false, out fault) : null;
        if (fault is not null)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(fault);
        }
        var splitter = new SplitterOperation();
        splitter.SetTools(List(turned?.Tools ?? tools, nameof(tools)));
        Result<ShapeWithHistory<Shape>> result = Run(splitter, turned?.Arguments ?? arguments, Unsimplified(options), progress, cancellationToken);
        if (turned is { } seamed)
        {
            result = ThroughTurning(result, seamed.History);
        }
        // A checked split's pieces of each solid are all of it, and none is two pieces left as one (decision 3344)
        if (options is not { CheckResult: false } && result.TryGetValue(out ShapeWithHistory<Shape>? built) && CheckSplit(arguments, tools, built) is { } wrong)
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(built, wrong, result.Diagnostics);
        }
        return result;
    }

    // A result made of inputs remade first, its history from the inputs as given
    private static Result<ShapeWithHistory<Shape>> ThroughTurning(Result<ShapeWithHistory<Shape>> result, ShapeHistory turning)
    {
        if (result.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            return Result<ShapeWithHistory<Shape>>.Success(new ShapeWithHistory<Shape>(built.Shape, turning.Then(built.History)), result.Diagnostics);
        }
        return result.TryGetInvalid(out ShapeWithHistory<Shape>? invalid)
            ? Result<ShapeWithHistory<Shape>>.Invalid(new ShapeWithHistory<Shape>(invalid.Shape, turning.Then(invalid.History)), [.. result.Diagnostics])
            : result;
    }

    /// <summary>
    /// The error if <paramref name="split"/>, a split of <paramref name="arguments"/> by <paramref name="tools"/>, isn't the
    /// solids divided (decisions 3344, 3347, 3348 and 3349); null otherwise. It fails where:
    /// <list type="bullet">
    /// <item>a solid's pieces, by the split's history and as they lie in the result, don't close where the split changed them
    /// (a piece missing a face), don't sum to its volume, to 2e-6 of it, or one is inside out;</item>
    /// <item>a solid of the result is no piece of a solid given, or the result holds a solid twice;</item>
    /// <item>a piece lies on both sides of a plane face of the tools that covers it, more than ten times its tolerance past the
    /// plane: two or more pieces left as one. A face covers the piece where it is a plane with no bounds, or a face of a plane
    /// (or a B-spline or other surface flat within its tolerance) of any outline that holds the piece's box seen along its
    /// normal, with no edge of it in that shadow. The piece's boundary is sampled (its vertices, fifteen points inside each
    /// edge, six by six of each face), so a small cap past the plane between the samples isn't seen;</item>
    /// <item>any other face of the tools (curved, or a plane face that doesn't cover the piece) passes through a piece uncut:
    /// the piece holds it inside as an internal face where no edge of the face comes into the piece's box, or, the piece
    /// having no internal face and no face on that face's surface, points either side of the face are both inside the piece where it is nearest the middle of
    /// the piece's box or the eight points halfway from there to its corners.</item>
    /// </list>
    /// Not judged: arguments that are meshes and solids whose volume isn't positive have no rule of volume; a face that isn't
    /// a covering plane is sampled at those nine points only, and a face whose edge comes into the piece's box may rightly
    /// end inside it, so a piece such a face passes through elsewhere is judged by the volumes only, and a piece lost to
    /// under 2e-6 of its solid isn't seen. <see cref="Split"/> checks this itself unless
    /// <see cref="BooleanOptions.CheckResult"/> is off; this is for a caller that makes its own split, as Kerf.Modeling does. It
    /// isn't part of <see cref="BooleanVolumes"/>' check, as that is by <see cref="BooleanKind"/>, which has no split, and
    /// takes no history.
    /// </summary>
    public static Diagnostic? CheckSplit(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, ShapeWithHistory<Shape> split)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        KernelArgumentNullException.ThrowIfNull(split);
        // An expected failure on the way (a volume that couldn't be confirmed) is the verdict, an error (decision 3008)
        return ExpectedFailures.Verdict((arguments, tools, split), static a => SplitPieces.Check(a.arguments, a.tools, a.split));
    }

    // Split and Partition keep their pieces apart: OCCT's SimplifyResult unifies same-domain faces and edges, which joins the
    // pieces of a face split by edges lying in it into the face again, and a partition of overlapping faces into one (a plane
    // face split by a frame and a line across it came back whole, a success; native OCCT does the same after SimplifyResult;
    // decision 2473)
    private static BooleanOptions Unsimplified(BooleanOptions? options) =>
        options is { Simplify: false } ? options : (options ?? BooleanOptions.Default) with { Simplify = false };

    /// <summary>All of <paramref name="shapes"/> split by each other (OCCT's General Fuse): every piece, shared where
    /// they meet. Never simplified, whatever <see cref="BooleanOptions.Simplify"/> says: unifying would join the pieces again.</summary>
    public static Result<ShapeWithHistory<Shape>> Partition(IReadOnlyList<Shape> shapes, BooleanOptions? options = null,
                                                 IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        InexactFits.Watched(() => PartitionWatched(shapes, options, progress, cancellationToken));

    private static Result<ShapeWithHistory<Shape>> PartitionWatched(IReadOnlyList<Shape> shapes, BooleanOptions? options = null,
                                                 IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        options = Unsimplified(options);
        Result<ShapeWithHistory<Shape>> result = Run(new BuilderAlgo(), shapes, options, progress, cancellationToken);
        if (options is { CheckResult: false })
        {
            return result;
        }
        // One that lost an edge where faces cross is proved wrong, and made again as one whose crossing stops short is; each
        // is put to the same check of its crossings as it is made (decision 84802). Any other failure stands
        bool lost = result.Error?.Code == BooleanDiagnostics.SectionEdgeLost;
        if (!(lost ? result.TryGetInvalid(out ShapeWithHistory<Shape>? built) : result.TryGetValue(out built)))
        {
            return result;
        }

        // Every piece of every shape is in a partition, so where two faces cross, the edge between them ends on an edge of one
        // of them or on another crossing, at a vertex other edges use. A result with more ends of edges that go nowhere than
        // its shapes had has a crossing that stopped short, and faces it should have split left whole: OCCT #905's sheets
        // through a disc, one solid for two and a success, where one crossing ends 3.1e-5 from the next with vertices of 5e-6
        // (decision 2300). Made again with a fuzzy value as a Boolean proved wrong is, and a failure if that has them too.
        int ends = shapes.Sum(FreeEnds);
        if (!lost && FreeEnds(built!.Shape) <= ends)
        {
            return result;
        }

        options ??= BooleanOptions.Default;
        var analysis = new ShapeToleranceAnalysis();
        double tolerance = shapes.Max(s => analysis.Tolerance(s, 1));
        double size = shapes.Max(static s => s.BoundsOrThrow(optimal: false) is { IsEmpty: false } box ? box.Minimum.DistanceTo(box.Maximum) : 0);
        foreach (double times in FuzzyOfTolerance)
        {
            double fuzzy = times * tolerance;
            // Of one that lost an edge, the first value only: at the second, rods as thick as the tube of the ring they pass
            // through keep two of their pieces as one solid, joined where they touch by a neck no wider than the value
            if (!(fuzzy > options.FuzzyTolerance) || (times > FuzzyOfTolerance[0] && (lost || !(fuzzy <= FuzzyOfSize * size))))
            {
                continue;
            }

            Result<ShapeWithHistory<Shape>> again = Run(new BuilderAlgo(), shapes, options with { FuzzyTolerance = fuzzy }, null, cancellationToken);
            if (again.TryGetValue(out ShapeWithHistory<Shape>? other) && FreeEnds(other.Shape) <= ends)
            {
                string value = fuzzy.ToString("G3", System.Globalization.CultureInfo.InvariantCulture);
                return Result<ShapeWithHistory<Shape>>.Success(other, [.. again.Diagnostics,
                    Diagnostic.Warning(BooleanDiagnostics.RetriedWithFuzzyTolerance, $"The first attempt at this partition {(lost ? "lost an edge where two faces cross" : "left a crossing of two faces short of where it should end")}, and this one was made with a fuzzy value of {value}.")]);
            }
        }

        return lost ? result : Result<ShapeWithHistory<Shape>>.Invalid(built!, Diagnostic.Error(DiagnosticCode.InvalidResult,
            "The partition has an edge where two faces cross that stops short of the edge it should end on, so faces it should have split are whole; a fuzzy value didn't mend it."),
            result.Diagnostics);
    }

    // The vertices of a shape that one edge alone uses, and once: the ends of edges that go nowhere
    private static int FreeEnds(Shape shape) => FreeEndVertices(shape).Count;

    private static List<Shape> FreeEndVertices(Shape shape)
    {
        var uses = new Dictionary<Shape, int>(Engine.Topology.ShapeHasher.Instance);
        var edges = new HashSet<Shape>(Engine.Topology.ShapeHasher.Instance);
        for (var edge = new Engine.Topology.Explorer(shape, ShapeKind.Edge); edge.More(); edge.Next())
        {
            if (!edges.Add(edge.Current()))
            {
                continue;
            }
            for (var vertex = new Engine.Topology.Explorer(edge.Current(), ShapeKind.Vertex); vertex.More(); vertex.Next())
            {
                uses[vertex.Current()] = uses.GetValueOrDefault(vertex.Current()) + 1;
            }
        }
        return [.. uses.Where(static use => use.Value == 1).Select(static use => use.Key)];
    }

    private static Result<ShapeWithHistory<Shape>> Run(BooleanOperation operation, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                            BooleanOptions? options, IProgress<double>? progress, CancellationToken cancellationToken)
    {
        KernelArgumentNullException.ThrowIfNull(tools);
        var warnings = new List<Diagnostic>();
        if (MeshesAsSolids(ref arguments, ref tools, warnings) is { } refused)
        {
            return refused;
        }

        // The volumes' check and the closing of gaps run inside the Boolean's scope: watched too (decision 2990); so does the
        // check of the tolerance's growth, which bounds the result's faces (A1b-K review 1, decision 3010)
        Result<ShapeWithHistory<Shape>> made = InexactFits.Watched(() =>
        {
            Result<ShapeWithHistory<Shape>> solids = Judged(RuleOf(operation), arguments, tools, options, cancellationToken,
                () => RunSolids(operation, arguments, tools, options, progress, cancellationToken));
            // An input loose beside the solids, which the check can't see past, says so, checked or not (decision 3147)
            if (BooleanVolumes.LooseInput(arguments, tools) is { } loose)
            {
                warnings.Add(loose);
            }
            // A checked Boolean says where its result's tolerance grew far past its inputs' (decision 2955)
            if (options is not { CheckResult: false } && RuleOf(operation) is not null && solids.TryGetValue(out ShapeWithHistory<Shape>? built)
                && BooleanVolumes.ToleranceGrowth(arguments, tools, built.Shape) is { } grown)
            {
                warnings.Add(grown);
            }
            return solids;
        });
        return WithWarnings(made, warnings);
    }

    private static Result<ShapeWithHistory<Shape>> RunSolids(BooleanOperation operation, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                  BooleanOptions? options, IProgress<double>? progress, CancellationToken cancellationToken)
    {
        // A periodic face's seam that runs within a few tolerances along a plane face of the other inputs is moved away from it
        // first, as a split's is: the sliver between them is narrower than a tolerance, and a cut, common or fuse by a box
        // whose face is 1e-4 rad from a torus's seam lost it, wrong by the sliver and within the check's band. Only along
        // planes: near curved faces (spheres a hair apart, crossing cylinders of one radius) the turning made again of decision
        // 2820 judges, and moved first they came out wrong or changed (decision 3351). The check and the ways
        // made again work from the inputs as given; the history runs from them, through the new seams. A bug met in the turning
        // fails the operation: made as given it can be wrong, and nothing would judge it (review 4's S1)
        Diagnostic? fault = null;
        var seamsMoved = RuleOf(operation) is not null ? TurnedSeams.Turn(arguments, tools, options?.FuzzyTolerance ?? 0, alongPlanes: true, out fault) : null;
        if (fault is not null)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(fault);
        }
        operation.SetTools(List(seamsMoved?.Tools ?? tools, nameof(tools)));
        Result<ShapeWithHistory<Shape>> result = Run((BuilderAlgo)operation, seamsMoved?.Arguments ?? arguments, options, progress, cancellationToken);
        if (seamsMoved is { } seamed)
        {
            result = ThroughTurning(result, seamed.History);
        }
        if (result.IsFailure && result.Error?.Code == MeasurementDiagnostics.ClassificationUnknown)
        {
            // With valid inputs the point failed for how the intersections came out, so it is made again as below (decision 87405)
            Result<ShapeWithHistory<Shape>> undecided = NamingInvalidInputs(result, arguments, tools);
            return undecided.Diagnostics.Length == result.Diagnostics.Length && options is not { CheckResult: false } && RuleOf(operation) is { } unplaced
                   && Again(unplaced, arguments, tools, options, cancellationToken) is { } placed
                ? ClosedAtTheSource(unplaced, arguments, tools, options, placed, cancellationToken)
                : undecided;
        }
        // A solid builder that lost faces (decision 3476) failed for how the intersections came out, so it is made again the
        // ways a result proved wrong is, and fails as it did if none of them is right
        if (result.IsFailure && result.Error?.Code == SolidBuilderFailed && options is not { CheckResult: false } && RuleOf(operation) is { } lost
            && Again(lost, arguments, tools, options, cancellationToken) is { } rebuilt)
        {
            return ClosedAtTheSource(lost, arguments, tools, options, rebuilt, cancellationToken);
        }

        // A fuse holds all of what it was given, so an empty one is wrong whatever the check says of it: OCCT #1567, where a
        // sphere touches a torus along a circle, reports success with nothing (decision 1818)
        if (operation is EngineFuse && result.TryGetValue(out ShapeWithHistory<Shape>? built) && !built.Shape.Children.Any()
            && arguments.Concat(tools).Any(s => s.Children.Any()))
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(built, Diagnostic.Error(DiagnosticCode.InvalidResult, "The fuse of these shapes came out empty."),
                                                result.Diagnostics);
        }
        if (options is not { CheckResult: false } && result.TryGetValue(out built) && RuleOf(operation) is { } rule
            && BooleanVolumes.Check(rule, arguments, tools, built.Shape, options?.FuzzyTolerance ?? 0) is { } wrong)
        {
            return Again(rule, arguments, tools, options, cancellationToken, built.Shape) is { } again
                ? ClosedAtTheSource(rule, arguments, tools, options, again, cancellationToken)
                : Result<ShapeWithHistory<Shape>>.Invalid(built, wrong, result.Diagnostics);
        }
        // An invalid result is made again as one proved wrong is, and fails as it did if none of those ways mends it: equal
        // cylinders of radius 50000, the tool's axis in the other's end plane 3e-4 past crossing its axis, whose cut has a wire
        // that crosses itself, and is valid and right made the other way round (decision 2366)
        if (options is not { CheckResult: false } && result.TryGetInvalid(out ShapeWithHistory<Shape>? invalidMade) && RuleOf(operation) is { } unmade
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
        // Or one too loose for the check to see what is under its edges and vertices (decision 87403)
        if (options is not { CheckResult: false } && RuleOf(operation) is { } unseen && result.TryGetValue(out built)
            && Tighter(unseen, arguments, tools, built.Shape, options, cancellationToken) is { } tight)
        {
            if (KeptSaying(tight) is not { } said)
            {
                return tight;
            }
            result = result.WithWarning(said);
        }
        return RuleOf(operation) is { } made ? ClosedAtTheSource(made, arguments, tools, options, result, cancellationToken) : result;
    }

    // Kerf (decision 2942): a Boolean that failed as a point couldn't be decided says which of its inputs isn't valid, if one
    // isn't, with the first of its problems: an invalid input (a face reaching far beyond the rest) is the usual cause, and
    // validating inputs before every Boolean would cost every Boolean, so they are validated only on this failure
    private static Result<ShapeWithHistory<Shape>> NamingInvalidInputs(Result<ShapeWithHistory<Shape>> failed, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools)
    {
        var said = new List<Diagnostic>();
        foreach (var (shapes, kind) in new[] { (arguments, "object"), (tools, "tool") })
        {
            for (int i = 0; i < shapes.Count; i++)
            {
                if (shapes[i].IsDefault || shapes[i].Validate() is not { IsValid: false } report || report.Problems.IsDefaultOrEmpty)
                {
                    continue;
                }

                ShapeProblem first = report.Problems[0];
                said.Add(Diagnostic.Error(first.Code, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The Boolean's {kind} {i + 1} isn't valid, which may be why the point couldn't be decided: {first.Message}")).WithShapes(shapes[i]));
            }
        }

        return said.Count == 0 ? failed : Result<ShapeWithHistory<Shape>>.Failure([.. failed.Diagnostics, .. said]);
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
    private static Result<ShapeWithHistory<Shape>> ClosedAtTheSource(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                          BooleanOptions? options, Result<ShapeWithHistory<Shape>> first, CancellationToken cancellationToken)
    {
        // One made with its spheres turned was closed so on the inputs turned, as its intersections are theirs (decision 2820)
        if (!first.TryGetValue(out ShapeWithHistory<Shape>? built) || built is null || first.Diagnostics.Any(static d => d.Code == BooleanDiagnostics.RetriedWithSpheresTurned))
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
        Result<ShapeWithHistory<Shape>> best = first;
        int gaps = open;
        // Whether one was kept, and whether one that left fewer gaps was turned away: not valid, or not passing the check, or
        // without the first's volume or area
        bool remade = false, refused = false;
        bool otherWayRound = arguments.Count == 1 && tools.Count == 1 && first.Diagnostics.Any(static d => d.Code == BooleanDiagnostics.RetriedWithInputsSwapped);
        double before = double.NaN, areaBefore = double.NaN;
        foreach ((double Apart, bool Touches, bool SmallPieces) way in WaysApart)
        {
            Result<ShapeWithHistory<Shape>> result = MadeApart(rule, arguments, tools, options, way, otherWayRound, cancellationToken);
            if (!result.TryGetValue(out ShapeWithHistory<Shape>? closed) || closed is null || !closed.Shape.Children.Any())
            {
                continue;
            }

            int left = Gaps(closed.Shape);
            if (left >= open)
            {
                continue;
            }
            if ((options is { CheckResult: false } && !closed.Shape.Validate().IsValid)
                || BooleanVolumes.CheckAgain(rule, arguments, tools, closed.Shape, options?.FuzzyTolerance ?? 0) is not null
                || Unproved(rule, arguments, tools, closed.Shape))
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
                    ? Result<ShapeWithHistory<Shape>>.Success(closed, [.. result.Diagnostics, .. first.Diagnostics.Where(static d => d.Code == BooleanDiagnostics.RetriedWithInputsSwapped)])
                    : first.Diagnostics.Any(static d => d.Code == BooleanDiagnostics.RetriedWithFuzzyTolerance || d.Code == BooleanDiagnostics.RetriedWithSeparateCrossingVertices)
                        ? Result<ShapeWithHistory<Shape>>.Success(closed, [.. result.Diagnostics,
                            Diagnostic.Warning(BooleanDiagnostics.RetriedWithSeparateCrossingVertices, "The first attempt at this Boolean was wrong, and this one was made with each crossing near a vertex given a vertex of its own.")])
                        : result, left);
                remade = true;
                if (left <= given)
                {
                    break;
                }
            }
        }
        // Kerf (decision 3022, the owner's perf decision 5): it says so, as this is slow, and its author may want to know why
        if (!best.TryGetValue(out ShapeWithHistory<Shape>? kept) || kept is null)
        {
            return best;
        }
        // A way kept whose gaps left are each within a tenth of its vertex's tolerance, and which is valid to the exact check, is
        // vouched for (decision 3365): it has passed every check one with none passes, its measures close each gap (decision
        // 2257), and no edge is further from its faces than its tolerance. Said by its own value; exact keeps decision 3088's
        // meaning, no gap at all. The exact check runs only here, on a way kept with gaps all within tolerance
        bool within = remade && open > 0 && GapsWithinTolerance(kept.Shape) && kept.Shape.Validate(ExactlyChecked).IsValid;
        return Result<ShapeWithHistory<Shape>>.Success(kept, [.. best.Diagnostics, MadeAgainSaid(gaps, given, open, remade, refused, within)]);
    }

    /// <summary>
    /// The warning <c>boolean.made-again-closed</c> of a result <see cref="ClosedAtTheSource"/> made again: the first result's
    /// <paramref name="gaps"/>, its inputs' (<paramref name="given"/>), the result's (<paramref name="left"/>), and whether a way
    /// was kept (<paramref name="remade"/>) or one that left fewer was turned away (<paramref name="refused"/>). Its values say
    /// what the words do, for a program (decision 3088): <c>exact</c> is 1 only where a way was kept and its faces have no
    /// gap at all, as a count equal to the inputs' can't tell their gaps from new ones; <c>gaps-left-within-tolerance</c> equals
    /// <c>gaps-left</c> where <paramref name="within"/> vouches for the gaps left (decision 3365). It is an info
    /// (<see cref="Severity.Info"/>, decisions 3371 and 3373) where <c>exact</c> is 1, or where gaps are left and every one
    /// is within tolerance: the result is as sure as one never made again, or its gaps close inside their vertices with a
    /// margin of ten and it passes the exact check, so nothing needs attention but that it was slow; else a warning.
    /// </summary>
    internal static Diagnostic MadeAgainSaid(int gaps, int given, int left, bool remade, bool refused, bool within = false)
    {
        int exact = remade && left == 0 ? 1 : 0, leftWithin = within ? left : 0;
        // The owner's rule (decision 3373), on the values a program reads: exact, or gaps left and all of them vouched for
        bool info = exact == 1 || (left > 0 && leftWithin == left);
        return (info ? Diagnostic.Info : (Func<DiagnosticCode, string, Diagnostic>)Diagnostic.Warning)(BooleanDiagnostics.MadeAgainClosed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"The first result had {Count(gaps, "gap")} in its faces' boundaries inside a vertex's tolerance, where its inputs had {given}, so it was made again with its crossings held apart, up to four ways, each checked and measured, which is slow; {(remade ? $"one of those ways left {left}, was valid, passed the check and had the first's volume and area, and is the result" : refused ? "a way that left fewer wasn't valid, failed the check or hadn't the first's volume or area, so the first stands" : "none of those ways left fewer, so the first stands")}. A face crossed almost tangentially, as a thin feature grazing a curved face, is the usual cause."))
            .WithValue("exact", exact).WithValue("gaps", gaps).WithValue("input-gaps", given).WithValue("gaps-left", left)
            .WithValue("gaps-left-within-tolerance", leftWithin);
    }

    // The exact check a way kept with its gaps within tolerance passes to be vouched for (decision 3365)
    private static readonly ValidationOptions ExactlyChecked = new() { Exact = true };

    // The shortest gap the made-again path counts (GapClosures.Of's default: the model's precision), one value for the count
    // of gaps and for the reading of those left (decision 3365), so the two read the same gaps
    private const double SmallestGapCounted = double.NaN;

    /// <summary>
    /// Whether every gap <paramref name="shape"/>'s faces have left (<see cref="GapClosures"/>) is no longer than a tenth of
    /// its vertex's tolerance (decision 3365): the two curves on the face end inside that vertex with a margin of ten, so the
    /// boundary is closed as the tolerance it already has says, and its measures, which close each gap, read it so.
    /// </summary>
    private static bool GapsWithinTolerance(Shape shape)
    {
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            if (GapClosures.Of(face, SmallestGapCounted) is not { } arcs)
            {
                continue;
            }
            var surface = new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(face, false);
            foreach (Edge arc in arcs)
            {
                if (Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(arc, face, out double first, out double last) is not { } curve)
                {
                    return false;
                }
                Kerf.Geometry.Point2D a = curve.Value(first), b = curve.Value(last);
                if (!(surface.Value(a.X, a.Y).DistanceTo(surface.Value(b.X, b.Y)) <= 0.1 * Kerf.Engine.Topology.Brep.Tool.Tolerance(arc)))
                {
                    return false;
                }
            }
        }
        return true;
    }

    private static readonly MassOptions SameVolumeMeasured = new() { Tolerance = 1e-8 };

    // "1 gap", "4 gaps"
    private static string Count(int n, string what) => string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{n} {what}{(n == 1 ? "" : "s")}");

    // The gaps the faces' boundaries have in their parameters inside a vertex's tolerance
    private static int Gaps(Shape shape)
    {
        int gaps = 0;
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            gaps += GapClosures.Of(ShapeCasts.Face(faces.Current()), SmallestGapCounted)?.Count ?? 0;
        }
        return gaps;
    }

    /// <summary>
    /// A common, cut or fuse whose result <see cref="BooleanVolumes.Check"/> proved wrong, or which is invalid, made again as
    /// the checked Booleans do: with its two inputs the other way round (<c>boolean.retried-with-inputs-swapped</c>), then with a fuzzy
    /// value of ten times their largest tolerance and of a thousand times it (<c>boolean.retried-with-fuzzy-tolerance</c>), the second only up
    /// to a hundred-thousandth of the largest input's size, then with each crossing near a vertex given a vertex of its own
    /// (<c>boolean.retried-with-separate-crossing-vertices</c>), kept where two ways of that agree. The first that passes the same check, at the fuzzy
    /// value asked for, with the warning; a failure, <c>boolean.failed</c>, if none does. For a caller that leaves out
    /// <see cref="BooleanOptions.CheckResult"/> and checks a later step of its own (Kerf.Modeling, after its clean).
    /// </summary>
    public static Result<ShapeWithHistory<Shape>> RetryWithVolumeCheck(BooleanKind kind, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                             BooleanOptions? options = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        KernelArgumentNullException.ThrowIfNull(tools);
        return InexactFits.Watched(() => Judged(kind, arguments, tools, options, cancellationToken,
            () => Again(kind, arguments, tools, options, cancellationToken) is { } again
                ? ClosedAtTheSource(kind, arguments, tools, options, again, cancellationToken)
                : Result<ShapeWithHistory<Shape>>.Failure(Diagnostic.Error(BooleanDiagnostics.Failed,
                                                                "This Boolean was wrong, and wrong again made the other way round and with fuzzy values."))));
    }

    // The one way out of every common, cut and fuse, made once and again, and of the retries a caller asks for by themselves
    // (decision 86705). Where any attempt on the way was stopped or refused for a curve that ran away, or poles that only came
    // near were turned, the result is one that Booleans of these shapes never came to before, so it is given only if it's
    // proved: with no tolerance grown so far that it could hide a part of it, and right at points. One that isn't is made again,
    // and is invalid if that fails. Every scope a Boolean's attempts and checks share is opened here, so that no way misses it.
    // kept: what the caller keeps where nothing is made, judged in its place
    private static Result<ShapeWithHistory<Shape>> Judged(BooleanKind? rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                          BooleanOptions? options, CancellationToken cancellationToken,
                                                          Func<Result<ShapeWithHistory<Shape>>> make, Shape? kept = null)
    {
        using ParallelVolumes.Scope parallel = ParallelVolumes.Enter(options?.ParallelVolumes);
        // The checks and the attempts made again obey the operation's token, as the Boolean itself does (decision 1855)
        using Cancellation.Scope cancel = Cancellation.Enter(Cancellation.Effective(cancellationToken));
        // The checks of all the attempts share their faces' work (decision 3124)
        using BooleanChecks.Scope checks = BooleanChecks.Use();
        using RunawayCurves.Scope runaways = RunawayCurves.Use();
        Result<ShapeWithHistory<Shape>> result = make();
        // A split, a section or a partition has no such proof: an attempt at one that met such a curve failed (see Run)
        if (!RunawayCurves.Doubted || rule is not { } asked)
        {
            return result;
        }
        if (!result.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            return kept is { } first && !result.TryGetInvalid(out _) && !result.Diagnostics.Any(TurnedSeams.IsFault) && Unproved(asked, arguments, tools, first)
                ? Result<ShapeWithHistory<Shape>>.Invalid(new ShapeWithHistory<Shape>(first, ShapeHistory.Empty), ProvedByNothing)
                : result;
        }
        if (Unproved(asked, arguments, tools, built.Shape))
        {
            Result<ShapeWithHistory<Shape>>? again = Again(asked, arguments, tools, (options ?? BooleanOptions.Default) with { CheckResult = true }, cancellationToken);
            if (again is not { } mended || !mended.TryGetValue(out ShapeWithHistory<Shape>? remade) || Unproved(asked, arguments, tools, remade.Shape))
            {
                return Result<ShapeWithHistory<Shape>>.Invalid(built, ProvedByNothing, result.Diagnostics);
            }
            result = mended;
        }
        return RunawayCurves.Met
            ? result.WithWarning(Diagnostic.Warning(BooleanDiagnostics.CurveRanAway,
                  "An attempt at this Boolean met a curve that runs round a surface many times over, and was stopped. The result was made without it, and is right at every point asked."))
            : result;
    }

    // Whether a result needs the proof (see Judged) and doesn't pass it. Asked of each way of making a Boolean again too, so that
    // the next is tried
    private static bool Unproved(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result) =>
        RunawayCurves.Doubted && !Proved(rule, arguments, tools, result, out _);

    // Whether points prove a result, no tolerance of it grown so far that they couldn't see what it hides
    private static bool Proved(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, out bool tooThin)
    {
        bool thin = false;
        bool proved = RunawayCurves.IsProved(result, () => !TooLoose(arguments, tools, result) && PointProof.Holds(rule, arguments, tools, result, out thin));
        tooThin = thin;
        return proved;
    }

    private static Diagnostic ProvedByNothing => Diagnostic.Error(DiagnosticCode.InvalidResult,
        "An attempt at this Boolean met a curve that runs round a surface many times over, and the result made without it couldn't be proved right: it differs from the inputs at a point, or a tolerance of it has grown enough to hide a part of them.");

    // The ways of making again a Boolean proved wrong, in turn: the first that passes, or null
    private static Result<ShapeWithHistory<Shape>>? Again(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                               BooleanOptions? options, CancellationToken cancellationToken, Shape? first = null)
    {
        Result<ShapeWithHistory<Shape>>? again = FirstRight(rule, arguments, tools, options, cancellationToken, first);
        // Right by the check, but too loose for it to see what is under its edges and vertices (decision 87403)
        if (again is not { } passed || !passed.TryGetValue(out ShapeWithHistory<Shape>? loose)
            || Tighter(rule, arguments, tools, loose.Shape, options, cancellationToken) is not { } tight)
        {
            return again;
        }
        if (KeptSaying(tight) is { } said)
        {
            return passed.WithWarning(said);
        }
        // One that points say is wrong is none at all: the first attempt's failure stands
        return tight.TryGetInvalid(out _) ? (Result<ShapeWithHistory<Shape>>?)null : tight;
    }

    private static Result<ShapeWithHistory<Shape>>? FirstRight(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                    BooleanOptions? options, CancellationToken cancellationToken, Shape? first) =>
        WithSpheresTurned(rule, arguments, tools, options, cancellationToken, first: first)
        ?? OtherWayRound(rule, arguments, tools, options, cancellationToken) ?? WithFuzzyValue(rule, arguments, tools, options, cancellationToken)
        ?? WithCrossingsApart(rule, arguments, tools, options, cancellationToken)
        ?? WithSpheresTurned(rule, arguments, tools, options, cancellationToken, first: first, reach: TurnedSpheres.Nearby)
        ?? InTurn(rule, arguments, tools, options, cancellationToken) ?? WithSeamsTurned(rule, arguments, tools, options, cancellationToken);

    // A Boolean made with the inputs' spheres turned, where a pole of one lies on the other inputs within ten times their
    // tolerances (decision 2820), kept if it's valid, passes the same check against the inputs as given, no edge's or vertex's
    // tolerance, approximated edges' too, grew past the margin of tolerance (OCCT #245's sphere, its seam in a flat face, cut right
    // so had a section approximated to 1.75e-3, where the fuzzy way keeps 5e-6), and, standing in for a result right only to its grown tolerance, its
    // volume is that one's to within what that tolerance over its faces holds; its history from the inputs as given, through the
    // turning. It costs a look at the poles of the inputs' spheres, and a Boolean only where one lies on the other inputs
    // The last of the ways turns poles that only come near the other inputs too, within a reach (decision 86703). No first result
    // vouches for its vertices, which may be as loose as its edges, whose own bounds stand, and it is asked for at points too, as the Boolean it is compared with would lose the same crossing
    private static Result<ShapeWithHistory<Shape>>? WithSpheresTurned(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                           BooleanOptions? options, CancellationToken cancellationToken, Shape? grown = null, Shape? first = null, double reach = 0)
    {
        // The last way is only kept where it's proved for these very inputs, so it isn't tried where it can't be (decision 86703)
        if (reach > 0 && !PointProof.Covers(arguments, tools))
        {
            return null;
        }
        // A bug met in the turning fails the Boolean, as the seams' turning does (review 4's S1)
        var spheresTurned = TurnedSpheres.Turn(arguments, tools, options?.FuzzyTolerance ?? 0, out Diagnostic? fault, reach);
        if (fault is not null)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(fault);
        }
        return spheresTurned is not { } turned ? null : MadeTurned(rule, arguments, tools, turned, options, cancellationToken, grown, first, proved: reach > 0, SpheresTurned, out _);
    }

    private static readonly Diagnostic SpheresTurned =
        Diagnostic.Warning(BooleanDiagnostics.RetriedWithSpheresTurned, "This Boolean was made with its inputs' spheres turned, their poles and seams away from where the inputs cross: made as given, it was wrong, or its tolerance grew over a pole. Its spherical faces have new seams and poles, so edges and vertices on them differ from the inputs': an edge may be split where a new seam crosses it.");

    // A Boolean of the inputs turned, spheres or seams, kept if it is valid, right by the inputs as given, no looser than allowed
    // and agrees with another of the same; with proved, by the points too
    private static Result<ShapeWithHistory<Shape>>? MadeTurned(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                    (Shape[] Arguments, Shape[] Tools, ShapeHistory History) turned, BooleanOptions? options,
                                                    CancellationToken cancellationToken, Shape? grown, Shape? first, bool proved, Diagnostic said, out bool tooThin)
    {
        tooThin = false;
        BooleanOperation again = rule switch
        {
            BooleanKind.Intersect => new EngineCommon(),
            BooleanKind.Fuse => new EngineFuse(),
            _ => new EngineCut(),
        };
        again.SetTools(List(turned.Tools, nameof(tools)));
        // Closed at the source on the inputs turned, which are the same solids, its gaps in crossings brought to one vertex made
        // again the ways a result made as given is
        Result<ShapeWithHistory<Shape>> result = ClosedAtTheSource(rule, turned.Arguments, turned.Tools, options,
                                                        Run((BuilderAlgo)again, turned.Arguments, options, null, cancellationToken), cancellationToken);
        if (!result.TryGetValue(out ShapeWithHistory<Shape>? built) || built is null || !built.Shape.Children.Any()
            || (options is { CheckResult: false } && !built.Shape.Validate().IsValid)
            || (proved ? TooLoose(arguments, tools, built.Shape) : Grown(arguments, tools, built.Shape, Vertices(grown ?? first)))
            || (grown is { } grownFirst && !WithinTolerance(grownFirst, built.Shape))
            || !Consistent(rule, turned.Arguments, turned.Tools, built.Shape, options, cancellationToken, always: proved)
            || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options?.FuzzyTolerance ?? 0) is not null
            || (proved ? !Proved(rule, arguments, tools, built.Shape, out tooThin) : Unproved(rule, arguments, tools, built.Shape)))
        {
            return null;
        }
        // It stands in for a wrong result where none did before, so whatever is made of it is to be proved too (decision 86703);
        // said only of one that is kept, as the ways after this one, and a loose result that stands, need no proof for its sake
        if (proved)
        {
            RunawayCurves.Doubt();
        }
        return Result<ShapeWithHistory<Shape>>.Success(new ShapeWithHistory<Shape>(built.Shape, turned.History.Then(built.History)), [.. result.Diagnostics, said]);
    }

    // Whether a result made with the spheres turned agrees with another Boolean of the same turned inputs, by their volumes (a
    // union and a difference from the common, a common from the difference), to a tenth of what the inputs' tolerance over
    // their faces holds (decision 2820): the two share their intersections, and right they agree far closer (spheres 1e-5 apart
    // to 1e-11). A ball in a torus's tube 1e-5 off its circle, turned, was cut right and fused 60% of the difference out. One
    // more Boolean, only where a turned result is about to be kept; one of several on a side isn't asked
    // The last way's (always) is asked with several on a side too, no two of which meet (PointProof.Covers), so their volumes are
    // summed (decision 86703)
    // Made the other way round (swapped), the other Boolean is too, as its intersections are what the result's were (decision 3477)
    private static bool Consistent(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result,
                                   BooleanOptions? options, CancellationToken cancellationToken, bool swapped = false, bool always = false)
    {
        if (!always && (arguments.Count != 1 || tools.Count != 1))
        {
            return true;
        }
        BooleanOperation other = rule == BooleanKind.Intersect ? new EngineCut() : new EngineCommon();
        if (swapped && rule == BooleanKind.Intersect)
        {
            other.SetOperation(Engine.Booleans.Operation.CUT21);
        }
        other.SetTools(List(swapped ? arguments : tools, nameof(tools)));
        Result<ShapeWithHistory<Shape>> made = Run((BuilderAlgo)other, swapped ? tools : arguments, (options ?? BooleanOptions.Default) with { CheckResult = false }, null, cancellationToken);
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? built) || built is null)
        {
            return false;
        }
        double a = arguments.Sum(BooleanVolumes.VolumeOf), b = tools.Sum(BooleanVolumes.VolumeOf);
        double r = MeasureOperations.VolumeOrNaN(result, SameVolumeMeasured);
        double o = built.Shape.Children.Any() ? MeasureOperations.VolumeOrNaN(built.Shape, SameVolumeMeasured) : 0;
        double expected = rule == BooleanKind.Fuse ? a + b - o : a - o;
        // Made with a fuzzy value, the two agree to what it moves over their faces (decision 3477: bug25983_1's fuse and common
        // at 6.9e-4, its faces stating 1e-7, agree to 4e-4 of 268 of area)
        double band = Math.Max(Math.Max(BooleanVolumes.LargestTolerance(arguments, tools, null), options?.FuzzyTolerance ?? 0), Kerf.Geometry.Tolerances.Linear)
                      * arguments.Concat(tools).Sum(static s => MeasureOperations.AreaOrNaN(s, SameVolumeMeasured));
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
    internal static readonly (double Apart, bool Touches, bool SmallPieces)[] WaysApart =
        [(CrossingsApart, true, false), (CrossingsApart, false, false), (double.PositiveInfinity, false, false), (double.PositiveInfinity, false, true)];

    // A Boolean made with its crossings held apart one of those ways; with its inputs the other way round where the result
    // it's to stand in for was made so, as the intersections depend on the order (decision 2365)
    internal static Result<ShapeWithHistory<Shape>> MadeApart(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options,
                                                  (double Apart, bool Touches, bool SmallPieces) way, bool otherWayRound, CancellationToken cancellationToken)
    {
        BooleanOperation again = rule switch
        {
            BooleanKind.Intersect => new EngineCommon(),
            BooleanKind.Fuse => new EngineFuse(),
            _ => new EngineCut(),
        };
        if (otherWayRound && rule == BooleanKind.Cut)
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
    private static Result<ShapeWithHistory<Shape>>? WithCrossingsApart(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                            BooleanOptions? options, CancellationToken cancellationToken)
    {
        var made = new List<(Result<ShapeWithHistory<Shape>> Result, double Volume, double Area)>(WaysApart.Length);
        // Not the last of the ways, which is the third again wherever no piece is too small to keep, and would agree with it
        foreach ((double Apart, bool Touches, bool SmallPieces) way in WaysApart.AsSpan(0, 3))
        {
            Result<ShapeWithHistory<Shape>> result = MadeApart(rule, arguments, tools, options, way, false, cancellationToken);
            if (!result.TryGetValue(out ShapeWithHistory<Shape>? built) || built is null || !built.Shape.Children.Any()
                || (options is { CheckResult: false } && !built.Shape.Validate().IsValid)
                || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options?.FuzzyTolerance ?? 0) is not null
                || Unproved(rule, arguments, tools, built.Shape))
            {
                continue;
            }

            // NaN where unconfirmed, which matches nothing (decision 2460)
            double volume = MeasureOperations.VolumeOrNaN(built.Shape, SameVolumeMeasured), area = MeasureOperations.AreaOrNaN(built.Shape, SameVolumeMeasured);
            foreach ((Result<ShapeWithHistory<Shape>> other, double otherVolume, double otherArea) in made)
            {
                if (Math.Abs(volume - otherVolume) <= SameVolume * Math.Max(Math.Abs(volume), Math.Abs(otherVolume))
                    && Math.Abs(area - otherArea) <= SameVolume * Math.Max(Math.Abs(area), Math.Abs(otherArea)))
                {
                    // The earlier of the two, as a result open inside a vertex is made these ways in this order
                    return Result<ShapeWithHistory<Shape>>.Success(other.Value, [.. other.Diagnostics,
                        Diagnostic.Warning(BooleanDiagnostics.RetriedWithSeparateCrossingVertices, "The first attempt at this Boolean was wrong, and this one was made with each crossing near a vertex given a vertex of its own.")]);
                }
            }
            made.Add((result, volume, area));
        }
        return null;
    }

    // A Boolean proved wrong is tried with its two inputs the other way round, as the intersections depend on the order, and it's
    // kept if that passes the same check: OCCT #1643's lofts give an empty common one way and the right one the other, for a reason
    // not found (decision 1937). It costs a second Boolean, only on a result that would have failed.
    private static Result<ShapeWithHistory<Shape>>? OtherWayRound(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                       BooleanOptions? options, CancellationToken cancellationToken)
    {
        if (arguments.Count != 1 || tools.Count != 1)
        {
            return null;
        }

        BooleanOperation other = rule switch
        {
            BooleanKind.Intersect => new EngineCommon(),
            BooleanKind.Fuse => new EngineFuse(),
            _ => new EngineCut(),
        };
        if (rule == BooleanKind.Cut)
        {
            other.SetOperation(Engine.Booleans.Operation.CUT21);
        }
        other.SetTools(List(arguments, nameof(arguments)));
        Result<ShapeWithHistory<Shape>> again = Run((BuilderAlgo)other, tools, options, null, cancellationToken);
        // Kept only if the other Boolean made the same way agrees with it by volume (decision 3477): bug25983_1's knurl, its faces
        // stating its fit's error, fused with its mirror, came out empty, and the other way round 54.0208, 0.017 short of the
        // union (54.04, measured along lines through both), its crossing's region built from faces that don't close
        if (!again.TryGetValue(out ShapeWithHistory<Shape>? built) || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options?.FuzzyTolerance ?? 0) is not null
            || !Consistent(rule, arguments, tools, built.Shape, options, cancellationToken, swapped: true)
            || Unproved(rule, arguments, tools, built.Shape))
        {
            return null;
        }

        return Result<ShapeWithHistory<Shape>>.Success(built, [.. again.Diagnostics,
            Diagnostic.Warning(BooleanDiagnostics.RetriedWithInputsSwapped, "The first attempt at this Boolean was wrong, and this one was made with its inputs the other way round.")]);
    }

    // Ten of the inputs' largest tolerance, as in the margin of decision 1861, then a thousand
    private static readonly double[] FuzzyOfTolerance = [10, 1000];

    // A later step's fuzzy value isn't tried past this share of the largest input's size (its box's diagonal)
    private const double FuzzyOfSize = 1e-5;

    // Nor the first past this one: over a hundredth of the size it joins what is plainly apart. A fillet left with a tolerance of 7.5 was tried at 75, on a part
    // 7 thick, and each point of a line was then every other: 207,765 of them, for minutes on end (decision 88405)
    private const double LargestFuzzyOfSize = 1e-2;

    // A Boolean still proved wrong is tried with a fuzzy value of ten times the inputs' largest tolerance, and kept if that passes the
    // same check. OCCT #1629's thread ends tangent to its core's end, which leaves a face of the tool joined across the bore's wall
    // by a neck about 1e-5 wide; the exact intersections don't split it there, so the faces' classification carries the state of
    // the thread's wall over the neck to the core's end, in the air of the bore, and the cut keeps it as a cap, with a solid inside
    // out. A fuzzy value of 1e-6 or more makes it right (decision 2103). Then with a thousand times it: OCCT #245's sphere has its
    // seam in a flat face of the other solid, and the intersection that runs along the seam, with a tolerance of 5e-6, isn't
    // joined to it, so the cut removes nothing; any fuzzy value from 1e-5 to 1e-2 joins them, and ten tolerances is 1e-6
    // (decision 2117). Each costs one more Boolean, only on a result that would have failed.
    private static Result<ShapeWithHistory<Shape>>? WithFuzzyValue(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                        BooleanOptions? options, CancellationToken cancellationToken)
    {
        options ??= BooleanOptions.Default;
        var analysis = new ShapeToleranceAnalysis();
        double tolerance = arguments.Concat(tools).Max(s => analysis.Tolerance(s, 1));
        double size = -1;
        foreach (double times in FuzzyOfTolerance)
        {
            double fuzzy = times * tolerance;
            if (!(fuzzy > options.FuzzyTolerance))
            {
                continue;
            }
            if (size < 0)
            {
                size = arguments.Concat(tools).Max(static s => s.BoundsOrThrow(optimal: false) is { IsEmpty: false } box ? box.Minimum.DistanceTo(box.Maximum) : 0);
            }
            if (!(fuzzy <= (times > FuzzyOfTolerance[0] ? FuzzyOfSize : LargestFuzzyOfSize) * size))
            {
                break;
            }

            BooleanOperation again = rule switch
            {
                BooleanKind.Intersect => new EngineCommon(),
                BooleanKind.Fuse => new EngineFuse(),
                _ => new EngineCut(),
            };
            again.SetTools(List(tools, nameof(tools)));
            Result<ShapeWithHistory<Shape>> result = Run((BuilderAlgo)again, arguments, options with { FuzzyTolerance = fuzzy }, null, cancellationToken);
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
            if (!result.TryGetValue(out ShapeWithHistory<Shape>? built) || BooleanVolumes.CheckAgain(rule, arguments, tools, built.Shape, options.FuzzyTolerance) is not null
                || BooleanVolumes.ClaimsInside(rule, arguments, tools, built.Shape, fuzzy)
                || EdgesTolerance(built.Shape) > TurnedSpheres.Band * (fuzzy + tolerance)
                || !Consistent(rule, arguments, tools, built.Shape, options with { FuzzyTolerance = fuzzy }, cancellationToken)
                || Unproved(rule, arguments, tools, built.Shape))
            {
                continue;
            }

            string value = fuzzy.ToString("G3", System.Globalization.CultureInfo.InvariantCulture);
            return Result<ShapeWithHistory<Shape>>.Success(built, [.. result.Diagnostics,
                Diagnostic.Warning(BooleanDiagnostics.RetriedWithFuzzyTolerance, $"The first attempt at this Boolean was wrong, and this one was made with a fuzzy value of {value}.")]);
        }
        return null;
    }

    private static BooleanKind? RuleOf(BooleanOperation operation) => operation switch
    {
        EngineCommon => BooleanKind.Intersect,
        EngineCut => BooleanKind.Cut,
        EngineFuse => BooleanKind.Fuse,
        _ => null,
    };

    // For the tests only: called after each Boolean's build, inside it, on the thread building, so a test can make a Boolean
    // itself meet a fault, not a turning before it (the split lane's review 6, S1)
    [ThreadStatic]
    internal static Action? s_building;

    private static Result<ShapeWithHistory<Shape>> Run(BuilderAlgo operation, IReadOnlyList<Shape> arguments, BooleanOptions? options,
                                            IProgress<double>? progress, CancellationToken cancellationToken)
    {
        KernelArgumentNullException.ThrowIfNull(arguments);
        options ??= BooleanOptions.Default;
        KernelArgumentOutOfRangeException.ThrowIfNegative(options.FuzzyTolerance, nameof(options));
        operation.SetArguments(List(arguments, nameof(arguments)));
        operation.SetFuzzyValue(options.FuzzyTolerance);
        operation.SetGlue(options.CoincidentFaces);
        operation.SetUseOBB(options.UseOrientedBoxes);
        operation.SetCheckInverted(options.CheckInsideOutInputs);
        operation.SetRunParallel(options.Parallel);
        operation.SetNonDestructive(true);
        operation.SetToFillHistory(true);

        bool unsimplified = false, suspect = false;
        Diagnostic? lost = null;
        using RunawayCurves.Scope runaways = RunawayCurves.UseForAttempt();
        Result<ShapeWithHistory<Shape>> result = EngineOperation.Run<Shape>(range =>
        {
            operation.Build(range);
            s_building?.Invoke();
            bool done = operation.IsDone && !operation.HasErrors;
            // Every crossing of an object's face and a tool's at an angle is an edge of a common's, cut's or fuse's result as
            // made, and of a split's or partition's, checked or not, as no later step has the crossings (decisions 3342, 84802).
            // A section has no faces: a checked one's ends are looked at by SectionStopsShort, and an unchecked one's only where
            // the curve is proved to go on
            if (done)
            {
                lost = operation is not BooleanOperation boolean || RuleOf(boolean) is not null
                    ? SectionEdgesLost.Find(operation, operation.InternalShape(), options.FuzzyTolerance, out suspect)
                    : options.CheckResult ? null : SectionEdgesLost.FindInSection(boolean, operation.InternalShape(), options.FuzzyTolerance);
            }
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
                // A simplified result that moved never stands in for a valid one, nor one turned inside out for any (decision 86904):
                // a ring drilled clear of its seams was 809.27 as made, and -834.02 and invalid simplified
                if (!operation.KeptBySimplifying
                    && (Validity.Problem(made, "The result as made") is null
                        || (Unified.IsInsideOut(operation.Shape()) && !Unified.IsInsideOut(made))))
                {
                    unsimplified = true;
                    return new EngineOutcome(done, () => made, madeHistory, operation.GetReport());
                }
            }
            return new EngineOutcome(done, operation.Shape, done ? operation.History() : null, operation.GetReport());
        }, Failure, progress, cancellationToken, options.CheckResult ? "The Boolean's result" : null);
        // One that went on without the face or curve it was refused for lacks a part (decision 86705)
        if (RunawayCurves.Met && !result.IsFailure)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(Failure, result.Diagnostics);
        }

        if (unsimplified)
        {
            result = WithWarnings(result, [Diagnostic.Warning(BooleanDiagnostics.NotSimplified, "The result wasn't simplified: merging its faces would have moved its boundary.")]);
        }
        else if (operation.IsPartlySimplified)
        {
            result = WithWarnings(result, [Diagnostic.Warning(BooleanDiagnostics.NotSimplified, "The result was simplified but for some of its faces: merging those would have moved its boundary or made it invalid.")]);
        }
        if (lost is { Severity: Severity.Warning })
        {
            result = WithWarnings(result, [lost]);
        }
        // A result that lost a crossing is proved wrong, and carried as an invalid one is, to be made again (decision 3342)
        else if (lost is not null && result.TryGetValue(out ShapeWithHistory<Shape>? partial))
        {
            return Result<ShapeWithHistory<Shape>>.Invalid(partial, lost, result.Diagnostics);
        }
        // An unchecked result with a crossing in doubt that no point near it shows wrong is judged by its volumes, as a checked
        // one is: a cone cut by a ring lying across it kept the whole ring as a hole, volume -115 (decision 84802)
        if (suspect && !options.CheckResult && result.TryGetValue(out ShapeWithHistory<Shape>? doubted))
        {
            Diagnostic? wrong = operation switch
            {
                BooleanOperation boolean when RuleOf(boolean) is { } rule => BooleanVolumes.CheckDoubted(rule, arguments, [.. boolean.Tools()], doubted.Shape, options.FuzzyTolerance),
                SplitterOperation splitter => CheckSplit(arguments, [.. splitter.Tools()], doubted),
                _ => null,
            };
            if (wrong is not null)
            {
                return Result<ShapeWithHistory<Shape>>.Invalid(doubted, wrong, result.Diagnostics);
            }
        }
        if (result.TryGetValue(out ShapeWithHistory<Shape>? built) && !built.Shape.Children.Any())
        {
            return Result<ShapeWithHistory<Shape>>.Success(built, [.. result.Diagnostics, Diagnostic.Warning(BooleanDiagnostics.EmptyResult, "The result is empty.")]);
        }
        return result;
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
