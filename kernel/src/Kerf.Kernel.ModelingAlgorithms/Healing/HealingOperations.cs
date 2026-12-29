// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Text;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Healing;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Custom;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Engine;

namespace Kerf.Healing;

/// <summary>
/// Checking, fixing, sewing and unifying (docs/api/healing.md). Each is a C# 14 extension member too, so
/// <c>HealingOperations.Fix(shape)</c> and <c>shape.Fix()</c> both work. None writes into its input: the fixes run in
/// working overlays, and their results share what they didn't change.
/// </summary>
public static class HealingOperations
{
    // The sub-shapes BRepCheck still finds invalid in a fixed shape, or null if it is valid
    private static Diagnostic? NotFixedError(Shape result)
    {
        Validity.DrawnShape drawn = Validity.Drawn(result);
        var analyzer = new Analyzer(drawn.Shape);
        if (analyzer.IsValid())
        {
            return null;
        }

        var invalid = new List<Shape>();
        foreach ((Shape sub, ResultCheck? check) in analyzer.Results())
        {
            if (check is null)
            {
                continue;
            }

            bool bad = check.Status().Any(static s => s != StatusCheck.NoError);
            for (check.InitContextIterator(); !bad && check.MoreShapeInContext(); check.NextShapeInContext())
            {
                bad = check.StatusOnShape().Any(static s => s != StatusCheck.NoError);
            }

            if (bad)
            {
                invalid.Add(drawn.Back(sub));
            }
        }

        return Diagnostic.Error(DiagnosticCode.InvalidResult, $"The shape is still invalid after fixing ({invalid.Count} sub-shape(s)).").WithShapes(invalid);
    }

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>
        /// Checks the shape (OCCT's <c>BRepCheck_Analyzer</c>): its topology and, by default, its geometry. An invalid
        /// shape is a finding, so this returns a report, not a result.
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public ValidationReport Validate(ValidationOptions? options = null)
        {
            options ??= ValidationOptions.Default;
            // Checked without its own placement (decision 83014), the sub-shapes named being those of the shape given
            Validity.DrawnShape drawn = Validity.Drawn(NotNull(shape.AsShape()));
            using var inUse = drawn.Frame?.Use();
            // A check that finds nothing wrong anywhere has nothing to report, so it may skip the faces a whole check found so
            // before; one that finds something and skipped faces is made again in full for its report (unit 13K)
            Analyzer? remembering = null;
            if (options.CheckGeometry && !options.Exact)
            {
                remembering = Analyzer.Remembering(drawn.Shape, options.Parallel);
                if (remembering.IsClean)
                {
                    return new ValidationReport { IsValid = true, Problems = [] };
                }
            }

            Analyzer analyzer = remembering is { SkippedFaces: 0 } ? remembering : new Analyzer(drawn.Shape, options.CheckGeometry, options.Parallel, options.Exact);
            var problems = ImmutableArray.CreateBuilder<ShapeProblem>();
            var seen = new HashSet<ShapeProblem>();
            foreach ((Shape sub, ResultCheck? check) in analyzer.Results())
            {
                if (check is null)
                {
                    continue;
                }

                Shape named = drawn.Back(sub);
                AddProblems(problems, seen, named, new Shape(), check.Status(), check, moved: drawn.WithoutOwn);
                for (check.InitContextIterator(); check.MoreShapeInContext(); check.NextShapeInContext())
                {
                    AddProblems(problems, seen, named, drawn.Back(check.ContextualShape()), check.StatusOnShape(), check, moved: drawn.WithoutOwn);
                }
            }

            return new ValidationReport { IsValid = analyzer.IsValid(), Problems = problems.ToImmutable() };
        }

        /// <summary>
        /// The shape fixed (OCCT's <c>ShapeFix_Shape</c>): wires, faces, shells and solids, tolerances and
        /// SameParameter, as the options allow. A shape that needs nothing comes back as it is. A result still invalid
        /// (by <see cref="Validate"/>'s default check) is a failure with the code <c>kerf.invalid-result</c> naming the sub-shapes
        /// left invalid, which carries what fixing did (<c>TryGetInvalid</c>): it may be as good as the shape can be made.
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
        public Result<ShapeWithHistory<Shape>> Fix(FixOptions? options = null, IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            Shape input = NotNull(shape.AsShape());
            options ??= FixOptions.Default;
            Result<ShapeWithHistory<Shape>> result = EngineOperation.Run<Shape>(range =>
            {
                var fixer = new ShapeFixer(input);
                if (options.Tolerance != FixOptions.Default.Tolerance)
                {
                    fixer.SetPrecision(options.Tolerance);
                }

                if (options.MinTolerance != FixOptions.Default.MinTolerance)
                {
                    fixer.SetMinTolerance(options.MinTolerance);
                }

                if (options.MaxTolerance != FixOptions.Default.MaxTolerance)
                {
                    fixer.SetMaxTolerance(options.MaxTolerance);
                }

                fixer.FixSolidMode() = Mode(options.FixSolids);
                fixer.FixFreeShellMode() = Mode(options.FixShells);
                fixer.FixFreeFaceMode() = Mode(options.FixFaces);
                fixer.FixFreeWireMode() = Mode(options.FixWires);
                fixer.FixSameParameterMode() = Mode(options.FixEdgeCurveAgreement);
                fixer.Perform(range);
                return new EngineOutcome(true, () => fixer.Shape(), fixer.Context()?.History());
            }, Diagnostic.Error(HealingDiagnostics.FixFailed, "The shape couldn't be fixed."), progress, cancellationToken);
            return options.CheckResult && result.TryGetValue(out ShapeWithHistory<Shape>? built) && NotFixedError(built.Shape) is { } error
                ? Result<ShapeWithHistory<Shape>>.Invalid(built, error, result.Diagnostics)
                : result;
        }

        /// <summary>
        /// Faces and edges lying on the same surface or curve merged (OCCT's <c>ShapeUpgrade_UnifySameDomain</c>), with
        /// the history from the shape's sub-shapes to the merged ones.
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<ShapeWithHistory<Shape>> Simplify(SimplifyOptions? options = null)
        {
            Shape input = NotNull(shape.AsShape());
            options ??= SimplifyOptions.Default;
            Shape? moved = null;
            bool isPartial = false;
            Result<ShapeWithHistory<Shape>> unified = EngineOperation.Run<Shape>(_ =>
            {
                // Only tidying: merging that moved the shape's boundary or spoilt a face, which it can where the curves on the
                // surface are fitted or the surface is closed, is left out where it did (decision 86907), and a unification that
                // still moved it fails, carrying what it made (decision 2823)
                (UnifySameDomain unify, bool isKept, isPartial) = Kerf.Booleans.Unified.Unify(input, Unifier, () => Validity.LargestTolerance(input) + options.LinearTolerance);
                if (!isKept)
                {
                    moved = unify.Shape();
                }
                return new EngineOutcome(true, () => unify.Shape(), unify.History());
            }, Diagnostic.Error(HealingDiagnostics.SimplifyFailed, "The shape's faces and edges couldn't be unified."), checkedAs: options.CheckResult ? "The unified shape" : null);
            if (moved is not null && unified.TryGetValue(out ShapeWithHistory<Shape>? built))
            {
                return Result<ShapeWithHistory<Shape>>.Invalid(built, Diagnostic.Error(HealingDiagnostics.SimplifyFailed,
                    "Unifying the shape's faces would have moved its boundary, its volume or area changed, or made it invalid."), unified.Diagnostics);
            }
            return isPartial && unified.TryGetValue(out ShapeWithHistory<Shape>? partial)
                ? Result<ShapeWithHistory<Shape>>.Success(partial, [.. unified.Diagnostics, Diagnostic.Warning(HealingDiagnostics.SimplifyFailed,
                    "Some of the shape's faces were left unmerged: merging them would have moved its boundary or made it invalid. The rest are merged.")])
                : unified;

            UnifySameDomain Unifier()
            {
                var unify = new UnifySameDomain(input, options.MergeEdges, options.MergeFaces, options.ConcatBSplines);
                unify.AllowInternalEdges(options.AllowInternalEdges);
                foreach (var kept in options.KeptShapes.IsDefault ? [] : options.KeptShapes)
                {
                    unify.KeepShape(kept);
                }

                if (options.LinearTolerance != SimplifyOptions.Default.LinearTolerance)
                {
                    unify.SetLinearTolerance(options.LinearTolerance);
                }

                if (options.AngularTolerance.Radians != SimplifyOptions.Default.AngularTolerance.Radians)
                {
                    unify.SetAngularTolerance(options.AngularTolerance.Radians);
                }
                return unify;
            }
        }

        /// <summary>
        /// The shape's wire gaps closed and its small edges merged or removed, within <paramref name="tolerance"/>
        /// (OCCT's <c>ShapeFix_Wireframe</c>).
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> isn't more than zero.</exception>
        public Result<ShapeWithHistory<Shape>> FixWireframe(double tolerance) => shape.FixWireframe(tolerance, WireframeFixOptions.Default);

        /// <summary>
        /// The shape's wire gaps closed and its small edges merged or removed, within <paramref name="tolerance"/>, as
        /// <paramref name="options"/> say (OCCT's <c>ShapeFix_Wireframe</c>).
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> isn't more than zero.</exception>
        public Result<ShapeWithHistory<Shape>> FixWireframe(double tolerance, WireframeFixOptions? options)
        {
            Shape input = NotNull(shape.AsShape());
            KernelArgumentOutOfRangeException.ThrowIfNegativeOrZero(tolerance);
            options ??= WireframeFixOptions.Default;
            return EngineOperation.Run<Shape>(_ =>
            {
                var fixer = new WireframeFixer(input);
                fixer.SetPrecision(tolerance);
                if (options.MaxTolerance is { } max)
                {
                    fixer.SetMaxTolerance(max);
                }

                if (options.SmallEdgesFirst)
                {
                    fixer.FixSmallEdges();
                    fixer.FixWireGaps();
                }
                else
                {
                    fixer.FixWireGaps();
                    fixer.FixSmallEdges();
                }
                return new EngineOutcome(true, () => fixer.Shape(), fixer.Context()?.History());
            }, Diagnostic.Error(HealingDiagnostics.FixFailed, "The shape's wireframe couldn't be fixed."), checkedAs: options.CheckResult ? "The fixed shape" : null);
        }

        /// <summary>
        /// The shape's surfaces of extrusion, revolution and offset (and planes, if asked) converted to B-spline
        /// surfaces of the same parametrisation (OCCT's <c>ShapeCustom::ConvertToBSpline</c>).
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<ShapeWithHistory<Shape>> ConvertToBSpline(BSplineConversionOptions? options = null)
        {
            Shape input = NotNull(shape.AsShape());
            options ??= BSplineConversionOptions.Default;
            return EngineOperation.Run<Shape>(_ =>
            {
                Shape converted = Customize.ConvertToBSpline(input, options.ConvertExtrusions, options.ConvertRevolutions, options.ConvertOffsets, options.ConvertPlanes);
                return new EngineOutcome(!converted.IsDefault, () => converted);
            }, Diagnostic.Error(HealingDiagnostics.ConversionFailed, "The shape's surfaces couldn't be converted to B-splines."), checkedAs: options.CheckResult ? "The converted shape" : null);
        }

        /// <summary>
        /// The edges the shape's shells use twice the same way round, which a consistently oriented shell never does (OCCT's
        /// <c>ShapeAnalysis_Shell::CheckOrientedShells</c>, its bad edges): empty for a shape whose shells are oriented
        /// consistently. With <paramref name="checkInternalEdges"/>, internal edges are checked as the others are.
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public ImmutableArray<Edge> MisorientedEdges(bool checkInternalEdges = false)
        {
            Shape input = NotNull(shape.AsShape());
            var analysis = new ShellAnalysis();
            analysis.LoadShells(input);
            analysis.CheckOrientedShells(input, true, checkInternalEdges);
            return analysis.HasBadEdges ? [.. analysis.BadEdges().AllEdges()] : [];
        }

        /// <summary>
        /// The shape with its B-spline and Bezier curves and surfaces, and the extrusions, revolutions and offsets based on
        /// them, approximated within <paramref name="options"/>' degree and spans (OCCT's <c>ShapeCustom::BSplineRestriction</c>).
        /// The shape isn't changed.
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<ShapeWithHistory<Shape>> ApproximateBSplines(BSplineApproximationOptions? options = null)
        {
            Shape input = NotNull(shape.AsShape());
            options ??= BSplineApproximationOptions.Default;
            return EngineOperation.Run<Shape>(_ =>
            {
                Shape approximated = Customize.BSplineRestriction(input, options.Tolerance3D, options.Tolerance2D, options.MaxDegree,
                                                                  options.MaxSegments, options.Continuity3D, options.Continuity2D,
                                                                  options.LimitDegreeFirst, options.Polynomial, new RestrictionParameters());
                if (!approximated.IsDefault)
                {
                    // The surfaces and curves have moved by up to the tolerance, while OCCT 8.0.1's edges keep the tolerance
                    // they had, and claim to be on their faces: native's result is invalid too (decision 1817)
                    var reshaper = new ReShape();
                    global::Kerf.Engine.Construction.Library.BrepLibrary.SameParameter(approximated, reshaper, 1.0e-5, true);
                    approximated = reshaper.Apply(approximated);
                }

                return new EngineOutcome(!approximated.IsDefault, () => approximated);
            }, Diagnostic.Error(HealingDiagnostics.ConversionFailed, "The shape's B-splines couldn't be approximated."), checkedAs: options.CheckResult ? "The approximated shape" : null);
        }

        /// <summary>
        /// The shape with the tolerances of some of its vertices, edges and faces raised: each part's to the value given where
        /// that is more than its own, never lowered. An edge's vertices are raised to at least the edge's value, and a face's
        /// edges and vertices to at least the face's, so a vertex's tolerance stays at least its edges' and an edge's at
        /// least its faces'. The shape isn't changed: the result shares every sub-shape that didn't change, and its history
        /// maps each one that did (and each face and solid above it, rebuilt to hold it) to what stands for it now.
        /// </summary>
        /// <remarks>
        /// For a caller that has measured how far a part's geometry lies from where its tolerance says (an edge's curve off its
        /// faces) and states it honestly. A larger tolerance is a larger fuzz: Booleans and checks then treat anything within it
        /// of the part as touching it.
        /// </remarks>
        /// <param name="raises">The parts (vertices, edges or faces of the shape) and the tolerance each is to have at least.
        /// A part given twice is raised to the larger value.</param>
        /// <returns>The shape raised; the shape itself (with an empty history) where nothing needed raising.</returns>
        /// <exception cref="ArgumentException">The shape or a part is null, a part isn't a vertex, edge or face, or isn't
        /// the shape's own.</exception>
        /// <exception cref="ArgumentNullException"><paramref name="raises"/> is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException">A tolerance isn't finite and more than zero.</exception>
        public Result<ShapeWithHistory<Shape>> RaiseTolerances(IEnumerable<(Shape Part, double Tolerance)> raises)
        {
            Shape input = NotNull(shape.AsShape());
            KernelArgumentNullException.ThrowIfNull(raises);
            var own = new IndexedSet<Shape>(ShapeHasher.Instance);
            foreach (ShapeKind kind in (ReadOnlySpan<ShapeKind>)[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face])
            {
                Exploration.MapShapes(input, kind, own);
            }

            List<(Shape Part, double Tolerance)> list = [.. raises];
            foreach ((Shape part, double tolerance) in list)
            {
                if (part.IsDefault)
                {
                    throw new KernelArgumentException("A part to raise is null.", nameof(raises));
                }

                if (part.Type is not (ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face))
                {
                    throw new KernelArgumentException($"A part to raise is a {part.Type}: only vertices, edges and faces have tolerances.", nameof(raises));
                }

                if (!own.Contains(part))
                {
                    throw new KernelArgumentException($"A {part.Type} to raise isn't the shape's own.", nameof(raises));
                }

                if (!double.IsFinite(tolerance) || tolerance <= 0)
                {
                    throw new KernelArgumentOutOfRangeException(nameof(raises), tolerance, "A tolerance to raise to isn't finite and more than zero.");
                }
            }

            return EngineOperation.Run<Shape>(_ =>
            {
                // On the input itself in a working overlay (decision 583's successor, unit 10H3): the first write into a
                // frozen vertex, edge or face makes its working copy, never touching the caller's; Finish builds the result
                // from the copies that changed, and new faces, shells and solids above them, sharing the rest
                using WorkingOverlay overlay = WorkingOverlay.Begin(input);
                var builder = new BrepBuilder();
                foreach ((Shape part, double tolerance) in list)
                {
                    switch (part.Type)
                    {
                        case ShapeKind.Vertex:
                            builder.UpdateVertex(part.As<Vertex>(), tolerance);
                            break;
                        case ShapeKind.Edge:
                            RaiseEdge(builder, part.As<Edge>(), tolerance);
                            break;
                        default:
                            Face face = part.As<Face>();
                            if (tolerance > Tool.Tolerance(face))
                            {
                                builder.UpdateFace(face, tolerance);
                            }

                            var edges = new IndexedSet<Shape>(ShapeHasher.Instance);
                            Exploration.MapShapes(face, ShapeKind.Edge, edges);
                            foreach (Shape edge in edges)
                            {
                                RaiseEdge(builder, edge.As<Edge>(), tolerance);
                            }

                            break;
                    }
                }

                Shape result = overlay.Finish(input);
                History history = overlay.History();
                result.TShape()!.FreezeGraph();
                return new EngineOutcome(true, () => result, history);
            }, Diagnostic.Error(HealingDiagnostics.FixFailed, "The shape's tolerances couldn't be raised."));
        }

        /// <summary>
        /// The shape with its edges marked smooth where the two faces beside them run on into each other within an angle, as
        /// sweeps, ruled lofts and STEP files already mark theirs (OCCT's <c>BRepLib::EncodeRegularity</c>, and by the faces' normals where
        /// it misses one, as on a tapered loft's corners). Drafts and fillets go
        /// on over such an edge, and drawings give it as <c>LineKind.Smooth</c>, or <c>Seam</c>
        /// between two pieces of one surface. An edge already marked is left as it is, and none
        /// loses its mark. Smooth all along it is proved, not sampled, between planes, cylinders, cones, spheres, and B-spline
        /// and Bezier faces whose edge runs along a line of their parameters, as a loft's do; an edge beside any other surface,
        /// or where the proof fails, is left unmarked. The shape isn't changed: the result shares every sub-shape that didn't change, and its history maps
        /// each one that did (and the faces and solids above it) to what stands for it now.
        /// </summary>
        /// <param name="tolerance">The most the two faces' normals may differ anywhere along the edge, its ends
        /// included: <see cref="Tolerances.Angular"/> (1e-12 radians), an extrusion's own, where null.</param>
        /// <returns>The shape marked; the shape itself (with an empty history) where nothing needed marking.</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> isn't more than zero and under a right angle.</exception>
        public Result<ShapeWithHistory<Shape>> MarkSmoothEdges(Angle? tolerance = null)
        {
            Shape input = NotNull(shape.AsShape());
            double within = tolerance?.Radians ?? Tolerances.AngularRadians;
            if (!(within > 0 && within < Math.PI / 2))
            {
                throw new KernelArgumentOutOfRangeException(nameof(tolerance), within, "The angle isn't more than zero and under a right angle.");
            }

            return EngineOperation.Run<Shape>(_ =>
            {
                using WorkingOverlay overlay = WorkingOverlay.Begin(input);
                SmoothEdges.Mark(input, within);
                Shape result = overlay.Finish(input);
                History history = overlay.History();
                result.TShape()!.FreezeGraph();
                return new EngineOutcome(true, () => result, history);
            }, Diagnostic.Error(HealingDiagnostics.FixFailed, "The shape's smooth edges couldn't be marked."));
        }

        /// <summary>
        /// The free boundaries of a shell or of faces: the wires of edges that only one face has, connected where they
        /// share a vertex, or (with a <paramref name="tolerance"/> more than zero) the boundaries sewing the faces
        /// within it would leave (OCCT's <c>ShapeAnalysis_FreeBounds</c>). Closed wires first, then open ones.
        /// </summary>
        /// <returns>The wires; an approximation kept past its tolerance on the way is the result's warning (decision 2797).
        /// Before 0.11 such an approximation threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<ImmutableArray<Wire>> OpenBoundaries(double tolerance = 0)
        {
            Shape input = NotNull(shape.AsShape());
            return ExpectedFailures.Run((input, tolerance), static a =>
            {
                FreeBounds bounds = a.tolerance > 0 ? new FreeBounds(a.input, a.tolerance) : new FreeBounds(a.input);
                return (ImmutableArray<Wire>)[.. bounds.GetClosedWires().AllWires(), .. bounds.GetOpenWires().AllWires()];
            });
        }
    }

    extension(Face face)
    {
        /// <summary>
        /// The face fixed on its own (OCCT's <c>ShapeFix_Face</c>): its wires' orientation first, so the outer one bounds the
        /// material and the holes run against it, then its other fixes (missing seams, wires' gaps and order, small
        /// edges). The face isn't changed; the result shares what wasn't fixed.
        /// </summary>
        /// <exception cref="ArgumentException">The face is null.</exception>
        /// <param name="checkResult">Check the result, and fail with <c>kerf.invalid-result</c>, carrying it, if it isn't valid.</param>
        public Result<ShapeWithHistory<Shape>> FixFace(bool checkResult = true)
        {
            Face input = face;
            NotNull(input.AsShape());
            return EngineOperation.Run<Shape>(range =>
            {
                var fixer = new FaceFixer(input);
                if (!fixer.HasSeamOpenAtPole())
                {
                    fixer.FixOrientation();
                }
                fixer.Perform(range);
                return new EngineOutcome(true, () => fixer.Result(), fixer.Context()?.History());
            }, Diagnostic.Error(HealingDiagnostics.FixFailed, "The face couldn't be fixed."), checkedAs: checkResult ? "The fixed face" : null);
        }
    }

    extension(Shell shell)
    {
        /// <summary>A solid bounded by the shell, oriented outwards (OCCT's <c>ShapeFix_Solid::SolidFromShell</c>).</summary>
        /// <returns>The solid, or a failure (<see cref="HealingDiagnostics.ShellNotClosed"/>) for a shell that isn't closed.</returns>
        /// <exception cref="ArgumentException">The shell is null.</exception>
        public Result<ShapeWithHistory<Solid>> MakeSolid()
        {
            Shell input = shell;
            NotNull(input.AsShape());
            if (!input.ClosedFlag && !Engine.Topology.Brep.Tool.IsClosed(input))
            {
                return Result<ShapeWithHistory<Solid>>.Failure(Diagnostic.Error(HealingDiagnostics.ShellNotClosed, "The shell isn't closed, so it bounds no solid."));
            }

            return EngineOperation.Run<Solid>(_ => new EngineOutcome(true, () => new SolidFixer().SolidFromShell(input)),
                                              Diagnostic.Error(HealingDiagnostics.ShellNotClosed, "The shell couldn't be made into a solid."), checkedAs: "The solid");
        }
    }

    /// <summary>
    /// The faces (or shells) sewn together where their edges meet within the tolerance (OCCT's
    /// <c>BRepBuilderAPI_Sewing</c>): a shell, a compound of shells, or a face when one face is given.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="shapes"/> is null.</exception>
    /// <exception cref="ArgumentException">A shape is null.</exception>
    /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
    public static Result<ShapeWithHistory<Shape>> Sew(IEnumerable<Shape> shapes, SewOptions? options = null, IProgress<double>? progress = null,
                                           CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(shapes);
        List<Shape> inputs = [.. shapes];
        foreach (Shape s in inputs)
        {
            NotNull(s, nameof(shapes));
        }

        options ??= SewOptions.Default;
        return EngineOperation.Run<Shape>(range =>
        {
            var sewing = new Sewing(options.Tolerance, true, true, true, options.NonManifold) { RefitEdges = options.RefitEdges };
            if (options.MinTolerance is { } min)
            {
                sewing.SetMinTolerance(min);
            }

            if (options.MaxTolerance is { } max)
            {
                sewing.SetMaxTolerance(max);
            }

            foreach (Shape s in inputs)
            {
                sewing.Add(s);
            }

            sewing.Perform(range);
            Shape sewn = sewing.SewedShape();
            return new EngineOutcome(!sewn.IsDefault, () => sewn, sewn.IsDefault ? null : SewingHistory(sewing, sewn, inputs));
        }, Diagnostic.Error(HealingDiagnostics.SewingFailed, "The shapes couldn't be sewn."), progress, cancellationToken, options.CheckResult ? "The sewn shape" : null);
    }

    /// <summary>
    /// The edges connected end to end into wires (OCCT's <c>ShapeAnalysis_FreeBounds::ConnectEdgesToWires</c>): where
    /// they share a vertex with <paramref name="edgesShareVertices"/>, else where their ends are closer than
    /// <paramref name="tolerance"/>. Each wire grows until no edge connects at either end.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
    /// <returns>The wires; an approximation kept past its tolerance on the way is the result's warning (decision 2797).
    /// Before 0.11 such an approximation threw (decision 3008).</returns>
    /// <exception cref="ArgumentException">An edge is null.</exception>
    public static Result<ImmutableArray<Wire>> ConnectEdges(IEnumerable<Edge> edges, double tolerance, bool edgesShareVertices = false)
    {
        KernelArgumentNullException.ThrowIfNull(edges);
        var sequence = new NCollection_HSequence<Shape>();
        foreach (Edge edge in edges)
        {
            sequence.Append(NotNull(edge.AsShape(), nameof(edges)));
        }

        return ExpectedFailures.Run((sequence, tolerance, edgesShareVertices), static a =>
        {
            NCollection_HSequence<Shape>? wires = FreeBounds.ConnectEdgesToWires(a.sequence, a.tolerance, a.edgesShareVertices);
            return wires is null ? ImmutableArray<Wire>.Empty : [.. wires.Select(w => w.As<Wire>())];
        });
    }

    // Sewing's history: each input face it rebuilt modified into the face it made (Modified), each edge and vertex it merged
    // into the one it kept (ModifiedSubShape), and a face it dropped as a duplicate, or a sub-shape the result doesn't
    // hold, removed
    private static History SewingHistory(Sewing sewing, Shape sewn, List<Shape> inputs)
    {
        var history = new History();
        var present = new IndexedSet<Shape>(ShapeHasher.Instance);
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (ShapeKind type in (ReadOnlySpan<ShapeKind>)[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face, ShapeKind.Solid])
        {
            Exploration.MapShapes(sewn, type, present);
        }

        foreach (Shape input in inputs)
        {
            foreach (ShapeKind type in (ReadOnlySpan<ShapeKind>)[ShapeKind.Vertex, ShapeKind.Edge, ShapeKind.Face, ShapeKind.Solid])
            {
                var subs = new IndexedSet<Shape>(ShapeHasher.Instance);
                Exploration.MapShapes(input, type, subs);
                foreach (Shape sub in subs)
                {
                    if (!seen.Add(sub))
                    {
                        continue;
                    }

                    if (type == ShapeKind.Face ? sewing.IsModified(sub) : sewing.IsModifiedSubShape(sub))
                    {
                        history.AddModified(sub, type == ShapeKind.Face ? sewing.Modified(sub) : sewing.ModifiedSubShape(sub));
                    }
                    else if (!present.Contains(sub))
                    {
                        history.Remove(sub);
                    }
                }
            }
        }

        return history;
    }

    private static void AddProblems(ImmutableArray<ShapeProblem>.Builder problems, HashSet<ShapeProblem> seen, Shape shape, Shape context,
                                    NCollection_List<StatusCheck> statuses, ResultCheck check, bool moved)
    {
        foreach (StatusCheck status in statuses)
        {
            if (status == StatusCheck.NoError)
            {
                continue;
            }

            // A point the solid check couldn't decide: its own code and the point (decision 2942)
            (DiagnosticCode code, string message) = status == StatusCheck.UndecidedPoint && check is SolidCheck { Undecided: { } undecided }
                ? (undecided.Code, moved ? undecided.Message + " (The point is given without the shape's own placement, as the shape is checked.)" : undecided.Message)
                : Describe(status);
            var problem = new ShapeProblem(shape, context, code, message);
            if (seen.Add(problem))
            {
                problems.Add(problem);
            }
        }
    }

    // check.not-closed, "Not closed": BRepCheck_Status's name in words
    private static (DiagnosticCode Code, string Message) Describe(StatusCheck status)
    {
        string name = status.ToString();
        var code = new StringBuilder("check.");
        var message = new StringBuilder();
        for (int i = 0; i < name.Length; i++)
        {
            char c = name[i];
            if (char.IsUpper(c) && i > 0)
            {
                code.Append('-');
                message.Append(' ');
            }

            code.Append(char.ToLowerInvariant(c));
            message.Append(i == 0 ? c : char.ToLowerInvariant(c));
        }

        return (new DiagnosticCode(code.ToString()), message.Append('.').ToString());
    }

    // An edge raised to at least the tolerance, and its vertices with it (a vertex's tolerance is at least its edges')
    private static void RaiseEdge(BrepBuilder builder, in Edge edge, double tolerance)
    {
        builder.UpdateEdge(edge, tolerance);
        var vertices = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(edge, ShapeKind.Vertex, vertices);
        foreach (Shape vertex in vertices)
        {
            builder.UpdateVertex(vertex.As<Vertex>(), tolerance);
        }
    }

    private static int Mode(bool? mode) => mode switch { null => -1, true => 1, false => 0 };

    private static Shape NotNull(Shape shape, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(shape))] string? name = null)
        => shape.IsDefault ? throw new KernelArgumentException("The shape is null.", name) : shape;
}
