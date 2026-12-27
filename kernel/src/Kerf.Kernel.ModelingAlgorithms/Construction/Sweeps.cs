// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Construction.Helix;
using Kerf.Engine.Construction.Surfaces;
using System.Collections.Immutable;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Measurement;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Engine;

namespace Kerf.Construction;

/// <summary>
/// Sweeps (docs/api/construction.md): extrusions, revolutions, sweeps along a spine, lofts and ruled surfaces, over
/// OCCT's <c>BRepPrimAPI_MakePrism</c>, <c>MakeRevol</c>, <c>BRepOffsetAPI_MakePipeShell</c>, <c>ThruSections</c> and
/// <c>BRepFill</c>. Extrusions and revolutions are also extension members of the profile: <c>face.Extrude(v)</c>.
/// </summary>
public static class Sweeps
{

    private static readonly Diagnostic Failure = Diagnostic.Error(ConstructionDiagnostics.SweepFailed, "The sweep couldn't be built.");

    /// <summary>
    /// A problem if the shape's solids enclose nothing, which the validity check can pass (decision 1927). Against its
    /// area, so it holds at any size, and a sliver at 1e-6 of a right angle still passes.
    /// </summary>
    /// <remarks>Kerf: given <paramref name="inverted"/>, a volume that comes out less than nothing is that problem too: a loft or
    /// a sweep that turns inside out where it crosses itself (decision 2866), as a closed ring of five hexagons lofted to
    /// -2,670.
    /// <para>Kerf: with <paramref name="exactFirst"/> (a loft's), a solid whose faces allow it is integrated exactly first
    /// (<see cref="ExactVolume"/>, decision 3084), and decided by that where the figure, less the bound on its rounding, is
    /// past the line against the bound on its area: the verdict the true volume gives. Where the confirmed figure lies within
    /// its own error (1e-6) of the line, its verdict could differ from that one, and this one is the right one. Otherwise
    /// it is measured as before.</para></remarks>
    private static Diagnostic? EnclosesNothing(in Shape shape, string what, DiagnosticCode? inverted = null, bool exactFirst = false)
    {
        if (shape.AllSolids().IsEmpty)
        {
            return null;
        }

        if (exactFirst && ExactVolume.TryMeasure(shape, out double exact, out double areaBound, out double error)
            && Math.Abs(exact) - error > 1e-10 * Math.Pow(areaBound, 1.5))
        {
            // Its size is past the line, and so is its sign, as the rounding is less than the figure
            return Inverted(exact);
        }

        try
        {
            double area = shape.IntegrateAreaOrThrow();
            double volume = shape.IntegrateVolumeOrThrow();
            if (!(area > 0 && Math.Abs(volume) > 1e-10 * Math.Pow(area, 1.5)))
            {
                return Diagnostic.Error(ConstructionDiagnostics.NoVolume, $"{what} encloses no volume.");
            }

            return Inverted(volume);
        }
        catch (Kerf.Engine.Foundation.UnconfirmedMeasureException e)
        {
            // A volume not known proves nothing either way (decision 2460)
            return e.Diagnostic;
        }

        Diagnostic? Inverted(double volume) =>
            inverted is { } code && volume < 0
                ? Diagnostic.Error(code, FormattableString.Invariant(
                    $"{what}'s volume comes out at {volume:G6}, less than nothing: it turns inside out where it crosses itself, and its volume is wrong."))
                : null;
    }

    /// <summary>Whether a profile needn't be measured: a plane's extrusion has a volume unless the direction lies in the plane.</summary>
    private static bool PlainlyHasVolume(in Shape profile, in Vector3D direction)
    {
        if (profile.Type != ShapeKind.Face)
        {
            return false;
        }

        var surface = new FaceSurfaceAdaptor((Face)profile);
        if (surface.GetType() != SurfaceKind.Plane)
        {
            return false;
        }

        Direction3D normal = surface.Plane().Axis.Direction;
        double along = (normal.X * direction.X + normal.Y * direction.Y + normal.Z * direction.Z) / direction.Magnitude;
        return Math.Abs(along) > 1e-9;
    }

    extension<TShape>(TShape profile) where TShape : struct, IShape<TShape>
    {
        /// <summary>The profile extruded along <paramref name="direction"/> (its length the distance): vertices give
        /// edges, edges faces, faces solids.</summary>
        public Result<ShapeWithHistory<Shape>> Extrude(Vector3D direction, ExtrudeOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
            // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
            // failure and a fit kept past its tolerance its warning, never a throw
            InexactFits.Watched(() => profile.ExtrudeWatched(direction, options, progress, cancellationToken));

        private Result<ShapeWithHistory<Shape>> ExtrudeWatched(Vector3D direction, ExtrudeOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            options ??= ExtrudeOptions.Default;
            MakerOutcome.NotNull(profile.AsShape(), nameof(profile));
            if (direction.Magnitude <= Tolerances.Linear)
            {
                throw new KernelArgumentException("The extrusion's direction is zero.", nameof(direction));
            }
            Shape p = profile.AsShape();
            // A prism is as good as its profile, so only the profile is checked unless it's found wanting
            bool invalidProfile = options.CheckResult && Validity.Problem(p, "The profile") is not null;
            Result<ShapeWithHistory<Shape>> made = EngineOperation.Run<Shape>(range => SweepOutcome(new ApiMakePrism(p, direction, false, options.UseAnalyticSurfaces), range, p),
                                                                   Failure, progress, cancellationToken, invalidProfile ? "The extrusion" : null);
            // Only the profile is checked, unless it's found wanting or the extrusion might enclose nothing (decision 1927)
            return options.CheckResult && !PlainlyHasVolume(p, direction) && made.TryGetValue(out ShapeWithHistory<Shape>? built)
                   && EnclosesNothing(built.Shape, "The extrusion") is { } problem
                ? Result<ShapeWithHistory<Shape>>.Invalid(built, problem, made.Diagnostics)
                : made;
        }

        /// <summary>The profile revolved about <paramref name="axis"/> by <paramref name="angle"/> (radians, at most 2π).</summary>
        /// <remarks><paramref name="angle"/>: the angle revolved through, at most a full turn; null (the default) for a full turn, 360° (2π radians).</remarks>
        public Result<ShapeWithHistory<Shape>> Revolve(in Axis3D axis, Angle? angle = null, IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            => profile.Revolve(axis, angle?.Radians ?? 2 * Math.PI, progress, cancellationToken);

        /// <summary>The profile revolved about <paramref name="axis"/> by <paramref name="angle"/> (radians, at most 2π).</summary>
        internal Result<ShapeWithHistory<Shape>> Revolve(in Axis3D axis, double angle,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            => profile.Revolve(axis, angle, copyProfile: false, progress, cancellationToken);

        /// <summary>
        /// The profile revolved, as <c>Revolve</c>, but with <paramref name="copyProfile"/> on a copy of the profile (OCCT's
        /// <c>BRepPrimAPI_MakeRevol</c> with <c>Copy</c>, as build123d revolves): the result shares none of the profile's
        /// sub-shapes, and the history is the copy's.
        /// </summary>
        public Result<ShapeWithHistory<Shape>> Revolve(in Axis3D axis, Angle angle, bool copyProfile, IProgress<double>? progress = null, CancellationToken cancellationToken = default)
            => profile.Revolve(axis, angle.Radians, copyProfile, progress, cancellationToken);

        /// <summary>
        /// The profile revolved, as <c>Revolve</c>, but with <paramref name="copyProfile"/> on a copy of the profile (OCCT's
        /// <c>BRepPrimAPI_MakeRevol</c> with <c>Copy</c>, as build123d revolves): the result shares none of the profile's
        /// sub-shapes, and the history is the copy's.
        /// </summary>
        internal Result<ShapeWithHistory<Shape>> Revolve(in Axis3D axis, double angle, bool copyProfile,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
        {
            MakerOutcome.NotNull(profile.AsShape(), nameof(profile));
            MakerOutcome.Valid(axis, nameof(axis));
            if (!(Math.Abs(angle) > Tolerances.AngularRadians) || Math.Abs(angle) > 2 * Math.PI + Tolerances.AngularRadians)
            {
                throw new KernelArgumentOutOfRangeException(nameof(angle), angle, "The angle must be non-zero and at most 2π.");
            }
            Shape p = profile.AsShape();
            Axis3D a = axis;
            // Without copy, as the other sweeps, unless asked: the result shares the profile's sub-shapes (decision 1558)
            return EngineOperation.Run<Shape>(range => SweepOutcome(new ApiMakeRevol(p, a, angle, copyProfile), range, p),
                                              Failure, progress, cancellationToken, "The revolved shape");
        }
    }

    /// <summary>A helix on the world Z axis, starting at (<paramref name="radius"/>, 0, 0).</summary>
    /// <inheritdoc cref="Helix(in Frame3D, double, double, double, HelixOptions?)"/>
    public static Result<Wire> Helix(double radius, double pitch, double height, HelixOptions? options = null) =>
        Helix(Frame3D.XY, radius, pitch, height, options);

    /// <summary>
    /// A helix about <paramref name="frame"/>'s axis, starting on its X direction at <paramref name="radius"/> from the
    /// axis and rising by <paramref name="pitch"/> a turn to <paramref name="height"/>, counterclockwise about the axis
    /// (OCCT's <c>HelixBRep_BuilderHelix</c>): a wire of B-spline edges approximating it. With
    /// <see cref="HelixOptions.EndRadius"/>, the radius changes linearly with the height (a conical helix).
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">A radius, pitch or height that isn't positive (an end radius may
    /// be zero).</exception>
    /// <exception cref="ArgumentException">A default frame.</exception>
    public static Result<Wire> Helix(in Frame3D frame, double radius, double pitch, double height, HelixOptions? options = null)
    {
        options ??= HelixOptions.Default;
        MakerOutcome.Positive(radius, nameof(radius));
        MakerOutcome.Positive(pitch, nameof(pitch));
        MakerOutcome.Positive(height, nameof(height));
        MakerOutcome.Valid(frame, nameof(frame));
        double endRadius = options.EndRadius ?? radius;
        if (!(endRadius >= 0) || double.IsInfinity(endRadius))
        {
            throw new KernelArgumentOutOfRangeException(nameof(options), endRadius, "The end radius must be zero or more.");
        }
        MakerOutcome.Positive(options.Tolerance, nameof(options));
        // Kerf (decision 2797): watched for approximations kept past their tolerance, as every public boundary is
        CoordinateSystem axes = new(frame);
        return InexactFits.Watched(() => Helix(axes, radius, endRadius, pitch, height, options));
    }

    private static Result<Wire> Helix(CoordinateSystem axes, double radius, double endRadius, double pitch, double height, HelixOptions options)
    {
        var builder = new BuilderHelix();
        var heights = new NCollection_Array1<double>(1, 1) { [1] = height };
        var pitches = new NCollection_Array1<double>(1, 1) { [1] = pitch };
        var isPitches = new NCollection_Array1<bool>(1, 1) { [1] = true };
        builder.SetParameters(axes, 2 * radius, 2 * endRadius, heights, pitches, isPitches);
        builder.SetApproxParameters(options.Tolerance, options.MaxDegree, options.Continuity);
        try
        {
            builder.Perform();
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return Result<Wire>.Failure(FailureDiagnostics.ToDiagnostic(e));
        }
        if (builder.ErrorStatus() != 0)
        {
            return Result<Wire>.Failure(Diagnostic.Error(ConstructionDiagnostics.HelixFailed, builder.ErrorStatus() switch
            {
                2 => "The helix couldn't be approximated.",
                3 => "An edge of the helix couldn't be made.",
                10 => "The helix starts too close to its axis.",
                11 => "The helix's pitch is below the tolerance.",
                12 => "The helix's height is below the tolerance.",
                13 => "The helix's taper is too steep.",
                int status => $"The helix couldn't be built (status {status}).",
            }));
        }
        var wire = (Wire)builder.Shape();
        return builder.WarningStatus() != 0
            ? Result<Wire>.Success(wire, [Diagnostic.Warning(ConstructionDiagnostics.HelixToleranceExceeded,
                $"The helix is approximated to {builder.ToleranceReached():G3}, not {options.Tolerance:G3}.")])
            : wire;
    }

    /// <summary>The profile (a wire or a vertex) swept along <paramref name="path"/>.</summary>
    public static Result<ShapeWithHistory<Shape>> Sweep(Shape profile, Wire path, SweepOptions? options = null,
                                             IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        Sweep([profile], path, options, progress, cancellationToken);

    /// <summary>A sweep through several profiles (wires or vertices) placed along <paramref name="path"/>.</summary>
    /// <remarks>
    /// The corrected Frenet frame can fail where others work (OCCT #1630: its binormal turns over on some planar curves,
    /// decision 3381), so by default the others are tried: see <see cref="SweepOptions.TryOtherFrames"/>.
    /// </remarks>
    /// <exception cref="ArgumentException">No profiles, a profile that isn't a wire or a vertex, or a frame option
    /// missing its value.</exception>
    public static Result<ShapeWithHistory<Shape>> Sweep(IReadOnlyList<Shape> profiles, Wire path, SweepOptions? options = null,
                                             IProgress<double>? progress = null, CancellationToken cancellationToken = default) =>
        // Kerf (decision 3010): inside the scope every public boundary opens, so an expected failure on the way is its
        // failure and a fit kept past its tolerance its warning, never a throw
        InexactFits.Watched(() => SweepNearOrigin(profiles, path, options, progress, cancellationToken));

    // Kerf (decision 3602): far from the origin, swept near it and moved back, the profiles and the path moved together.
    // Not with an auxiliary path or a fixed frame, placed by the options, which would have to move too
    private static Result<ShapeWithHistory<Shape>> SweepNearOrigin(IReadOnlyList<Shape> profiles, Wire path, SweepOptions? options,
                                                                  IProgress<double>? progress, CancellationToken cancellationToken)
    {
        if (profiles is null || profiles.Count == 0 || profiles.Any(static p => p.IsDefault) || path.IsDefault
            || options is { AuxiliaryPath: not null } or { FixedFrame: not null })
        {
            return SweepWatched(profiles!, path, options, progress, cancellationToken);
        }
        var builder = new BrepBuilder();
        var together = new Compound();
        builder.MakeCompound(ref together);
        foreach (Shape profile in profiles)
        {
            builder.Add(together, profile);
        }
        builder.Add(together, path);
        if (LocalFrame.Shift(together) is not { } shift)
        {
            return SweepWatched(profiles, path, options, progress, cancellationToken);
        }
        return LocalFrame.Run(together, shift, (_, toLocal) =>
            SweepWatched([.. profiles.Select(toLocal)], (Wire)toLocal(path), options, progress, cancellationToken),
            () => SweepWatched(profiles, path, options, progress, cancellationToken),
            static error => LocalFrame.AccuracyFailure(error, ConstructionDiagnostics.SweepFailed, ConstructionDiagnostics.TransformFailed),
            (options ?? SweepOptions.Default).CheckResult);
    }

    private static Result<ShapeWithHistory<Shape>> SweepWatched(IReadOnlyList<Shape> profiles, Wire path, SweepOptions? options = null,
                                             IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        options ??= SweepOptions.Default;
        Result<ShapeWithHistory<Shape>> first = SweepInFrame(profiles, path, options, progress, cancellationToken);
        if (first.IsSuccess || !options.TryOtherFrames || options.Frame != SweepFrame.CorrectedFrenet)
        {
            return first.IsSuccess ? first : ClosingTurnSaid(first, profiles, path, options);
        }

        foreach ((SweepFrame frame, DiagnosticCode code, string name) in OtherFrames)
        {
            Result<ShapeWithHistory<Shape>> other = SweepInFrame(profiles, path, options with { Frame = frame }, null, cancellationToken);
            // A retry is only worth having if it's right
            if (other.TryGetValue(out var built) && new Analyzer(built.Shape, true, true).IsValid())
            {
                string why = first.Error?.Message ?? "it failed";
                return Result<ShapeWithHistory<Shape>>.Success(built, [.. other.Diagnostics, Diagnostic.Warning(code,
                    $"The sweep used the {name} frame, as the corrected Frenet frame couldn't make it: {why}")]);
            }
        }

        return ClosingTurnSaid(first, profiles, path, options);
    }

    /// <summary>
    /// Kerf (decision 3382): a failed sweep of closed profiles round a closed spine whose frame comes back turned says so,
    /// with the angle: the section can't meet itself where the spine closes, whatever the spine's corners. OCCT measured
    /// the turn (<c>TransformInG0Law</c>) and threw it away, and the failure read as a fault of the shapes. In the
    /// minimal-twist frame, which spreads the turn along the spine, a failure round a closed spine with corners is
    /// <see cref="ConstructionDiagnostics.SweepClosedCornersTurned"/> (decision 3390).
    /// </summary>
    private static Result<ShapeWithHistory<Shape>> ClosingTurnSaid(Result<ShapeWithHistory<Shape>> failed, IReadOnlyList<Shape> profiles,
                                                                   Wire spine, SweepOptions options)
    {
        if (failed.Error is not { } error || options.Frame is SweepFrame.Fixed or SweepFrame.Auxiliary
            || !profiles.All(static p => p.Type == ShapeKind.Wire && Tool.IsClosed(p)))
        {
            return failed;
        }

        if (options.Frame == SweepFrame.MinimalTwist)
        {
            return CornersTurnedSaid(failed, error, spine, options);
        }

        double? turn;
        try
        {
            turn = ClosingTurn(spine, options)?.Turn;
        }
        catch (Exception e) when (e is not OperationCanceledException)
        {
            return failed;
        }

        if (turn is not { } angle || Math.Abs(angle) <= 1e-6)
        {
            return failed;
        }

        Diagnostic said = error with
        {
            Message = error.Message + FormattableString.Invariant(
                $" The spine is closed, and round it the sweep's frame comes back turned by {angle * 180 / Math.PI:G6}°, so the section can't meet itself where the spine closes: the minimal-twist frame spreads that turn along a spine without corners."),
        };
        said = said.WithValue("closing-turn", angle * 180 / Math.PI);
        ImmutableArray<Diagnostic> diagnostics = [.. failed.Diagnostics.Select(d => ReferenceEquals(d, error) ? said : d)];
        return failed.TryGetInvalid(out ShapeWithHistory<Shape>? invalid)
            ? Result<ShapeWithHistory<Shape>>.Invalid(invalid, diagnostics)
            : Result<ShapeWithHistory<Shape>>.Failure(diagnostics);
    }

    /// <summary>
    /// Kerf (decision 3390, review 1's S3): a failed minimal-twist sweep round a closed spine with corners, whose frame
    /// comes back turned, is <see cref="ConstructionDiagnostics.SweepClosedCornersTurned"/>. The turn is spread along the
    /// spine, so the frame does come back to itself, but the section then turns about each straight edge, and OCCT's
    /// corners (right or round) don't trim tubes that turn: every such spine the review and its probes tried failed, as
    /// crossing itself or invalid, the closed 3D pentagon (0,0,0), (20,0,3), (26,15,−2), (10,25,5), (−6,14,0) under every
    /// rule. The same spine with its corners filleted builds, and so does one with corners whose frame comes back
    /// untwisted. The failure is said as what it is, with the turn and the corners; any such sweep that does build is kept.
    /// </summary>
    private static Result<ShapeWithHistory<Shape>> CornersTurnedSaid(Result<ShapeWithHistory<Shape>> failed, Diagnostic error,
                                                                     Wire spine, SweepOptions options)
    {
        double? closing;
        (int Count, (Point3D Point, double Turn) Sharpest)? corners;
        try
        {
            if (TwistRate(spine, options, out closing) == 0 || closing is null)
            {
                return failed;
            }

            corners = Corners(Prepared(spine, options, 0), options);
        }
        catch (Exception e) when (e is not OperationCanceledException)
        {
            return failed;
        }

        if (corners is not { } found)
        {
            return failed;
        }

        double degrees = closing.Value * 180 / Math.PI;
        Diagnostic said = Diagnostic.Error(ConstructionDiagnostics.SweepClosedCornersTurned, FormattableString.Invariant(
            $"The sweep's path is closed and has {found.Count} corner{(found.Count == 1 ? "" : "s")}, and round it the minimal-twist frame comes back turned by {degrees:G6}°, which the sweep spreads along the path, turning the section about each straight edge; the corners can't be cut where the section turns, so the sweep failed ({error.Message}). Fillet the path's corners (a closed path without corners spreads the turn and builds), or sweep the path open."))
            .WithValue("closing-turn", degrees).WithValue("corners", found.Count);
        ImmutableArray<Diagnostic> diagnostics = [.. failed.Diagnostics.Select(d => ReferenceEquals(d, error) ? said : d)];
        return failed.TryGetInvalid(out ShapeWithHistory<Shape>? invalid)
            ? Result<ShapeWithHistory<Shape>>.Invalid(invalid, diagnostics)
            : Result<ShapeWithHistory<Shape>>.Failure(diagnostics);
    }

    /// <summary>
    /// Kerf (decisions 3381, 3382): the frames a sweep along <paramref name="spine"/> with <paramref name="options"/> places
    /// its sections in, after its corners are treated, as the sweep itself computes them: for each edge of the spine in
    /// order, <paramref name="perEdge"/> + 1 frames evenly over its parameter range, and the closed spine's closing turn.
    /// </summary>
    /// <remarks>Measured on the sweep's own location law, prepared without building. The point of each frame is the spine's.</remarks>
    /// <exception cref="ArgumentException">A frame option missing its value, or <paramref name="perEdge"/> under 1.</exception>
    public static Result<SweepPathFrames> PathFrames(Wire spine, SweepOptions? options = null, int perEdge = 64)
    {
        options ??= SweepOptions.Default;
        MakerOutcome.NotNull(spine, nameof(spine));
        if (perEdge < 1)
        {
            throw new KernelArgumentOutOfRangeException(nameof(perEdge), perEdge, "At least one step to each edge.");
        }

        return InexactFits.Watched(() =>
        {
            try
            {
                double rate = TwistRate(spine, options, out double? closing);
                MakePipeShell pipe = Prepared(spine, options, rate);
                var edges = pipe.LawFrames(perEdge).Select(law => law.Select(Framed).ToImmutableArray()).ToImmutableArray();
                return Result<SweepPathFrames>.Success(new SweepPathFrames(edges, closing is { } turned ? Angle.FromRadians(turned) : null, pipe.SpineLength()));
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
            {
                return Result<SweepPathFrames>.Failure(FailureDiagnostics.ToDiagnostic(e));
            }
        });

        static CurveFrame Framed(Transform3D m) => new(new Point3D(m.Value(1, 4), m.Value(2, 4), m.Value(3, 4)),
                                                       new Vector3D(m.Value(1, 3), m.Value(2, 3), m.Value(3, 3)),
                                                       new Vector3D(m.Value(1, 1), m.Value(2, 1), m.Value(3, 1)),
                                                       new Vector3D(m.Value(1, 2), m.Value(2, 2), m.Value(3, 2)));
    }

    /// <summary>
    /// Kerf (decision 3384): what a sweep of <paramref name="profiles"/> along <paramref name="spine"/> with
    /// <paramref name="options"/> will meet, measured on its own laws without building it: its tightest bend against the
    /// sections' reach towards the centre of curvature (proved below 1, or found at or past it), the spine's joins and the
    /// sections' reach into each, and the frames' twist.
    /// </summary>
    /// <remarks>A bend whose ratio is 1 or more folds the sweep back through itself; one left unproved
    /// (<see cref="SweepBend.Proven"/> false) is a doubt, not a fold.</remarks>
    /// <exception cref="ArgumentException">No profiles, or a frame option missing its value.</exception>
    public static Result<SweepMeasure> Measure(IReadOnlyList<Shape> profiles, Wire spine, SweepOptions? options = null)
    {
        options ??= SweepOptions.Default;
        KernelArgumentNullException.ThrowIfNull(profiles);
        MakerOutcome.NotNull(spine, nameof(spine));
        Shape[] sections = Sections(profiles, nameof(profiles));
        return InexactFits.Watched(() =>
        {
            try
            {
                double rate = TwistRate(spine, options, out double? closing);
                var pipe = new MakePipeShell(spine);
                FrameOf(options, rate)(pipe);
                foreach (Shape section in sections)
                {
                    pipe.Add(section, options.MoveProfileToPath, options.TurnProfileNormalToPath);
                }

                SetCorners(pipe, options);
                pipe.PrepareOnly();
                return Result<SweepMeasure>.Success(SweepMeasures.Measure(sections, spine, options, pipe, closing));
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
            {
                return Result<SweepMeasure>.Failure(FailureDiagnostics.ToDiagnostic(e));
            }
        });
    }

    // A pipe shell on the spine with the options' frame and corners, a stand-in section placed and its laws prepared
    private static MakePipeShell Prepared(Wire spine, SweepOptions options, double rate)
    {
        var pipe = new MakePipeShell(spine);
        FrameOf(options, rate)(pipe);
        // Any wire will do: only the laws are wanted, and a section is what prepares them
        var adaptor = new WireCurveAdaptor(spine);
        var start = adaptor.EvalD1(adaptor.FirstParameter());
        Vector3D along = start.D1.Normalized();
        Vector3D across = Math.Abs(along.Z) < 0.9 ? new Vector3D(0, 0, 1) : new Vector3D(1, 0, 0);
        Vector3D side = along.Cross(across).Normalized();
        Wire stand = ShapeFactory.Polygon([start.Point, start.Point.Translated(side)]).Value;
        pipe.Add(stand, options.MoveProfileToPath, options.TurnProfileNormalToPath);
        SetCorners(pipe, options);
        pipe.PrepareOnly();
        return pipe;
    }

    private static void SetCorners(MakePipeShell pipe, SweepOptions options)
    {
        // The corner angle is the transition's (OCCT's angmin), which decides where the law is left discontinuous for a
        // corner to fill and below which a turn is smoothed by tilting; the approximation's angular tolerance is left as
        // it was, as it governs the swept surfaces' fit too
        pipe.SetTolerance(options.Tolerance);
        pipe.TurnCircles = options.TurnCircles ?? true;
        if (options.CornerAngle is { } corner)
        {
            pipe.SetTransitionMode(options.Transition, corner.Radians);
        }
        else
        {
            pipe.SetTransitionMode(options.Transition);
        }
    }

    /// <summary>The closing turn round a closed spine, in radians from the first frame to the last carried across the closing
    /// join (null for an open spine), and the spine's length.</summary>
    private static (double Turn, double Length)? ClosingTurn(Wire spine, SweepOptions options)
    {
        if (!Closed(spine))
        {
            return null;
        }

        MakePipeShell pipe = Prepared(spine, options, 0);
        List<List<Transform3D>> laws = pipe.LawFrames(1);
        Transform3D a = laws[0][0], b = laws[^1][^1];
        Vector3D t0 = new(a.Value(1, 3), a.Value(2, 3), a.Value(3, 3)), n0 = new(a.Value(1, 1), a.Value(2, 1), a.Value(3, 1));
        Vector3D t1 = new(b.Value(1, 3), b.Value(2, 3), b.Value(3, 3)), n1 = new(b.Value(1, 1), b.Value(2, 1), b.Value(3, 1));
        Vector3D carried = MinimalTwist.Transported(n1, t1, t0);
        return (MinimalTwist.Angle(t0, n0, carried), pipe.SpineLength());
    }

    // The minimal-twist frame's rate round a closed spine (decision 3382): the closing turn wrapped into (−π, π], spread
    // evenly by length so that the frame comes back to itself; 0 otherwise
    private static double TwistRate(Wire spine, SweepOptions options, out double? closing)
    {
        closing = null;
        if (options.Frame != SweepFrame.MinimalTwist || ClosingTurn(spine, options) is not { } turn || !(turn.Length > 0))
        {
            return 0;
        }

        double angle = Math.IEEERemainder(turn.Turn, 2 * Math.PI);
        if (angle <= -Math.PI)
        {
            angle += 2 * Math.PI;
        }

        closing = angle;
        return Math.Abs(angle) <= 1e-12 ? 0 : -angle / turn.Length;
    }

    private static bool Closed(Wire spine)
    {
        // A spine of degenerate edges alone has no curve to close (the sweep fails on it as before)
        bool curved = false;
        for (var edges = new Kerf.Engine.Topology.Tools.WireExplorer(spine); edges.More() && !curved; edges.Next())
        {
            curved = !Tool.Degenerated(edges.Current());
        }

        if (!curved)
        {
            return false;
        }

        var adaptor = new WireCurveAdaptor(spine);
        return Tool.IsClosed(spine) || adaptor.EvalD0(adaptor.FirstParameter()).DistanceTo(adaptor.EvalD0(adaptor.LastParameter())) <= Tolerances.Linear;
    }

    private static readonly (SweepFrame Frame, DiagnosticCode Code, string Name)[] OtherFrames =
    [
        (SweepFrame.Frenet, ConstructionDiagnostics.SweptWithFrenet, "Frenet"),
        (SweepFrame.Discrete, ConstructionDiagnostics.SweptWithDiscrete, "discrete"),
    ];

    // How far past the tolerance asked (or the surface's error, or the least a shape stores) a swept face's stored tolerance
    // may be before that is said: the rounding of a tolerance stored, not a margin (decision 3603)
    private const double GrownShare = 1.01;

    private static Result<ShapeWithHistory<Shape>> SweepInFrame(IReadOnlyList<Shape> profiles, Wire spine, SweepOptions options,
                                                     IProgress<double>? progress, CancellationToken cancellationToken)
    {
        Result<ShapeWithHistory<Shape>> made = SweepPaired(profiles, spine, options, progress, cancellationToken, out bool turned);
        if (made.IsSuccess || !turned || options.TurnCircles is not null)
        {
            return made;
        }

        // Kerf (decision 3660): turned circles can fail where the same circles as given sweep
        Result<ShapeWithHistory<Shape>> given = SweepPaired(profiles, spine, options with { TurnCircles = false }, null, cancellationToken, out _);
        return given.IsSuccess ? given : made;
    }

    private static Result<ShapeWithHistory<Shape>> SweepPaired(IReadOnlyList<Shape> profiles, Wire spine, SweepOptions options,
                                                     IProgress<double>? progress, CancellationToken cancellationToken, out bool turned)
    {
        turned = false;
        KernelArgumentNullException.ThrowIfNull(profiles);
        MakerOutcome.NotNull(spine, nameof(spine));
        Shape[] sections = Sections(profiles, nameof(profiles));
        Shape[] inputs = [.. sections, spine];
        // Kerf (decision 3650): a vertex section (a tip) closes the sweep by itself, so closed wires and vertices make a solid;
        // a sweep to a point was left an open shell of half a cone's volume, a success
        bool closed = sections.Any(static s => s.Type == ShapeKind.Wire)
                      && sections.All(static s => s.Type == ShapeKind.Vertex || s.Type == ShapeKind.Wire && Tool.IsClosed(s));
        if (TolerancePastSize(sections, spine) is { } refused)
        {
            return Result<ShapeWithHistory<Shape>>.Failure(refused);
        }
        Action<MakePipeShell> frame = FrameOf(options, TwistRate(spine, options, out _));
        MakePipeShell? built = null;
        // Whether the sweep turned its section round a corner (decision 3385), which pinches its inner side there by design
        bool cornersTransformed = false;
        Result<ShapeWithHistory<Shape>> result = EngineOperation.Run<Shape>(range =>
        {
            var pipe = new MakePipeShell(spine) { OrientsByCaps = true };
            built = pipe;
            frame(pipe);
            foreach (Shape section in sections)
            {
                pipe.Add(section, options.MoveProfileToPath, options.TurnProfileNormalToPath);
            }
            SetCorners(pipe, options);
            try
            {
                pipe.Build(range);
            }
            catch (Kerf.Engine.Construction.Filling.Sweep.CornerNearAxisException near)
            {
                // Kerf (decision 3684): a corner too near the axis to sweep, said as the sweep's failure
                return new EngineOutcome(false, static () => default, Failure: Diagnostic.Error(ConstructionDiagnostics.SweepFailed, near.Message));
            }

            if (pipe.IsDone && options.MakeSolid && closed && !pipe.MakeSolid())
            {
                return new EngineOutcome(false, static () => default,
                                         Failure: Diagnostic.Error(ConstructionDiagnostics.NotSolid, "The sweep couldn't be closed into a solid."));
            }
            if (!pipe.IsDone)
            {
                return MakerOutcome.Done(pipe, inputs, () => StatusDiagnostics.ToDiagnostic(pipe.GetStatus()));
            }
            // The swept surface is OCCT's approximation, kept whatever its error, which widens the edges' tolerances to
            // match: honest, but silent, so an error past the tolerance asked is said (decision 2793)
            if (pipe.ErrorOnSurface() > options.Tolerance)
            {
                InexactFits.Report(pipe.ErrorOnSurface(), options.Tolerance, "the swept surface");
            }
            // Kerf (decision 84606): a corner inside one of the path's edges is swept through, and smoothed over
            if (SweepKinks.Worst(pipe, sections.Length == 1) is { } kink && kink.Off > options.Tolerance)
            {
                InexactFits.Report(kink.Off, options.Tolerance, FormattableString.Invariant(
                    $"the corner inside an edge of the sweep's path near ({kink.Point.X:G6}, {kink.Point.Y:G6}, {kink.Point.Z:G6}), where it turns by {kink.Turn * 180 / Math.PI:G3}° and was swept through, so smoothed over there and along the stretches beside it,"));
            }
            // Kerf (decision 84609): a sliver left on the inside of a rounded corner, within what its vertex states
            if (pipe.InsideLoose > options.Tolerance)
            {
                InexactFits.Report(pipe.InsideLoose, options.Tolerance, "the inside of a rounded corner, where the legs' sides end that far apart,");
            }
            // Kerf (tolerance census, decision 3388): the corners' fillings (Sweep.BuildEdge, Sweep.BuildFace) stored edge
            // and face tolerances of 0.3 to 0.85 where 1e-4 was asked, silently: a tolerance grown past ten times the one
            // asked (and than the least tolerance a shape stores, Precision.Confusion), the surface's own error and the inputs'
            // is said, as a fit kept past its tolerance is
            double grown = LargestTolerance(pipe.Shape());
            double least = Math.Max(options.Tolerance, global::Kerf.Engine.Foundation.Precision.Confusion());
            double allowed = Math.Max(10 * least, Math.Max(pipe.ErrorOnSurface(), inputs.Max(LargestTolerance)));
            // Kerf (decision 3603): and a face's, past the tolerance asked at all, as the option promises: 1e8 from the origin
            // a sweep asked for 1e-7 stored 4.8e-7 on its faces, its surface's own error within 1e-7, and said nothing. Faces
            // only: an edge's or a vertex's tolerance a little past the face's is SameParameter's ordinary margin
            double faces = Tool.MaxTolerance(pipe.Shape(), ShapeKind.Face);
            double facesAllowed = GrownShare * Math.Max(least, Math.Max(pipe.ErrorOnSurface(), inputs.Max(LargestTolerance)));
            if (grown > allowed)
            {
                InexactFits.Report(grown, options.Tolerance, "the sweep's edges and faces, whose stored tolerances grew (the corners' fillings grow them)");
            }
            else if (faces > facesAllowed)
            {
                InexactFits.Report(faces, options.Tolerance, "the sweep's faces, whose stored tolerances grew past it (far from the origin the coordinates' rounding grows them)");
            }
            // A sweep through several sections is measured against each, as nothing in OCCT's algorithm makes sure it passes
            // through them (decision 2917); a single section is where the sweep starts, so it does
            Diagnostic? misses = sections.Length > 1 ? MissedSection(pipe, options.Tolerance) : null;
            Diagnostic? transformed = options.Transition == TransitionMode.Transformed ? TransformedCorners(pipe, options) : null;
            cornersTransformed = transformed is not null;
            // Kerf (decisions 84607, 84609): a corner the sweep couldn't make is an error of the checks below; unchecked, it is said
            Diagnostic? corner = !options.CheckResult && (pipe.CutLost ?? pipe.InsideFilled) is { } uncut
                ? Diagnostic.Warning(ConstructionDiagnostics.SweepFailed, uncut
                    + " The sweep wasn't to be checked, so what was made is given, but its shape and its volume are wrong at that corner, even if it is found valid.") : null;
            Diagnostic[] warnings = [.. new[] { misses, transformed, corner }.OfType<Diagnostic>()];
            // Checked below, a fold first: a folded sweep can be valid, and the fold is what went wrong (decision 2866)
            EngineOutcome outcome = new(true, pipe.Shape, MakerOutcome.HistoryOf(new PipeHistory(pipe, sections), inputs),
                                        Warnings: warnings.Length == 0 ? default : [.. warnings]);
            return options.CheckResult ? outcome with { Valid = true } : outcome;
        }, Failure, progress, cancellationToken, options.CheckResult ? "The sweep's result" : null,
           // Kerf (decision 84607): first, as the search for folds may not end on legs that weren't cut
           made => CornerProblem(built?.CutLost)
                   ?? SurfaceFolds.Problem(made, ConstructionDiagnostics.SweepFolds, "sweep", SweepAdvice)
                   // Kerf (decision 3386): the path coming back on itself, proved clear or the surfaces intersected
                   // (a single straight edge can't come back on itself: review 2)
                   ?? (built is null || built.Location is { LawCount: 1 } one && SweepMeasures.Straight(one)
                       ? null : SweepCrossing.Problem(built, SweepMeasures.ReachOf(built), options.Tolerance, SweepAdvice))
                   ?? Validity.Problem(made, "The sweep's result")
                   ?? (options.MakeSolid ? EnclosesNothing(made, "The sweep", ConstructionDiagnostics.SweepFolds) : null)
                   // Kerf (decisions 3647, 3648): a pinch across a sample with no normal, then a side through a cap,
                   // last so the checks above keep their reason; not where corners were transformed, whose inner side
                   // pinches at the corner by design and is warned of (SweepTransformedCorner, decision 3385)
                   ?? (cornersTransformed ? null : SurfaceFolds.PinchProblem(made, ConstructionDiagnostics.SweepFolds, "sweep", SweepAdvice))
                   ?? (cornersTransformed ? null : SurfaceFolds.CapProblem(made, ConstructionDiagnostics.SweepFolds, "sweep", SweepAdvice))
                   // Kerf (decision 84610): a corner, rounded or mitred, through another part of the sweep, its ends among them
                   ?? (built is null ? null : SweepParts.Problem(built, made, options.Tolerance, SweepAdvice))
                   // Kerf (decision 84610): two legs that lie on each other, whose faces cross nowhere
                   ?? (built is null || made.Type != ShapeKind.Solid ? null : SweepOverlaid.Problem(built, sections.Length == 1, options.Tolerance, SweepAdvice))
                   // Kerf (decision 84609): last, so that a fault the checks above find is said as before
                   ?? CornerProblem(built?.InsideFilled));
        turned = built is { CirclesTurned: true };
        return result;
    }

    private static Diagnostic? CornerProblem(string? said) =>
        said is null ? null : Diagnostic.Error(ConstructionDiagnostics.SweepFailed, said);

    /// <summary>
    /// Kerf (decision 3385): the warning for a sweep made with <see cref="TransitionMode.Transformed"/> whose spine has a
    /// corner, a join of its location law turning by more than the corner angle; null for none. Transformed turns the
    /// section round such a join, and the volume near it is wrong.
    /// </summary>
    private static Diagnostic? TransformedCorners(MakePipeShell pipe, SweepOptions options)
    {
        if (Corners(pipe, options) is not { } found)
        {
            return null;
        }

        var (corners, worst) = found;
        double degrees = worst.Turn * 180 / Math.PI;
        return Diagnostic.Warning(ConstructionDiagnostics.SweepTransformedCorner, FormattableString.Invariant(
            $"The sweep's path has {corners} corner{(corners == 1 ? "" : "s")}, the sharpest at ({worst.Point.X:G6}, {worst.Point.Y:G6}, {worst.Point.Z:G6}) turning by {degrees:G6}°, and TransitionMode.Transformed turns the section round a corner rather than cutting it there, so the solid's volume near it is wrong, more so the sharper it is (a disc round a 90° corner came out 50% short there). Use TransitionMode.RightCorner or TransitionMode.RoundCorner."))
            .WithValue("corners", corners).WithValue("degrees", degrees);
    }

    // The joins of the location law turning by more than the corner angle (the closing one of a closed spine counted), and
    // the sharpest; null for none
    private static (int Count, (Point3D Point, double Turn) Sharpest)? Corners(MakePipeShell pipe, SweepOptions options)
    {
        if (pipe.Location is not { } location)
        {
            return null;
        }

        double least = options.CornerAngle?.Radians ?? 1e-2;
        int count = location.LawCount, corners = 0;
        bool closed = location.IsClosed();
        (Point3D Point, double Turn)? sharpest = null;
        for (int k = 1; k < count || (closed && k == count && count > 1); k++)
        {
            int next = k == count ? 1 : k + 1;
            location.Law(k).GetDomain(out _, out double last);
            location.Law(next).GetDomain(out double first, out _);
            var end = location.Law(k).GetCurve()!.EvalD1(last);
            var start = location.Law(next).GetCurve()!.EvalD1(first);
            Vector3D t0 = end.D1.Normalized(), t1 = start.D1.Normalized();
            double turn = Math.Atan2(t0.Cross(t1).Magnitude, t0.Dot(t1));
            if (turn > least)
            {
                corners++;
                if (sharpest is null || turn > sharpest.Value.Turn)
                {
                    sharpest = (end.Point, turn);
                }
            }
        }

        return sharpest is { } worst ? (corners, worst) : null;
    }

    private static double LargestTolerance(Shape shape) =>
        Math.Max(Tool.MaxTolerance(shape, ShapeKind.Vertex), Math.Max(Tool.MaxTolerance(shape, ShapeKind.Edge), Tool.MaxTolerance(shape, ShapeKind.Face)));

    // The warning for a sweep that passes further from one of its sections than its tolerance, the furthest; null for none
    private static Diagnostic? MissedSection(MakePipeShell pipe, double tolerance)
    {
        List<Shape> placed;
        double largest;
        int section;
        try
        {
            placed = pipe.PlacedSections();
            Shape swept = pipe.Shape();
            // Below a hundredth of the tolerance the figure isn't reported, so a sample's search may stop there
            (largest, section) = SectionDeviation.Measure(swept, placed, tolerance / 100, Caps(pipe, swept));
        }
        catch (Exception e) when (e is not OperationCanceledException)
        {
            // The sweep is built; that it couldn't be measured is said, and it is kept, as an approximation that couldn't
            // be proved is (decision 2793). No figure: a diagnostic's values are finite
            return Diagnostic.Warning(ConstructionDiagnostics.SweepMissesSection, FormattableString.Invariant(
                    $"The sweep couldn't be measured against its sections, so it may not pass through them: {e.Message}"))
                .WithValue("tolerance", tolerance);
        }
        if (section < 0 || largest <= tolerance)
        {
            return null;
        }
        if (!double.IsFinite(largest))
        {
            // A sample no face's distance was found for (or NaN): unmeasured, said so, never a figure (lane FIN, decision 3485)
            return Diagnostic.Warning(ConstructionDiagnostics.SweepMissesSection, FormattableString.Invariant(
                    $"The sweep couldn't be measured against section {section + 1} of {placed.Count}: a point of it has no distance found from the sweep, so the sweep may not pass through it."))
                .WithValue("tolerance", tolerance).WithValue("section", section + 1);
        }
        return Diagnostic.Warning(ConstructionDiagnostics.SweepMissesSection, FormattableString.Invariant(
                $"The sweep passes up to {largest:G3} from section {section + 1} of {placed.Count}, further than its tolerance of {tolerance:G3}, so it doesn't pass through that section."))
            .WithValue("largest", largest).WithValue("tolerance", tolerance).WithValue("section", section + 1);
    }

    // The solid's caps, the faces bounded by the sweep's first and last sections alone: a section at an end lies in its cap,
    // so measured against it the sweep's own end would never be seen to stray (decision 2917)
    private static HashSet<Shape> Caps(MakePipeShell pipe, in Shape swept)
    {
        var ends = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Shape end in (ReadOnlySpan<Shape>)[pipe.FirstShape(), pipe.LastShape()])
        {
            if (end.IsDefault)
            {
                continue;
            }
            for (var edges = new Explorer(end, ShapeKind.Edge); edges.More(); edges.Next())
            {
                ends.Add(edges.Current());
            }
        }
        var caps = new HashSet<Shape>(ShapeHasher.Instance);
        for (var faces = new Explorer(swept, ShapeKind.Face); faces.More(); faces.Next())
        {
            bool cap = true;
            for (var edges = new Explorer(faces.Current(), ShapeKind.Edge); edges.More() && cap; edges.Next())
            {
                cap = ends.Contains(edges.Current());
            }
            if (cap)
            {
                caps.Add(faces.Current());
            }
        }
        return caps;
    }

    private const string LoftAdvice = "Its sections may be too few or too far apart for a smooth loft between them, or turned so that the loft has to "
                                      + "twist through itself: more sections, a ruled loft, or sections turned alike may build it.";

    private const string SweepAdvice = "The profile may be too large for the path's bends, or the path may cross itself: a smaller profile or a gentler bend "
                                       + "may build it.";

    // OCCT #304 and #302 (decision 2357): a profile written by FreeCAD with a vertex of tolerance 2e8, a hundred
    // million times its width, made the sweep's vertices at both ends of the spine one vertex, and its last edge then
    // failed with a construction error that said nothing of why. A profile or spine whose tolerance is larger than
    // itself covers its whole shape, so the sweep refuses it and says so; with a sane tolerance the same sweep is made.
    private static Diagnostic? TolerancePastSize(Shape[] sections, Wire spine)
    {
        for (int i = 0; i <= sections.Length; i++)
        {
            Shape shape = i < sections.Length ? sections[i] : spine;
            if (shape.Type == ShapeKind.Vertex)
            {
                continue;
            }
            double tolerance = 0;
            for (var vertices = new Explorer(shape, ShapeKind.Vertex); vertices.More(); vertices.Next())
            {
                tolerance = Math.Max(tolerance, Tool.Tolerance((Vertex)vertices.Current()));
            }
            var low = new double[] { double.MaxValue, double.MaxValue, double.MaxValue };
            var high = new double[] { double.MinValue, double.MinValue, double.MinValue };
            for (var edges = new Explorer(shape, ShapeKind.Edge); edges.More(); edges.Next())
            {
                var edge = (Edge)edges.Current();
                tolerance = Math.Max(tolerance, Tool.Tolerance(edge));
                Curve3D? curve = Tool.Curve(edge, out double first, out double last);
                if (curve is null || Tool.Degenerated(edge))
                {
                    continue;
                }
                for (int k = 0; k <= 8; k++)
                {
                    Point3D p = curve.Value(first + (last - first) * k / 8);
                    low[0] = Math.Min(low[0], p.X); low[1] = Math.Min(low[1], p.Y); low[2] = Math.Min(low[2], p.Z);
                    high[0] = Math.Max(high[0], p.X); high[1] = Math.Max(high[1], p.Y); high[2] = Math.Max(high[2], p.Z);
                }
            }
            if (low[0] > high[0])
            {
                continue;
            }
            double size = Math.Sqrt(Math.Pow(high[0] - low[0], 2) + Math.Pow(high[1] - low[1], 2) + Math.Pow(high[2] - low[2], 2));
            if (size > 0 && tolerance > size)
            {
                string what = i < sections.Length ? (sections.Length == 1 ? "The profile" : $"Profile {i + 1}") : "The spine";
                return Diagnostic.Error(DiagnosticCode.InvalidInput, FormattableString.Invariant(
                    $"{what} has a tolerance of {tolerance:G3}, larger than its own size of {size:G3}, so its vertices and edges cover the whole of it and the sweep can't tell its ends apart: repair its tolerances (Fix) first."));
            }
        }
        return null;
    }

    /// <summary>A loft: a surface (or solid) through <paramref name="sections"/> in order, each a wire, or a vertex at
    /// either end.</summary>
    /// <exception cref="ArgumentException">Fewer than two sections, or one that isn't a wire or a vertex.</exception>
    public static Result<ShapeWithHistory<Shape>> Loft(IReadOnlyList<Shape> sections, LoftOptions? options = null,
                                            IProgress<double>? progress = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(sections);
        options ??= LoftOptions.Default;
        Shape[] inputs = Sections(sections, nameof(sections));
        if (inputs.Length < 2)
        {
            throw new KernelArgumentException("A loft needs at least two sections.", nameof(sections));
        }
        // The sections as the loft matched them, for the check of its result (decision 2989)
        IReadOnlyList<Shape>? matched = null;
        return EngineOperation.Run<Shape>(range =>
        {
            var loft = new ThruSections(options.MakeSolid, options.Ruled, options.Tolerance) { LinesByLength = true };
            foreach (Shape section in inputs)
            {
                if (section.Type == ShapeKind.Vertex)
                {
                    loft.AddVertex((Vertex)section);
                }
                else
                {
                    loft.AddWire((Wire)section);
                }
            }
            loft.CheckCompatibility(options.CheckCompatibility);
            loft.SetContinuity(options.Continuity);
            loft.SetParType(options.Parametrization);
            loft.SetMaxDegree(options.MaxDegree);
            loft.SetSmoothing(options.Smoothing);
            loft.Build(range);
            Diagnostic? knots = null;
            if (loft.IsDone)
            {
                // Before the shape is frozen: weights that are only the fit's noise go (decision 3083)
                Shape made = loft.InternalShape();
                LoftWeights.DropNoise(made);
                knots = KnotsMerged(inputs, made);
            }
            EngineOutcome outcome = MakerOutcome.Done(loft, inputs, () => StatusDiagnostics.ToDiagnostic(loft.GetStatus()));
            matched = outcome.IsDone ? loft.MatchedSections() : null;
            if (knots is not null)
            {
                outcome = outcome with { Warnings = [knots] };
            }
            // Checked below, a fold first: a folded loft is often invalid too, and the fold is what went wrong
            return options.CheckResult ? outcome with { Valid = true } : outcome;
        }, Failure, progress, cancellationToken, options.CheckResult ? "The loft's result" : null,
           made => SurfaceFolds.Problem(made, ConstructionDiagnostics.LoftFolds, "loft", LoftAdvice, meshed: options.Ruled, edges: true)
                   ?? Validity.Problem(made, "The loft's result")
                   ?? (options.MakeSolid ? EnclosesNothing(made, "The loft", ConstructionDiagnostics.LoftFolds, exactFirst: true) : null)
                   // last, so that a loft refused above keeps the reason given there (decision 2989)
                   ?? SurfaceFolds.MirroredProblem(made, matched, ConstructionDiagnostics.LoftFolds, "loft", LoftAdvice)
                   // Kerf (decision 3647): a pinch across a sample with no normal, last for the same reason
                   ?? SurfaceFolds.PinchProblem(made, ConstructionDiagnostics.LoftFolds, "loft", LoftAdvice)
                   ?? SurfaceFolds.CapProblem(made, ConstructionDiagnostics.LoftFolds, "loft", LoftAdvice));
    }

    // The loft's surface against its sections' edges, in knots (decision 3082): the warning if the surface has as many as
    // sections of different parameters merge into it
    private static Diagnostic? KnotsMerged(Shape[] sections, in Shape made)
    {
        int sectionKnots = 0;
        foreach (Shape section in sections)
        {
            for (var edges = new Explorer(section, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Curve3D? curve = Tool.Curve((Edge)edges.Current(), out _, out _);
                while (curve is TrimmedCurve3D trimmed)
                {
                    curve = trimmed.BasisCurve;
                }
                if (curve is BSplineCurve3D bspline)
                {
                    sectionKnots = Math.Max(sectionKnots, bspline.InternalKnots().Length());
                }
            }
        }
        int surfaceKnots = 0;
        for (var faces = new Explorer(made, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (Tool.Surface((Face)faces.Current(), out _) is BSplineSurface bspline)
            {
                surfaceKnots = Math.Max(surfaceKnots, Math.Max(bspline.InternalUKnots().Length(), bspline.InternalVKnots().Length()));
            }
        }
        if (!(surfaceKnots > 64 && surfaceKnots > 4 * Math.Max(sectionKnots, sections.Length)))
        {
            return null;
        }
        return Diagnostic.Warning(ConstructionDiagnostics.LoftKnotsMerged, FormattableString.Invariant(
                $"The loft's surface has {surfaceKnots} knots where its sections' edges have at most {sectionKnots}: the sections' curves have different parameters, and the loft merged their knots, which makes everything done with it slower. Interpolate every section through the same parameters (the same count of points at the same parameters), or make the sections' edges with the same knots."))
            .WithValue("surface-knots", surfaceKnots).WithValue("section-knots", sectionKnots);
    }

    /// <summary>The ruled face between two edges (OCCT's <c>BRepFill::Face</c>).</summary>
    public static Result<ShapeWithHistory<Face>> Ruled(Edge first, Edge second)
    {
        MakerOutcome.NotNull(first, nameof(first));
        MakerOutcome.NotNull(second, nameof(second));
        return EngineOperation.Run<Face>(_ => MakerOutcome.Made(Fill.Face(first, second)), Failure, checkedAs: "The ruled face");
    }

    /// <summary>The ruled shell between two wires of as many edges (OCCT's <c>BRepFill::Shell</c>).</summary>
    public static Result<ShapeWithHistory<Shell>> Ruled(Wire first, Wire second)
    {
        MakerOutcome.NotNull(first, nameof(first));
        MakerOutcome.NotNull(second, nameof(second));
        return EngineOperation.Run<Shell>(_ => MakerOutcome.Made(Fill.Shell(first, second)), Failure, checkedAs: "The ruled shell");
    }

    private static Shape[] Sections(IReadOnlyList<Shape> sections, string name)
    {
        if (sections.Count == 0)
        {
            throw new KernelArgumentException("There are no sections.", name);
        }
        foreach (Shape section in sections)
        {
            MakerOutcome.NotNull(section, name);
            if (section.Type is not (ShapeKind.Wire or ShapeKind.Vertex))
            {
                throw new KernelArgumentException($"A section must be a wire or a vertex, not a {section.Type}.", name);
            }
        }
        return [.. sections];
    }

    private static Action<MakePipeShell> FrameOf(SweepOptions options, double rate = 0) => options.Frame switch
    {
        SweepFrame.MinimalTwist => pipe => pipe.SetMode(new MinimalTwist(rate)),
        SweepFrame.CorrectedFrenet => static pipe => pipe.SetMode(false),
        SweepFrame.Frenet => static pipe => pipe.SetMode(true),
        SweepFrame.Discrete => static pipe => pipe.SetDiscreteMode(),
        SweepFrame.Fixed when options.FixedFrame is { } fixedFrame => pipe => pipe.SetMode(fixedFrame),
        SweepFrame.Binormal when options.Binormal is { } binormal => pipe => pipe.SetMode(binormal),
        SweepFrame.Auxiliary when options.AuxiliaryPath is { IsDefault: false } auxiliary =>
            pipe => pipe.SetMode(auxiliary, options.MatchAuxiliaryPathByLength),
        SweepFrame.Fixed or SweepFrame.Binormal or SweepFrame.Auxiliary =>
            throw new KernelArgumentException($"The sweep frame {options.Frame} needs its value in the options.", nameof(options)),
        _ => throw new KernelArgumentOutOfRangeException(nameof(options), options.Frame, "An unknown sweep frame."),
    };

    // An extrusion or revolution built, with its history of the profile's sub-shapes and their caps
    private static EngineOutcome SweepOutcome(MakeSweep sweep, ProgressRange range, Shape profile)
    {
        sweep.Build(range);
        if (!sweep.IsDone)
        {
            return new EngineOutcome(false, static () => default);
        }
        Shape result = sweep.Shape();
        return new EngineOutcome(true, () => result, MakerOutcome.HistoryOf(new SweepHistory(sweep, result), [profile]));
    }

    /// <summary>
    /// A sweep's history: OCCT's, plus where the first and last sections are in the result. The sweep places a copy of each
    /// profile on the spine (decision 926), so the first profile's edges and vertices at the start of the result are copies
    /// OCCT's history names nowhere, and a record would call them new: each is modified into its copy at the start, and
    /// the last profile's generates its copy at the end (Swarf's request 27; decision 2763). A copy is found through what
    /// OCCT does name: the edge of the first section that bounds a face the profile's edge generated, the vertex of it
    /// that ends an edge the profile's vertex generated. Where that isn't exactly one, nothing is added, and the record
    /// leaves the profile's edge unnamed, as before.
    /// </summary>
    private sealed class PipeHistory : History.IAlgorithm
    {
        private readonly MakePipeShell _pipe;
        private readonly Dictionary<Shape, Shape> _first = new(ShapeHasher.Instance);
        private readonly Dictionary<Shape, Shape> _last = new(ShapeHasher.Instance);

        public PipeHistory(MakePipeShell pipe, Shape[] sections)
        {
            _pipe = pipe;
            Shape first = pipe.FirstShape(), last = pipe.LastShape();
            Map(sections[0], first, _first);
            if (!last.IsDefault && !last.IsSame(first))
            {
                Map(sections[^1], last, _last);
            }
        }

        // Each edge and vertex of the profile to its copy in the section at one end, where that is one shape
        private void Map(Shape profile, Shape section, Dictionary<Shape, Shape> into)
        {
            if (profile.IsDefault || section.IsDefault)
            {
                return;
            }
            var sectionEdges = new IndexedSet<Shape>(ShapeHasher.Instance);
            Exploration.MapShapes(section, ShapeKind.Edge, sectionEdges);
            var sectionVertices = new IndexedSet<Shape>(ShapeHasher.Instance);
            Exploration.MapShapes(section, ShapeKind.Vertex, sectionVertices);
            foreach (ShapeKind type in (ReadOnlySpan<ShapeKind>)[ShapeKind.Edge, ShapeKind.Vertex])
            {
                var subs = new IndexedSet<Shape>(ShapeHasher.Instance);
                Exploration.MapShapes(profile, type, subs);
                for (int i = 0; i < subs.Count; i++)
                {
                    Shape sub = subs[i];
                    // What the profile's edge or vertex swept out (faces, or edges), and the copies at this end it touches
                    var touching = new List<Shape>();
                    foreach (Shape swept in _pipe.Generated(sub))
                    {
                        for (var explorer = new Explorer(swept, type); explorer.More(); explorer.Next())
                        {
                            Shape candidate = explorer.Current();
                            if ((type == ShapeKind.Edge ? sectionEdges : sectionVertices).Contains(candidate)
                                && !touching.Any(t => t.IsSame(candidate)))
                            {
                                touching.Add(candidate);
                            }
                        }
                    }
                    if (touching.Count == 1 && !touching[0].IsSame(sub))
                    {
                        into[sub] = touching[0];
                    }
                }
            }
        }

        public bool IsDeleted(in Shape s) => !_first.ContainsKey(s) && !_last.ContainsKey(s) && _pipe.IsDeleted(s);

        public IEnumerable<Shape> Modified(in Shape s)
        {
            IReadOnlyList<Shape> modified = _pipe.Modified(s);
            return _first.TryGetValue(s, out Shape copy) && !modified.Any(m => m.IsSame(copy)) ? [.. modified, copy] : modified;
        }

        public IEnumerable<Shape> Generated(in Shape s)
        {
            IReadOnlyList<Shape> generated = _pipe.Generated(s);
            return _last.TryGetValue(s, out Shape copy) && !generated.Any(g => g.IsSame(copy)) ? [.. generated, copy] : generated;
        }
    }

    /// <summary>
    /// An extrusion's or revolution's history: OCCT's, plus the caps. A sub-shape of the
    /// profile is modified into its first shape (OCCT's <c>FirstShape(S)</c>, the bottom cap of a face, the bottom edge
    /// of an edge) where the sweep rebuilt it, and generates its last shape (the top cap) beside what it swept; only
    /// shapes the result holds, so a whole turn, whose last shapes are its first, adds nothing generated. A revolution
    /// also answers for the edges a whole turn leaves out, which OCCT's history calls deleted.
    /// </summary>
    private sealed class SweepHistory : History.IAlgorithm
    {
        private readonly MakeSweep _sweep;
        private readonly HashSet<Shape> _inResult = new(ShapeHasher.Instance);

        public SweepHistory(MakeSweep sweep, Shape result)
        {
            _sweep = sweep;
            Exploration.MapShapes(result, _inResult);
        }

        public bool IsDeleted(in Shape s) => _sweep.IsDeleted(s);

        public IEnumerable<Shape> Modified(in Shape s)
        {
            List<Shape> modified = [.. _sweep.Modified(s)];
            Shape first = _sweep.CapsOf(s).First;
            if (Holds(first) && !first.IsSame(s) && !modified.Any(m => m.IsSame(first)))
            {
                modified.Add(first);
            }
            return modified;
        }

        public IEnumerable<Shape> Generated(in Shape s)
        {
            List<Shape> generated = [.. _sweep is ApiMakeRevol revol && revol.IsDeleted(s)
                                        ? revol.GeneratedEvenIfUnused(s)
                                        : _sweep.Generated(s)];
            (Shape first, Shape last) = _sweep.CapsOf(s);
            if (Holds(last) && !last.IsSame(s) && !last.IsSame(first) && !generated.Any(g => g.IsSame(last)))
            {
                generated.Add(last);
            }
            return generated;
        }

        private bool Holds(in Shape shape) => !shape.IsDefault && _inResult.Contains(shape);
    }
}
