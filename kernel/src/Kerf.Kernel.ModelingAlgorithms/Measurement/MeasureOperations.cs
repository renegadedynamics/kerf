// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Measurement;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Measurement;

/// <summary>
/// Properties and measurement (docs/api/measurement.md): mass properties, bounding boxes, distances, classification and
/// where a line meets a shape. Each is a C# 14 extension member too, so <c>MeasureOperations.IntegrateVolume(part)</c> and
/// <c>part.IntegrateVolume()</c> both work.
/// </summary>
/// <remarks>
/// Volume, area and length are numbers: OCCT's integration doesn't fail on a valid shape, and on an invalid one the number
/// is what it is. An area, volume or centre asked for to a precision is confirmed to it face by face (decision 2456); where
/// it can't be, each measure fails with <see cref="MeasurementDiagnostics.AccuracyUnconfirmed"/>, saying which face and why
/// (decision 2460): every member here that can meet such a failure returns a <see cref="Result{T}"/> (before 0.11 the forms
/// that returned a number threw it; decision 3008), and an approximation kept past its tolerance on the way is the
/// result's warning (decision 2797). A null shape is misuse (<see cref="ArgumentException"/>).
/// </remarks>
public static class MeasureOperations
{
    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>The volume the shape's faces bound, whatever the shape is (OCCT's <c>BRepGProp::VolumeProperties</c>): zero for a shape
        /// without faces; for an open shell, the signed volume of the cone from the middle of its vertices.</summary>
        /// <returns>The figure, or a failure with <see cref="MeasurementDiagnostics.AccuracyUnconfirmed"/> naming the face and why where it
        /// couldn't be confirmed to the tolerance (decision 2460); an approximation kept past its tolerance on the way is the
        /// result's warning (decision 2797). Before 0.11 it threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<double> IntegrateVolume(MassOptions? options = null) =>
            Warned(ExpectedFailures.Run((shape, options), static a =>
                (a.shape.IntegrateClosedVolumeOrThrow(a.options), UncheckedWarning(a.shape.AsShape(), a.options, Dimension.Volume))));

        // The public figure (decision 3407): the faces' volume, kept for the Boolean check as before, and what
        // closes them across their edges' tolerances, about the same points; failing where the faces don't close at all
        internal double IntegrateClosedVolumeOrThrow(MassOptions? options = null)
        {
            Shape s = NotNull(shape.AsShape());
            double faces = s.IntegrateVolumeOrThrow(options);
            // Most parts' faces close as they are: told at a fraction of their measure's cost, kept with it where it's kept
            bool atHome = KeptVolumes.Keeps(options) && !ParallelVolumes.Current && s.Placement.IsIdentity && s.Orientation == Orientation.Forward;
            if (!(atHome ? KeptVolumes.MayNeedClosingAtHome(s, faces) : EdgeStrips.MayNeedClosing(s, faces, options?.UseTriangulation ?? false)))
            {
                return faces;
            }

            return faces + (atHome ? KeptVolumes.ClosureAtHome(s, options, faces, VolumeClosure) : VolumeClosure(s, options, faces));
        }

        // The throwing form, for the engine's own callers, which catch its failure or run inside an operation's boundary
        // (decision 3008)
        internal double IntegrateVolumeOrThrow(MassOptions? options = null)
        {
            Shape s = NotNull(shape.AsShape());
            // Kerf (decision 3020): a frozen shape's figure with the default options is kept in its own frame, and read back by
            // whoever measures it there again, the same integration of the same faces; not where the faces are asked to be
            // integrated on several threads, which a caller may want to see done
            return KeptVolumes.Keeps(options) && !ParallelVolumes.Current && s.Placement.IsIdentity && s.Orientation == Orientation.Forward
                ? KeptVolumes.AtHome(s, options, IntegratedVolume)
                : IntegratedVolume(s, options);
        }

        /// <summary>The area of the shape's faces (<c>BRepGProp::SurfaceProperties</c>).</summary>
        /// <returns>The figure, or a failure with <see cref="MeasurementDiagnostics.AccuracyUnconfirmed"/> naming the face and why where it
        /// couldn't be confirmed to the tolerance (decision 2460); an approximation kept past its tolerance on the way is the
        /// result's warning (decision 2797). Before 0.11 it threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<double> IntegrateArea(MassOptions? options = null) =>
            Warned(ExpectedFailures.Run((shape, options), static a =>
                (Integrate(NotNull(a.shape.AsShape()), Dimension.Area, a.options, massOnly: true, closed: true).Mass(),
                 UncheckedWarning(a.shape.AsShape(), a.options, Dimension.Area))));

        // The throwing form, for the engine's own callers (decision 3008)
        internal double IntegrateAreaOrThrow(MassOptions? options = null) => Integrate(NotNull(shape.AsShape()), Dimension.Area, options, massOnly: true).Mass();

        /// <summary>
        /// The centre of mass of the shape's faces' area, without its moments: what <c>MassProperties(Dimension.Area).CentreOfMass</c>
        /// integrates, and exact for a planar face alone that's bounded by lines and circles.
        /// </summary>
        /// <returns>The figure, or a failure with <see cref="MeasurementDiagnostics.AccuracyUnconfirmed"/> naming the face and why where it
        /// couldn't be confirmed to the tolerance (decision 2460); an approximation kept past its tolerance on the way is the
        /// result's warning (decision 2797). Before 0.11 it threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<Point3D> CenterOfArea(MassOptions? options = null) =>
            Warned(ExpectedFailures.Run((shape, options), static a =>
                (a.shape.CenterOfAreaOrThrow(a.options, closed: true), UncheckedWarning(a.shape.AsShape(), a.options, Dimension.Area, "center of area"))));

        // The throwing form, for the engine's own callers (decision 3008); the public form closes the faces where edges grew
        // (decision 3408), the engine's callers' figures are as before
        internal Point3D CenterOfAreaOrThrow(MassOptions? options = null, bool closed = false)
        {
            Shape s = NotNull(shape.AsShape());
            options ??= Moments;
            if (s.Type == ShapeKind.Face && options.Tolerance > 0 && !options.UseTriangulation
                && PlanarFaceMass.TryCentre(ShapeCasts.Face(s), new Domain(closeGaps: true), out Point3D centre))
            {
                return centre;
            }

            return Integrate(s, Dimension.Area, options, closed: closed).CentreOfMass();
        }

        /// <summary>The length of the shape's edges (<c>BRepGProp::LinearProperties</c>).</summary>
        /// <returns>The length, or a failure where the shape holds what can't be measured; an approximation kept past its
        /// tolerance on the way is the result's warning (decision 2797). Before 0.11 it threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<double> IntegrateLength(MassOptions? options = null) =>
            ExpectedFailures.Run((shape, options), static a => a.shape.IntegrateLengthOrThrow(a.options));

        // The throwing form, for the engine's own callers (decision 3008)
        internal double IntegrateLengthOrThrow(MassOptions? options = null) => Integrate(NotNull(shape.AsShape()), Dimension.Length, options).Mass();

        // The throwing form, for the engine's callers that rely on UnconfirmedMeasureException (R1: public is Measure)
        /// <summary>The shape's mass properties of the given dimension, with density 1.</summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="dimension"/> isn't one of the enum's.</exception>
        /// <exception cref="ArithmeticException">The figure couldn't be confirmed to the tolerance (<see cref="MeasurementDiagnostics.AccuracyUnconfirmed"/>,
        /// decision 2460).</exception>
        internal MassProperties MassProperties(Dimension dimension, MassOptions? options = null)
        {
            Shape s = NotNull(shape.AsShape());
            // A mesh's, with its rounding's bound (decision 2807); one that bounds no volume throws, as an unconfirmed one does
            if (dimension != Dimension.Length && MeshParts.Of(s) is { Meshes: [var mesh], Remainder.IsDefault: true, Problem: null })
            {
                Result<MassProperties> measured = mesh.Measure(dimension);
                return measured.TryGetValue(out MassProperties? value) ? value : throw new UnconfirmedMeasureException(measured.Diagnostics.First(d => d.IsError));
            }

            return ToMassProperties(Integrate(s, dimension, options ?? Moments, closed: true), dimension, s);
        }

        /// <summary>
        /// <see cref="MassProperties"/> as a result: a failure with <see cref="MeasurementDiagnostics.AccuracyUnconfirmed"/>, naming the face and why, where the
        /// figures couldn't be confirmed to the tolerance (decision 2460).
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="ArgumentOutOfRangeException"><paramref name="dimension"/> isn't one of the enum's.</exception>
        public Result<MassProperties> Measure(Dimension dimension, MassOptions? options = null)
        {
            Shape s = NotNull(shape.AsShape());
            // Kerf (decision 3010): watched for approximations kept past their tolerance, as every public boundary is
            return InexactFits.Watched(() =>
            {
                Result<MassProperties> measured = MeasureCore(s, dimension, options);
                return measured.IsSuccess && UncheckedWarning(s, options, dimension) is { } warning ? measured.WithWarning(warning) : measured;
            });
        }

        /// <summary>
        /// A box aligned with the axes containing the shape: tight by default (OCCT's <c>BRepBndLib::AddOptimal</c>), loose
        /// and faster when <paramref name="optimal"/> is false (<c>BRepBndLib::Add</c>), which is enlarged by the shape's
        /// tolerances. The tight box isn't: it holds the faces' surfaces and the edges' 3D curves, so a face may pass it by up
        /// to its edges' tolerance where its surface, over its pcurves, strays past their curves (kernel decision 3170).
        /// Before 0.11 the default was the loose box.
        /// A stored mesh is used where a face or edge has one only with <paramref name="useTriangulation"/>, or where the
        /// shape has nothing else to bound (faces holding only triangles, as STL and glTF are read); a shape with nothing to
        /// bound gives the empty box.
        /// </summary>
        /// <returns>
        /// The box <see cref="CheckedBounds"/> works out (decision 3036): where it is known, the box, to the bit; where the
        /// box asked fell back and was measured from a fine mesh (decision 2798), that box, a size to within its tolerance,
        /// with the note <see cref="MeasurementDiagnostics.BoxMeasured"/>; where only an enclosure is known (a face held by a
        /// coarser enclosure than asked, decision 2977, or a tight box that isn't finite where the loose one is), the
        /// enclosure, with the warning <see cref="MeasurementDiagnostics.BoxFallback"/> saying why. Where no finite box is
        /// known to hold the shape (a face on a whole plane, a spline continued through a zero of its weight, a fit kept past
        /// its tolerance on the way) it fails with <see cref="MeasurementDiagnostics.BoxUnknown"/>, saying why: an unknown
        /// box is never a figure. Before 0.11 such a box was the whole space, ±1e100, or a fit kept past its tolerance its
        /// warning, and Kerf.Modeling's own <c>Bounds</c> gave the measured box and the fallback's warnings (one method for
        /// both layers since unit ERR).
        /// </returns>
        /// <remarks>Measuring meshes the faces that fell back, once for a shape's geometry (a fraction of a second for a
        /// face, up to seconds for one whose mesh is then refused), and so can be canceled by the ambient cancellation.</remarks>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        /// <exception cref="OperationCanceledException">The ambient operation was canceled while the box was measured.</exception>
        public Result<BoundingBox> Bounds(bool optimal = true, bool useTriangulation = false)
        {
            ShapeBox box = shape.CheckedBounds(optimal, useTriangulation);
            return box.Kind switch
            {
                ShapeBoxKind.Known => Result<BoundingBox>.Success(box.Box),
                ShapeBoxKind.Measured => Result<BoundingBox>.Success(box.Box, [box.Reason!]),
                ShapeBoxKind.Enclosure => Result<BoundingBox>.Success(box.Enclosure, [box.Reason!]),
                _ => Result<BoundingBox>.Failure(Diagnostic.Error(MeasurementDiagnostics.BoxUnknown,
                    $"The shape's box isn't known: {box.Reason!.Message}")),
            };
        }

        // The throwing form, for the engine's own callers (decision 3008)
        internal BoundingBox BoundsOrThrow(bool optimal = true, bool useTriangulation = false)
        {
            Shape s = NotNull(shape.AsShape());
            // A mesh has nothing but its triangles to bound (decision 2807): its points' box, beside the rest's (2808); one
            // that can't be taken apart from its shell is bounded with every triangulation read
            MeshParts parts = MeshParts.Of(s);
            if (parts.Problem is not null)
            {
                useTriangulation = true;
            }
            else if (parts.Meshes.Length > 0)
            {
                BoundingBox meshBox = parts.Meshes.Select(static m => m.Bounds).Aggregate(static (a, b) => a.Union(b));
                return parts.Remainder.IsDefault ? meshBox : meshBox.Union(parts.Remainder.BoundsOrThrow(optimal, useTriangulation));
            }

            var box = new Box();
            if (optimal)
            {
                global::Kerf.Engine.Measurement.Bounds.AddOptimal(s, ref box, useTriangulation);
            }
            else
            {
                global::Kerf.Engine.Measurement.Bounds.Add(s, ref box, useTriangulation);
            }

            return ToBoundingBox(box);
        }

        /// <summary>
        /// <see cref="Bounds"/> as far as it is known (decision 2679), tight by default as <see cref="Bounds"/> is (before 0.11
        /// the loose box): <see cref="ShapeBoxKind.Known"/>, only an
        /// <see cref="ShapeBoxKind.Enclosure"/> where a face was held by a coarser enclosure than asked (decision 2977) or the
        /// tight box isn't finite and the loose one is, or <see cref="ShapeBoxKind.Unknown"/> where no finite box is known to
        /// hold it, with the reason (<see cref="MeasurementDiagnostics.BoxFallback"/>). Where the box asked falls back it is measured from a fine mesh
        /// of the faces that fell back (decision 2798): <see cref="ShapeBoxKind.Measured"/>, a size to within its
        /// <see cref="ShapeBox.Tolerance"/>, with the note <see cref="MeasurementDiagnostics.BoxMeasured"/>; where the mesh fails or can't keep to its
        /// deflection it stays an enclosure or unknown. Its size where it is neither known nor measured throws
        /// (<see cref="MeasurementDiagnostics.BoxUnknown"/>): an unknown box is never a figure.
        /// </summary>
        /// <remarks>
        /// Worked out once for a frozen shape at a placement and kept with its geometry, safely between threads; reading it
        /// reports nothing to any scope open (the reason is in the value, for every reader). Equal to <see cref="Bounds"/>,
        /// to the bit, where it is known. Measuring meshes the faces that fell back, once or twice each, only where the box
        /// asked falls back; a cancellation inside it keeps nothing.
        /// </remarks>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public ShapeBox CheckedBounds(bool optimal = true, bool useTriangulation = false)
        {
            Shape s = NotNull(shape.AsShape());
            ShapeBox box = ShapeBoxes.Of(s, optimal, useTriangulation);
            // A shape with nothing to bound but its stored meshes (faces holding only triangles, as STL and glTF are read)
            // is bounded by its triangles, as Kerf.Modeling bounded it before unit ERR (decision 3036)
            return !useTriangulation && box.TryGetBox(out BoundingBox known) && known.IsEmpty
                ? ShapeBoxes.Of(s, optimal: false, useTriangulation: true)
                : box;
        }

        /// <summary>
        /// A box in the orientation that fits the shape (OCCT's <c>BRepBndLib::AddOBB</c>): from the shape's points
        /// when it is made of planes and lines (or carries a stored mesh), otherwise along its axes of inertia; tighter
        /// and slower when <paramref name="optimal"/>, the default as for <see cref="Bounds"/> (before 0.11 the loose box).
        /// Enlarged by the shape's tolerances.
        /// </summary>
        /// <returns>The box, an approximation kept past its tolerance on the way its warning (decision 2797); before 0.11 such
        /// an approximation threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The shape is null.</exception>
        public Result<OrientedBox> OrientedBounds(bool optimal = true)
        {
            Shape s = NotNull(shape.AsShape());
            return ExpectedFailures.Run((s, optimal), static a =>
            {
                var box = new Obb();
                global::Kerf.Engine.Measurement.Bounds.AddOBB(a.s, ref box, true, a.optimal);
                return Kerf.Geometry.OrientedBox.FromEngine(box);
            });
        }

        /// <summary>
        /// The minimum distance between this shape and <paramref name="other"/>, with the closest points (OCCT's
        /// <c>BRepExtrema_DistShapeShape</c>). A vertex of one inside the other, a solid or a compound
        /// holding one, gives zero.
        /// </summary>
        /// <returns>The distance, or a failure (<see cref="MeasurementDiagnostics.DistanceFailed"/>, or the engine's error) when there is no
        /// solution.</returns>
        /// <exception cref="ArgumentException">A shape is null.</exception>
        /// <exception cref="OperationCanceledException">The operation was cancelled.</exception>
        public Result<DistanceResult> Distance<TOther>(TOther other, DistanceOptions? options = null, CancellationToken cancellationToken = default)
            where TOther : struct, IShape<TOther>
        {
            Shape a = NotNull(shape.AsShape()), b = NotNull(other.AsShape());
            // A mesh is the solid it bounds, as everywhere (decision 2809), or the distance fails saying why it bounds none
            var warnings = new List<Diagnostic>();
            Result<Shape> solidA = MeshSolids.Of(a, "The distance", warnings), solidB = MeshSolids.Of(b, "The distance", warnings);
            if (!solidA.TryGetValue(out a) || !solidB.TryGetValue(out b))
            {
                return Result<DistanceResult>.Failure([.. (solidA.IsFailure ? solidA : solidB).Diagnostics]);
            }

            // Kerf (decision 2797): watched for approximations kept past their tolerance, as every public boundary is
            Result<DistanceResult> found = InexactFits.Watched(() => DistanceCore(a, b, options ?? DistanceOptions.Default, cancellationToken));
            return warnings.Count == 0 || !found.TryGetValue(out DistanceResult? value) ? found : Result<DistanceResult>.Success(value, [.. warnings, .. found.Diagnostics]);
        }

        /// <summary>
        /// Where the line meets the shape's faces (OCCT's <c>BRepIntCurveSurface_Inter</c>), sorted along the line
        /// (by <see cref="LineHit.LineParameter"/>), each point inside a face or on its boundary.
        /// </summary>
        /// <returns>The crossings, or a failure where the shape holds a mesh that bounds no solid: a mesh is met where its
        /// solid is (decision 2809), and the failure is the mesh's (<c>mesh.open</c>, …). An approximation kept past its
        /// tolerance on the way is the result's warning (decision 2797). Before 0.11 these threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The shape is null, or the line is a default one.</exception>
        public Result<ImmutableArray<LineHit>> Intersect(in Line3D line, double tolerance = Tolerances.Linear)
        {
            Shape given = NotNull(shape.AsShape());
            Direction3D d = line.Direction;
            if (d.X == 0 && d.Y == 0 && d.Z == 0)
            {
                throw new KernelArgumentException("The line must be a valid line, not a default one.", nameof(line));
            }

            return ExpectedFailures.Run((given, line, tolerance), static a => Crossings(a.given, a.line, a.tolerance));
        }
    }

    // A public member's value with the warning its work found, if any (decision 3092)
    private static Result<T> Warned<T>(Result<(T Value, Diagnostic? Warning)> result)
    {
        Result<T> value = result.Map(static r => r.Value);
        return result.TryGetValue(out (T Value, Diagnostic? Warning) r) && r.Warning is { } warning ? value.WithWarning(warning) : value;
    }

    // Kerf (decision 3092): an area, volume or centre asked for at Tolerance 0 is OCCT's fixed Gauss points, unchecked; where a
    // face measured so isn't a plane, cylinder, cone, sphere or torus, or is bounded by a spline, the figure, the same to the
    // bit, carries this warning. Worked out after the measure, inside the public member's boundary (reading a face's arcs can
    // meet what the measure did); null where there's nothing to warn of
    private static Diagnostic? UncheckedWarning(in Shape shape, MassOptions? options, Dimension dimension, string? figure = null)
    {
        // Kerf (decision 3094): a tolerance of 1 or more is measured by the same fixed points, unchecked
        if (options is null || !(options.Tolerance == 0 || options.Tolerance >= 1) || dimension == Dimension.Length)
        {
            return null;
        }

        List<(Face Face, int Index, bool Spline)> faces = FacesUnchecked(shape, options.UseTriangulation);
        if (faces.Count == 0)
        {
            return null;
        }

        var culture = System.Globalization.CultureInfo.InvariantCulture;
        (Face first, int index, bool spline) = faces[0];
        Surface? surface = Engine.Topology.Brep.Tool.Surface(first, out _);
        string which = spline
            ? $"face {index} (a {surface!.Kind}) is bounded by a B-spline or Bézier edge"
            : $"face {index} (a {(surface is null ? "face" : surface.Kind.ToString())}) isn't a plane, cylinder, cone, sphere or torus";
        string others = faces.Count == 1 ? "" : string.Create(culture, $" ({faces.Count} faces in all are so)");
        string what = figure ?? (dimension == Dimension.Area ? "area" : "volume");
        return Diagnostic.Warning(MeasurementDiagnostics.AccuracyUnchecked, string.Create(culture,
                $"The {what} is OCCT's fixed Gauss points (a tolerance of {options.Tolerance:G3}), unchecked, and {which}{others}: such a figure can be several per cent out (more than 20% where a spline has a short span). Give a tolerance above 0 and below 1 for a figure confirmed to it."))
            .WithValue("faces", faces.Count).WithValue("tolerance", options.Tolerance).WithShapes(faces.Select(static f => (Shape)f.Face));
    }

    // The faces a measure at Tolerance 0 integrates by fixed points (not on a mesh) that aren't elementary or are bounded by a
    // B-spline or Bézier edge, each once, with its place among the faces integrated (counted from 1; the shape's, less any mesh
    // part's)
    private static List<(Face Face, int Index, bool Spline)> FacesUnchecked(in Shape shape, bool useTriangulation)
    {
        var found = new List<(Face, int, bool)>();
        Shape integrated = shape;
        MeshParts parts = MeshParts.Of(shape);
        if (parts.HasMesh)
        {
            // A mesh's triangles are measured in closed form (decision 2807); only the rest is integrated
            if (parts.Remainder.IsDefault)
            {
                return found;
            }

            integrated = parts.Remainder;
        }

        var seen = new HashSet<Shape>(Engine.Topology.ShapeHasher.Instance);
        var integrand = new FaceIntegrand();
        var domain = new Domain();
        int index = 0;
        foreach (Face face in integrated.AllFaces())
        {
            index++;
            if (Engine.Topology.Brep.Tool.Surface(face, out _) is null
                || (useTriangulation && Engine.Topology.Brep.Tool.Triangulation(face, out _) is { NodeCount: > 0, TriangleCount: > 0 }))
            {
                continue;
            }

            integrand.Load(face);
            bool spline = false;
            if (integrand.IsElementary)
            {
                domain.Init(face);
                for (; domain.More() && !spline; domain.Next())
                {
                    spline = integrand.Load(domain.Value()) && integrand.ArcIsSpline;
                }

                if (!spline)
                {
                    continue;
                }
            }

            if (seen.Add(face))
            {
                found.Add((face, index, spline));
            }
        }

        return found;
    }

    // Measure's work, inside its scope
    private static Result<MassProperties> MeasureCore(Shape s, Dimension dimension, MassOptions? options)
    {
        // A mesh's measure carries what its checks turned round (decision 2807), alone or beside other shapes (2808)
        if (dimension != Dimension.Length && MeshParts.Of(s) is { HasMesh: true } parts)
        {
            if (parts is { Meshes: [var alone], Remainder.IsDefault: true, Problem: null })
            {
                return alone.Measure(dimension);
            }

            try
            {
                MassProperties mixed = ToMassProperties(Integrate(s, dimension, options ?? Moments, closed: true), dimension, s);
                return dimension == Dimension.Volume ? Result<MassProperties>.Success(mixed, [.. parts.VolumeWarnings()]) : mixed;
            }
            catch (UnconfirmedMeasureException e)
            {
                return Result<MassProperties>.Failure(e.Diagnostic);
            }
        }

        try
        {
            return ToMassProperties(Integrate(s, dimension, options ?? Moments, closed: true), dimension, s);
        }
        catch (UnconfirmedMeasureException e)
        {
            return Result<MassProperties>.Failure(e.Diagnostic);
        }
    }

    // A line's crossings with a shape's faces, sorted along it (Intersect)
    private static ImmutableArray<LineHit> Crossings(Shape given, Line3D line, double tolerance)
    {
        // A mesh is met where its solid's faces are (decision 2809), or this throws saying why it bounds none
        Shape s = MeshSolids.OrThrow(given, "A line's crossings");

        var hits = ImmutableArray.CreateBuilder<LineHit>();
        // A frozen shape's intersector is kept for the next line (decision 84203), as a curve projected point by point asks
        // for hundreds: its faces' boxes and polyhedra don't depend on the line
        TShape? key = s.TShape() is { IsFrozen: true } frozen && WorkingOverlay.Current is null ? frozen : null;
        LineTool? tool = key is null ? null : LineTools.Take(key);
        if (tool is null || !tool.Shape.IsSameAndOriented(s) || !tool.Tolerance.Equals(tolerance))
        {
            tool = new LineTool(s, tolerance, new CurveShapeIntersector { KeepsPolyhedra = key is not null });
            tool.Intersector.Load(s, tolerance);
        }

        CurveShapeIntersector intersector = tool.Intersector;
        for (intersector.Init(new CurveAdaptor(new LineCurve3D(line))); intersector.More(); intersector.Next())
        {
            hits.Add(new LineHit(intersector.Pnt(), intersector.W(), intersector.Face(), intersector.U(), intersector.V(),
                                 intersector.State()));
        }

        if (key is not null)
        {
            LineTools.Give(key, tool, intersector.BytesKept);
        }

        // Stable, so hits at one parameter keep the order OCCT found them in
        return [.. hits.OrderBy(static h => h.LineParameter)];
    }

    private sealed record LineTool(Shape Shape, double Tolerance, CurveShapeIntersector Intersector);

    // The last 8 shapes met by lines, in 32 MiB together (decision 84203)
    private static readonly LentTools<TShape, LineTool> LineTools = new(8, 32L << 20);

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>
        /// Whether <paramref name="point"/> lies on one of the shape's faces, its boundary included, within
        /// <paramref name="tolerance"/>: for faces and shells as well as solids. The faces of a shell or solid are OCCT's
        /// <c>BRepClass3d_SolidClassifier</c>'s (its <c>IsOnAFace</c>); a face no shell holds (a face alone, a compound's loose
        /// faces) is Kerf's own test, the distance from the point to the face against the tolerance (decision 3336), as the
        /// classifier walks only shells' faces; a point within an edge's or a vertex's own tolerance of the boundary is on too,
        /// as the classifier has it, so the reach there is the larger of the two. Before 0.12 a point more than 1e-12 off a
        /// loose face was off it, whatever the tolerance; build123d's <c>Face.is_inside</c> still is, and so is a face held in
        /// a shell of its own. On a face no shell holds an infinite tolerance holds every point at a finite distance, and a NaN
        /// one throws.
        /// </summary>
        /// <returns>
        /// Whether it does, or where the classifier couldn't decide, a failure with <see cref="MeasurementDiagnostics.ClassificationUnknown"/> naming
        /// the point and why (decision 2941): every line it tried touched a curved face (B-spline, Bézier, revolved or extruded) too closely to prove where
        /// it crosses, or the proof's work for the point ran out. Never a guess.
        /// </returns>
        /// <exception cref="ArgumentException">The shape is null, the point has a NaN or infinite coordinate (or one past 2e100), or the tolerance is
        /// NaN (decision 3686; before 0.13 a NaN tolerance threw only where the shape had a face no shell holds).</exception>
        /// <remarks>A frozen shape's classifier is kept for the next point asked of it (unit 15C).</remarks>
        public Result<bool> IsOnFace(Point3D point, double tolerance = Tolerances.Linear)
        {
            Shape s = NotNull(shape.AsShape());
            Finite(point);
            NotNaN(tolerance);
            Result<Shape> solid = MeshSolids.Of(s, "Whether a point is on a face", []);
            if (!solid.TryGetValue(out s))
            {
                return Result<bool>.Failure([.. solid.Diagnostics]);
            }

            try
            {
                // Kerf (decision 3010): watched for approximations kept past their tolerance, as every public boundary is
                return InexactFits.Watched(() => Result<bool>.Success(StateWithLooseFaces(s, point, tolerance, decided: true) == Containment.On));
            }
            catch (UndecidedPointException undecided)
            {
                // An undecided point is a failure a caller should expect near curved faces, so it is a result, not a throw
                return Result<bool>.Failure(undecided.Diagnostic);
            }
        }
    }

    extension(Edge edge)
    {
        /// <summary>
        /// How far along the edge, from its vertex <paramref name="from"/> towards its other end, the point of its curve
        /// nearest <paramref name="point"/> lies: the curve's own length between the two parameters, for any curve, not the
        /// straight line between them. More than the edge's length where the point lies past the edge's far end (on the
        /// curve carried on, or, past a bounded curve's end, by its distance from that end), less than nought where it lies
        /// back past <paramref name="from"/>. Null where the edge has no curve or the curve can't be projected on. Used to
        /// judge how much of an edge a 2D fillet or chamfer leaves, or how far it overruns it (decision 2884).
        /// </summary>
        /// <exception cref="ArgumentException">The edge or the vertex is null, or the vertex isn't one of the edge's.</exception>
        public double? LengthAlong(Vertex from, Point3D point)
        {
            MakerOutcome.NotNull(edge, nameof(edge));
            if (from.IsDefault || !edge.AllVertices().Any(v => v.IsSame(from)))
            {
                throw new KernelArgumentException("The vertex isn't one of the edge's.", nameof(from));
            }
            if (!edge.TryGetCurve(out Curve3D? curve, out Interval range))
            {
                return null;
            }
            double start = edge.ParameterOf(from);
            // Towards the far end: up the parameter from the range's start, down it from its end
            double way = Math.Abs(start - range.Minimum) <= Math.Abs(start - range.Maximum) ? 1 : -1;
            double far = way > 0 ? range.Maximum : range.Minimum;

            // The nearest of the projections and, on a bounded curve, its two ends, which a point past the end projects on
            // to no foot of
            // Only OCCT's own failure to project is no foot; a bug in the port is let through, never taken as one
            var candidates = new List<CurvePoint>(Geometry.GeometryOperations.ProjectOrFail(curve, point));
            if (!curve.IsPeriodic)
            {
                foreach (double end in (double[])[curve.FirstParameter, curve.LastParameter])
                {
                    if (double.IsFinite(end))
                    {
                        Point3D at = curve.Evaluate(end);
                        candidates.Add(new CurvePoint(end, at, at.DistanceTo(point)));
                    }
                }
            }
            if (candidates.Count == 0)
            {
                return null;
            }
            CurvePoint nearest = candidates.MinBy(static c => c.Distance);
            double u = nearest.Parameter;
            if (curve.IsPeriodic)
            {
                // The turn of the parameter nearest the edge's range, where a point a little past either end lies
                double period = curve.Period;
                double best = u, gap = double.MaxValue;
                for (int k = -2; k <= 2; k++)
                {
                    double v = u + k * period;
                    double g = v < range.Minimum ? range.Minimum - v : v > range.Maximum ? v - range.Maximum : 0;
                    if (g < gap)
                    {
                        (best, gap) = (v, g);
                    }
                }
                u = best;
            }
            double along = (u - start) * way >= 0 ? curve.LengthBetween(Math.Min(start, u), Math.Max(start, u))
                                                  : -curve.LengthBetween(Math.Min(start, u), Math.Max(start, u));
            // Past a bounded curve's end the point is off the curve: its distance from that end, beyond it
            bool atEnd = !curve.IsPeriodic && (u == curve.FirstParameter || u == curve.LastParameter) && nearest.Distance > 0;
            if (atEnd)
            {
                along += Math.Abs(u - far) <= Math.Abs(u - start) ? nearest.Distance : -nearest.Distance;
            }
            return along;
        }
    }

    extension(Edge edge)
    {
        /// <summary>
        /// Every place where the edge meets the face (the face as trimmed, its edges included) within
        /// <see cref="MeetingOptions.Tolerance"/> T (1e-7 unless the options say otherwise): where it crosses, touches or
        /// runs along it, each with its extent (decision 3223). Certified, not sampled: every place of the edge within T of
        /// the face is in a meeting, and every meeting lies within 1.1 T of the face (or, as
        /// <see cref="MeetingOptions.CountEdgeTolerances"/> has it by default, within an edge's or vertex's own larger
        /// tolerance, flagged <see cref="MeetingFlags.OnBoundary"/>). A run longer than
        /// <see cref="MeetingOptions.StretchLength"/> is a stretch; a shorter one is split at each sign change of the
        /// signed distance that can be proved, one crossing each, and with none it is a touch. Two crossings within rounding
        /// of each other (about 1e-13 apart in depth at unit scale) read as one tangent touch, with its measured extent.
        /// In order of the edge curve's parameter; a closed edge's meeting across its seam is one. Named apart from the
        /// Boolean <c>Intersect</c>, which makes a shape (review 1's S3).
        /// </summary>
        /// <returns>
        /// The meetings, with the warning <see cref="MeasurementDiagnostics.IntersectionMayBeTwo"/> where a touch may be two
        /// crossings not told apart; or a failure: <see cref="MeasurementDiagnostics.IntersectionUnsettled"/> where the work
        /// or depth limit was reached (never a partial answer), <see cref="MeasurementDiagnostics.IntersectionUndecided"/>
        /// where the point classifier couldn't say whether a run near the surface is near the face, or
        /// <see cref="MeasurementDiagnostics.IntersectionUnsupported"/> for a curve or surface of a kind not yet certified.
        /// </returns>
        /// <exception cref="ArgumentException">The edge or face is null; the edge is degenerate or has no 3D curve; the face has
        /// no surface; the tolerance isn't finite and positive, the stretch length is negative or not finite, or the work limit
        /// is less than 1.</exception>
        public Result<ImmutableArray<EdgeFaceMeeting>> FindMeetings(Face face, MeetingOptions? options = null)
        {
            MakerOutcome.NotNull(edge, nameof(edge));
            MakerOutcome.NotNull(face, nameof(face));
            options ??= new MeetingOptions();
            double tolerance = options.Tolerance ?? Tolerances.Linear;
            if (!(double.IsFinite(tolerance) && tolerance > 0))
            {
                throw new KernelArgumentException("The tolerance must be finite and positive.", nameof(options));
            }

            if (options.StretchLength is { } length && !(double.IsFinite(length) && length >= 0))
            {
                throw new KernelArgumentException("The stretch length must be finite and not negative.", nameof(options));
            }

            if (options.WorkLimit is < 1)
            {
                throw new KernelArgumentException("The work limit must be at least 1.", nameof(options));
            }

            if (Engine.Topology.Brep.Tool.Degenerated(edge))
            {
                throw new KernelArgumentException("The edge is degenerate: it has no curve to intersect.", nameof(edge));
            }

            // Watched, as every public boundary is (decision 3010): a fit the face's parameter bounds reach reports here, and
            // an expected failure is the result's error (review 1's M4)
            MeetingOptions asked = options;
            return InexactFits.Watched(() => Engine.Intersection.EdgeFace.EdgeFaceIntersector.Run(edge, face, asked, tolerance));
        }
    }

    extension(Face face)
    {
        /// <summary>
        /// Whether the point of the face's surface at <paramref name="parameters"/> (u, v) is inside the face, outside it
        /// or on its boundary within <paramref name="tolerance"/> in the parameters (OCCT's <c>IntTools_FClass2d</c>).
        /// </summary>
        /// <returns>Where the point is, an approximation kept past its tolerance on the way its warning (decision 2797); before
        /// 0.11 such an approximation threw (decision 3008).</returns>
        /// <exception cref="ArgumentException">The face is null, or has no surface (a face of triangles, a mesh); or the tolerance is
        /// NaN (decision 3686). Parameters no face can have (NaN, infinite, 1e300) are out, as decision 1883 has them.</exception>
        public Result<Containment> Classify(Point2D parameters, double tolerance = Tolerances.Linear)
        {
            if (Engine.Topology.Brep.Tool.Surface(NotNull(face.AsShape()).As<Face>(), out _) is null)
            {
                throw new KernelArgumentException("The face has no surface, so no parameters: a face of triangles (a mesh) is classified as the solid it bounds, by ClassifyPoint.", nameof(face));
            }

            Face f = NotNull(face.AsShape()).As<Face>();
            NotNaN(tolerance);
            return ExpectedFailures.Run((f, parameters, tolerance), static a => new FaceClassifier2D(a.f, a.tolerance).Perform(a.parameters));
        }

        /// <summary>
        /// A classifier of the face's points by their parameters, for many points: each gets what
        /// <see cref="Classify(Face, Point2D, double)"/> gives it, and the face's wires are sampled once for them all (decision
        /// 3025). Only its holder keeps it: a caller asking many points of a face holds one while it asks them.
        /// </summary>
        /// <exception cref="ArgumentException">The face is null, or has no surface (a face of triangles, a mesh); or the tolerance
        /// is NaN (decision 3686).</exception>
        public FaceParameterClassifier ParameterClassifier(double tolerance = Tolerances.Linear)
        {
            if (Engine.Topology.Brep.Tool.Surface(NotNull(face.AsShape()).As<Face>(), out _) is null)
            {
                throw new KernelArgumentException("The face has no surface, so no parameters: a face of triangles (a mesh) is classified as the solid it bounds, by ClassifyPoint.", nameof(face));
            }

            NotNaN(tolerance);
            return new FaceParameterClassifier(NotNull(face.AsShape()).As<Face>(), tolerance);
        }

        /// <summary>
        /// The parameters (u, v) on the face's surface of the point of it nearest <paramref name="point"/>, and the distance
        /// to it (OCCT's <c>ShapeAnalysis_Surface::ValueOfUV</c> and <c>Gap</c>, in the surface's own placement), within
        /// <paramref name="tolerance"/>. On a periodic surface they may be off the face by a period.
        /// </summary>
        /// <exception cref="ArgumentException">The face is null, or has no surface; or the point has a NaN or infinite coordinate (or one past 2e100),
        /// or the tolerance is NaN (decision 3686).</exception>
        public (Point2D Parameters, double Gap) ParametersOf(Point3D point, double tolerance = Tolerances.Linear)
        {
            Face f = NotNull(face.AsShape()).As<Face>();
            Surface surface = Engine.Topology.Brep.Tool.Surface(f, out Placement location)
                              ?? throw new KernelArgumentException("The face has no surface.", nameof(face));
            Finite(point);
            NotNaN(tolerance);
            Point3D local = point.Transformed(location.Transform.Inverted());
            var analysis = new Engine.Healing.Analysis.SurfaceAnalysis(surface);
            Point2D uv = analysis.ValueOfUV(local, tolerance);
            return (uv, analysis.Gap());
        }
    }

    extension(Solid solid)
    {
        /// <summary>
        /// Whether <paramref name="point"/> is inside the solid, outside it, or on its boundary within
        /// <paramref name="tolerance"/> (OCCT's <c>BRepClass3d_SolidClassifier</c>); <see cref="Containment.Unknown"/> where it
        /// couldn't be decided (see <c>ClassifyPoint</c>).
        /// </summary>
        /// <returns>Where the point is, or a failure where the solid holds a mesh that bounds no solid (as for
        /// <c>ClassifyPoint</c>).</returns>
        /// <exception cref="ArgumentException">The solid is null, the point has a NaN or infinite coordinate (or one past 2e100), or the tolerance is
        /// NaN (decision 3686).</exception>
        public Result<Containment> Classify(Point3D point, double tolerance = Tolerances.Linear) => solid.ClassifyPoint(point, tolerance);
    }

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>
        /// Whether <paramref name="point"/> is inside the shape, outside it, or on its boundary within
        /// <paramref name="tolerance"/> (OCCT's <c>BRepClass3d_SolidClassifier</c>, which treats a compound's solids as one):
        /// <c>Classify</c> for any shape. A point on a face no shell holds (a face alone, a compound's loose faces) within the
        /// tolerance, or within an edge's or a vertex's own tolerance of its boundary, is <see cref="Containment.On"/>, by its
        /// distance from the face (decision 3336); a shape of such faces alone bounds nothing, so any other point is
        /// <see cref="Containment.Out"/> of it.
        /// </summary>
        /// <exception cref="ArgumentException">The shape is null, the point has a NaN or infinite coordinate (or one past 2e100), or the tolerance is
        /// NaN (decision 3686; before 0.13 a NaN tolerance threw only where the shape had a face no shell holds).</exception>
        /// <exception cref="OperationCanceledException">The token in force (<see cref="Cancellation.Use"/>) was cancelled.</exception>
        /// <remarks>
        /// A frozen shape's classifier is kept for the next point asked of it (unit 15C). The classifier reads the nearest
        /// crossing of a line from the point with the shape's faces; where a face is a B-spline or Bézier surface, the
        /// crossings nearer than the one that decided are proved from its poles (decision 2941), so a line grazing a thin
        /// face (a thread's flank) can't miss one. Where no line it tries can be proved, or the proof's work for the point runs
        /// out, the answer is <see cref="Containment.Unknown"/>, not a guess: the point may be too near a curved surface, or the
        /// shape invalid (decision 2942). Where one face leaves every line from the point unproved (a face whose pcurves run
        /// far past its surface's range, as a file can hold), the answer is <see cref="Containment.Unknown"/> after the first
        /// line, not after every line (decision 3467). The token in force (<see cref="Cancellation.Use"/>) stops the
        /// classification between lines, faces and the proof's patches: a caller that mustn't wait, such as a viewer's pick,
        /// bounds its time by a token cancelled after it, and gets <see cref="OperationCanceledException"/>.
        /// </remarks>
        /// <returns>Where the point is, or a failure where the shape holds a mesh that bounds no solid: a mesh is classified
        /// as its solid (decision 2809), and the failure is the mesh's (<c>mesh.open</c>, …). An approximation kept past its
        /// tolerance on the way is the result's warning (decision 2797). Before 0.11 these threw (decision 3008).</returns>
        public Result<Containment> ClassifyPoint(Point3D point, double tolerance = Tolerances.Linear)
        {
            Shape s = NotNull(shape.AsShape());
            Finite(point);
            NotNaN(tolerance);
            // A mesh is classified as the solid it bounds (decision 2809), or fails saying why it bounds none
            Diagnostic? failed = null;
            Result<Containment> result = ExpectedFailures.Run((s, point, tolerance), a =>
            {
                Shape solid = MeshSolids.OrThrow(a.s, "A point's classification");
                try
                {
                    return StateWithLooseFaces(solid, a.point, a.tolerance, decided: false);
                }
                catch (Exception e) when (ClassificationFailed(e))
                {
                    // Kerf (decision 3692): an unexpected failure inside the classifier is UNKNOWN, said loudly
                    failed = FailedClassification(a.point, e);
                    return Containment.Unknown;
                }
            });
            return failed is { } loud && result.IsSuccess ? result.WithWarning(loud) : result;
        }
    }

    /// <summary>The volume <paramref name="shape"/>'s faces bound, integrated with <paramref name="options"/>, never read from
    /// <see cref="KeptVolumes"/>.</summary>
    internal static double IntegratedVolume(Shape shape, MassOptions? options) => Integrate(shape, Dimension.Volume, options, massOnly: true).Mass();

    // A centre and moments follow a face's mass less closely than the mass does: 4e-6 out on a cylinder at 1e-6, exact from 1e-8 (decision 1808)
    private static readonly MassOptions Moments = new() { Tolerance = 1e-9 };

    private static Properties Integrate(in Shape shape, Dimension dimension, MassOptions? options, bool massOnly = false, bool closed = false)
    {
        // A mesh's triangles are measured as they are, in closed form, never integrated (decision 2807); wherever a shape
        // holds one, at any depth, it counts by them, the rest of the shape integrated beside it (decision 2808)
        if (dimension != Dimension.Length && MeshParts.Of(shape) is { HasMesh: true } parts)
        {
            return parts.PropertiesOf(dimension, rest => Integrate(rest, dimension, options, massOnly, closed));
        }

        options ??= MassOptions.Default;
        Shape measured = shape;
        using ParallelVolumes.Scope parallel = ParallelVolumes.Enter(options.ParallelVolumes);
        var props = new Properties();
        switch (dimension)
        {
            case Dimension.Length:
                MassPropertiesBuilder.LinearProperties(shape, props, options.CountSharedSubShapesOnce, options.UseTriangulation, settled: true, aboutMiddle: true);
                break;
            case Dimension.Area when options.Tolerance > 0:
                // A face that carries a mesh is measured on it with UseTriangulation; any other as the tolerance says (decision 2981)
                props = Settled(shape, dimension, options, massOnly, (p, tolerance) =>
                    MassPropertiesBuilder.SurfaceProperties(measured, p, tolerance, options.CountSharedSubShapesOnce, massOnly, closeGaps: true, confirm: true,
                                                            useTriangulation: options.UseTriangulation, aboutMiddle: true));
                break;
            case Dimension.Area:
                MassPropertiesBuilder.SurfaceProperties(shape, props, options.CountSharedSubShapesOnce, options.UseTriangulation, closeGaps: true, aboutMiddle: true);
                break;
            case Dimension.Volume when options.Tolerance > 0:
                props = Settled(shape, dimension, options, massOnly, (p, tolerance) =>
                    MassPropertiesBuilder.VolumeProperties(measured, p, tolerance, options.ClosedShellsOnly, options.CountSharedSubShapesOnce, massOnly, closeGaps: true, confirm: true,
                                                           useTriangulation: options.UseTriangulation, aboutMiddle: true));
                break;
            case Dimension.Volume:
                MassPropertiesBuilder.VolumeProperties(shape, props, options.ClosedShellsOnly, options.CountSharedSubShapesOnce, options.UseTriangulation, closeGaps: true, aboutMiddle: true);
                break;
            default:
                throw new KernelArgumentOutOfRangeException(nameof(dimension), dimension, "Not a dimension.");
        }

        // The public measures close the faces across their edges' tolerances (decisions 3407 and 3408)
        if (closed && dimension == Dimension.Volume)
        {
            AddVolumeClosure(shape, props, options, moments: !massOnly);
        }
        else if (closed && dimension == Dimension.Area)
        {
            AddAreaClosure(shape, props, options, moments: !massOnly);
        }

        return props;
    }

    // The relative tolerance the closure is held to: the options', or the default's for OCCT's fixed points (Tolerance = 0) and
    // coarser than the default
    private static double ClosureTolerance(MassOptions options) =>
        options.Tolerance > 0 && options.Tolerance < MassOptions.Default.Tolerance ? options.Tolerance : MassOptions.Default.Tolerance;

    // What closes a shape's faces across their edges' tolerances, its volume only, for the public IntegrateVolume: about the
    // points the faces were taken about, so the faces' figure (given, kept for the Boolean check) and this add up
    internal static double VolumeClosure(Shape shape, MassOptions? options, double faces)
    {
        options ??= MassOptions.Default;
        if (MeshParts.Of(shape) is { HasMesh: true } parts)
        {
            // The meshes close by their triangles; only the rest is integrated, and so closed
            if (parts.Remainder.IsDefault)
            {
                return 0.0;
            }

            shape = parts.Remainder;
            faces = IntegratedVolume(shape, options);
        }

        var props = new Properties();
        props.AddMass(faces);
        double before = props.Mass();
        if (!AddVolumeClosure(shape, props, options, moments: false, partsKnown: false))
        {
            // Its strips couldn't be integrated to the whole's tolerance: judged against the faces' figures, which only the
            // faces' integration gives, measured again (a sliver; rare)
            return Integrate(shape, Dimension.Volume, options, massOnly: true, closed: true).Mass() - faces;
        }

        return props.Mass() - before;
    }

    // False, where the strips' doubt passes the tolerance of the whole and the faces' figures weren't given to judge it by
    // (partsKnown false: only their sum); otherwise it throws there
    private static bool AddVolumeClosure(in Shape shape, Properties props, MassOptions? options, bool moments, bool partsKnown = true)
    {
        if (!EdgeStrips.MayNeedClosing(shape, props.Mass(), options?.UseTriangulation ?? false))
        {
            return true;
        }

        options ??= MassOptions.Default;
        double tolerance = ClosureTolerance(options);
        // The faces' figures added, as the whole is judged against them where it is near nought (decision 2980)
        double whole = Math.Abs(props.Mass()), scale = Math.Max(whole, props.Parts);
        // The strips are held to a tenth of the tolerance of the whole, the faces having the rest: a tighter share (a hundredth)
        // halved their spans past what any figure here moves by, at four times the cost on a section's B-splines
        var closure = new EdgeClosure(scale > 0 ? 0.1 * tolerance * scale : double.PositiveInfinity, moments);
        MassPropertiesBuilder.VolumeClosure(shape, props, closure, options.ClosedShellsOnly, options.CountSharedSubShapesOnce, options.UseTriangulation);
        double total = Math.Abs(props.Mass());
        // Faces that don't close bound no volume. Where the shape is only open faces or shells, its figure is OCCT's, by
        // convention: their cones' volume about the origin of the shape's frame, as before. Where it holds a solid or a
        // closed shell, faces left open beside or in it are counted by that convention too, so the solid's volume is
        // moved by the point it's taken about (NIST's CTC-05 with its loose face, 1.06%): not measured (decision 3409)
        // Below 1e-12 of the extent cubed the spread is the arithmetic's: a flat solid of no volume, its faces open, measures
        // nought about any point
        double noise = 1e-12 * closure.Extent * closure.Extent * closure.Extent;
        if (closure.FreeEdges > 0 && closure.Spread > Math.Max(tolerance * total, noise) && HoldsClosedPart(shape))
        {
            throw new UnconfirmedMeasureException(Diagnostic.Error(MeasurementDiagnostics.AccuracyUnconfirmed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The volume couldn't be confirmed to {tolerance:G3}: the faces don't close ({closure.FreeEdges} edge{(closure.FreeEdges == 1 ? " is" : "s are")} used by one face and not by another), so they bound no volume, and the figure, {props.Mass():G9}, depends on the point it's taken about, by up to {closure.Spread:G3} over the faces' extent.")));
        }

        // Openings that face each other cancel in the spread (a cylinder's lids without its side, a box's sides without its two
        // ends): the figure is the same about any point, and still no volume. So where no free edge runs along another
        // (faces that meet and don't share their edge do close), the holes themselves are measured (decision 3658)
        if (closure.FreeEdges > 0 && HoldsClosedPart(shape))
        {
            // A caller who asks for less than the default is held to that: there is no figure below it to protect
            double asked = Math.Max(tolerance, options.Tolerance);
            double holes = closure.HoleSpread(Math.Max(asked * total, noise), total);
            if (holes > 0)
            {
                throw new UnconfirmedMeasureException(Diagnostic.Error(MeasurementDiagnostics.AccuracyUnconfirmed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The volume couldn't be confirmed to {asked:G3}: the faces don't close ({closure.FreeEdges} edge{(closure.FreeEdges == 1 ? " is" : "s are")} used by one face and not by another, with no other face's edge close enough along them), so they bound no volume; the figure, {props.Mass():G9}, leaves out what closes the holes, up to {holes:G3}.")));
            }
        }

        // Judged against the strips' own figures too, as a face is against its own (decision 2456): a sliver's strips, about a
        // point as far as the shape is wide, are far larger than it, and its faces were confirmed against theirs likewise
        if (closure.Doubt > 0.5 * tolerance * Math.Max(Math.Max(total, scale), closure.Parts))
        {
            if (!partsKnown)
            {
                return false;
            }

            throw new UnconfirmedMeasureException(Diagnostic.Error(MeasurementDiagnostics.AccuracyUnconfirmed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The volume couldn't be confirmed to {tolerance:G3}: what closes the faces across their edges' tolerances ({closure.Joined} edge uses) couldn't be integrated to it ({closure.Doubt:G3} out).")));
        }

        return true;
    }

    private static bool HoldsClosedPart(in Shape shape)
    {
        if (new Explorer(shape, ShapeKind.Solid).More())
        {
            return true;
        }

        for (var shells = new Explorer(shape, ShapeKind.Shell); shells.More(); shells.Next())
        {
            if (Engine.Topology.Brep.Tool.IsClosed(shells.Current()))
            {
                return true;
            }
        }

        return false;
    }

    private static void AddAreaClosure(in Shape shape, Properties props, MassOptions? options, bool moments)
    {
        options ??= MassOptions.Default;
        // As the volume's is gated (decision 3408): where no edge grew and the faces are 1 across, or a lone
        // face uses no edge twice, no strip is joined and its area is the faces'
        if (!EdgeStrips.MayNeedAreaClosing(shape, options.UseTriangulation))
        {
            return;
        }

        double tolerance = ClosureTolerance(options), whole = Math.Abs(props.Mass());
        EdgeStrips strips = EdgeStrips.Of(shape, props.CentreOfMass(), whole > 0 ? 0.01 * tolerance * whole : double.PositiveInfinity,
                                          options.CountSharedSubShapesOnce, options.UseTriangulation, moments, forArea: true);
        strips.AddAreaTo(props);
    }

    // How many times finer than asked the whole may be measured again (decision 2980): ten, a hundred, a thousand
    private const int SettleLevels = 3;

    /// <summary>
    /// The measure to <paramref name="options"/>' tolerance of the whole (decision 2980), integrating with
    /// <paramref name="integrate"/> at a tolerance and returning its error. Each face is confirmed to the tolerance of its own
    /// figure (decision 2456), but faces' volumes about a point can cancel, and a face's figure near nought is confirmed against
    /// the most it could be: the faces' doubts (each one's difference from the figure that confirmed it) can add up to more than
    /// the tolerance of the whole (a loft crater's offset, 2.1e-6 at 1e-6). Kept where they add up to at most half the tolerance
    /// of the whole (or 5e-10, where the tolerance is finer than 1e-9: faces are confirmed to 1e-10 at the finest); otherwise
    /// measured again ten times finer, up to a thousand times, until they do, or a face can't be confirmed that fine. Then the
    /// most settled is kept if its doubts are within the whole tolerance, or the whole is nought to the tolerance of its faces'
    /// parts (given as it is); otherwise the measure is unconfirmed.
    /// </summary>
    private static Properties Settled(in Shape shape, Dimension dimension, MassOptions options, bool massOnly,
                                      Func<Properties, double, double> integrate)
    {
        double target = 0.5 * Math.Max(options.Tolerance, 10 * MassPropertiesBuilder.ConfirmFloor), tolerance = options.Tolerance;
        Properties? best = null;
        for (int level = 0; level <= SettleLevels; level++, tolerance *= 0.1)
        {
            var props = new Properties();
            try
            {
                Confirmed(integrate(props, tolerance), shape, dimension, options with { Tolerance = tolerance }, massOnly, name: best is null);
            }
            catch (UnconfirmedMeasureException) when (best is not null)
            {
                // A face that can't be confirmed finer than asked: the coarser figures stand as they are judged below
                break;
            }

            if (props.Doubt <= target * Math.Abs(props.Mass()))
            {
                return props;
            }

            if (best is null || props.Doubt * Math.Abs(best.Mass()) < best.Doubt * Math.Abs(props.Mass()))
            {
                best = props;
            }
        }

        // Not within half the tolerance: the most settled is kept where its doubts are within the whole tolerance, or where the
        // whole comes to nought against its faces' parts (a loft between sections in one plane), its faces each right to the
        // tolerance of theirs: nought within what they're known to, given as it is for the checks that ask whether it's nought
        double whole = Math.Abs(best!.Mass());
        if (best.Doubt <= 2 * target * whole
            || (best.Doubt <= options.Tolerance * best.Parts && whole <= options.Tolerance * best.Parts))
        {
            return best;
        }

        string what = dimension == Dimension.Area ? "area" : "volume";
        throw new UnconfirmedMeasureException(Diagnostic.Error(MeasurementDiagnostics.AccuracyUnconfirmed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"The {what} couldn't be confirmed to {options.Tolerance:G3}: its faces' figures, each confirmed, could add up to {best.Doubt / whole:G3} of the whole, where the faces cancel or one is near nought.")));
    }

    /// <summary>For tests: every confirmation on this thread fails, as where nothing confirms a face (decision 2460).</summary>
    [ThreadStatic]
    internal static bool s_confirmNothing;

    // Each face that isn't a plane, cylinder, cone, sphere or torus is integrated again ten times finer and kept where the two
    // agree to the tolerance (decision 2456). Where no finer integration confirmed a face, or a face's boundary couldn't be
    // read, the error is infinite: a measure that isn't known to the precision asked for, said by measuring the faces one by
    // one to name the first such face (decision 2460)
    private static void Confirmed(double error, in Shape shape, Dimension dimension, MassOptions options, bool massOnly, bool name = true)
    {
        if (!s_confirmNothing && error < global::Kerf.Engine.Foundation.Precision.Infinite())
        {
            return;
        }

        if (!name)
        {
            // Settled's finer levels: the coarser figures are judged instead, so the face needn't be found (decision 2980)
            throw new UnconfirmedMeasureException(Diagnostic.Error(MeasurementDiagnostics.AccuracyUnconfirmed, "A face couldn't be confirmed finer than asked."));
        }

        string what = dimension == Dimension.Area ? "area" : "volume";
        int index = 0;
        foreach (Shape face in shape.AllFaces())
        {
            index++;
            var one = new Properties();
            double e = dimension == Dimension.Area
                ? MassPropertiesBuilder.SurfaceProperties(face, one, options.Tolerance, massOnly: massOnly, closeGaps: true, confirm: true)
                : MassPropertiesBuilder.VolumeProperties(face, one, options.Tolerance, massOnly: massOnly, closeGaps: true, confirm: true);
            if (s_confirmNothing || e >= global::Kerf.Engine.Foundation.Precision.Infinite())
            {
                Surface? surface = Engine.Topology.Brep.Tool.Surface(ShapeCasts.Face(face), out _);
                throw new UnconfirmedMeasureException(Diagnostic.Error(MeasurementDiagnostics.AccuracyUnconfirmed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The {what} couldn't be confirmed to {options.Tolerance:G3}: face {index} ({(surface is null ? "with no surface" : "a " + surface.Kind.ToString())}) gave figures that integrations up to ten thousand times finer don't agree with, or has a boundary that couldn't be read.")));
            }
        }

        throw new UnconfirmedMeasureException(Diagnostic.Error(MeasurementDiagnostics.AccuracyUnconfirmed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"The {what} couldn't be confirmed to {options.Tolerance:G3}.")));
    }

    /// <summary>
    /// The volume or area to <paramref name="options"/>, or NaN where it couldn't be confirmed: for the kernel's checks and
    /// proofs, each of which compares it so that a NaN fails (decision 2460).
    /// </summary>
    internal static double VolumeOrNaN(in Shape shape, MassOptions options)
    {
        try
        {
            return shape.IntegrateVolumeOrThrow(options);
        }
        catch (UnconfirmedMeasureException)
        {
            return double.NaN;
        }
    }

    /// <summary>The area to <paramref name="options"/>, or NaN where it couldn't be confirmed (<see cref="VolumeOrNaN"/>).</summary>
    internal static double AreaOrNaN(in Shape shape, MassOptions options)
    {
        try
        {
            return shape.IntegrateAreaOrThrow(options);
        }
        catch (UnconfirmedMeasureException)
        {
            return double.NaN;
        }
    }

    internal static MassProperties ToMassProperties(Properties props, Dimension dimension, Shape shape = default)
    {
        double mass = props.Mass();
        // Without mass there is no centre: the origin of the shape's placement is given, as OCCT gives it, not the point the
        // sums were taken about (decision 83013)
        Point3D centre = Math.Abs(mass) < 1e-20 && !shape.IsDefault ? new Point3D(0, 0, 0).Transformed(shape.Placement.Transform) : props.CentreOfMass();
        props.StaticMoments(out double mx, out double my, out double mz);
        (double, double, double) moments = (0, 0, 0);
        (Direction3D, Direction3D, Direction3D) axes = (Direction3D.UnitX, Direction3D.UnitY, Direction3D.UnitZ);
        if (mass != 0)
        {
            PrincipalProperties principal = props.PrincipalProperties();
            principal.Moments(out double i1, out double i2, out double i3);
            moments = (i1, i2, i3);
            axes = (new Direction3D(principal.FirstAxisOfInertia()), new Direction3D(principal.SecondAxisOfInertia()),
                    new Direction3D(principal.ThirdAxisOfInertia()));
        }

        return new MassProperties
        {
            Dimension = dimension,
            Mass = mass,
            CenterOfMass = centre,
            Inertia = props.MatrixOfInertia(),
            StaticMoments = new Vector3D(mx, my, mz),
            PrincipalMoments = moments,
            PrincipalAxes = axes,
        };
    }

    private static BoundingBox ToBoundingBox(in Box box)
    {
        if (box.IsVoid)
        {
            return Kerf.Geometry.BoundingBox.Empty;
        }

        box.Get(out double xMin, out double yMin, out double zMin, out double xMax, out double yMax, out double zMax);
        return new BoundingBox(new Point3D(xMin, yMin, zMin), new Point3D(xMax, yMax, zMax));
    }

    // The share of a distance its searches prove it to (PairNearest's; a point's from a face is proved closer)
    private const double AllowanceShare = 1e-3;

    /// <summary>The distance between two shapes with the default options, as <c>Distance</c> gives it (for LooseFaces).</summary>
    internal static Result<DistanceResult> DistanceBetween(in Shape a, in Shape b) => DistanceCore(a, b, DistanceOptions.Default, CancellationToken.None);

    // Kerf (decision 3692): the failures inside the classifier a public classification answers UNKNOWN for, with a
    // warning naming them: anything but cancellation, an expected failure (which keeps its own diagnostic) and the
    // process's own faults. The caller's misuse (a point past 2e100, a NaN tolerance) is refused before the classifier
    // runs, so an ArgumentException caught here is the engine's own (a zero-norm direction), not the caller's
    internal static bool ClassificationFailed(Exception e) =>
        e is not (OperationCanceledException or OutOfMemoryException or InsufficientExecutionStackException) && !ExpectedFailures.Is(e);

    // Kerf (decision 3692): the warning of a classification that failed: the exception's type and message, and where it
    // was thrown (its first frames), so a bug stays visible in logs and tests
    internal static Diagnostic FailedClassification(in Point3D point, Exception e)
    {
        var frames = new System.Diagnostics.StackTrace(e, false).GetFrames()
            .Select(System.Diagnostics.DiagnosticMethodInfo.Create)
            .Where(m => m?.DeclaringTypeName is { } t && t.StartsWith("Kerf.", StringComparison.Ordinal)
                        && !t.EndsWith(".Refusal", StringComparison.Ordinal))
            .Take(4)
            .Select(m => ShortTypeName(m!.DeclaringTypeName) + "." + m.Name);
        string where = string.Join(" <- ", frames);
        return Diagnostic.Warning(MeasurementDiagnostics.ClassificationFailed, string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $"Whether the point ({point.X:G9}, {point.Y:G9}, {point.Z:G9}) is inside the shape couldn't be decided: the classifier failed with {e.GetType().Name}: {e.Message}{(where.Length > 0 ? " (in " + where + ")" : "")}. This is a fault of the kernel or of a damaged shape; the answer is Unknown."));
    }

    // A type's name without its namespace or generic arguments (Kerf.Engine.X.Inter`10[...] gives Inter)
    private static string ShortTypeName(string full)
    {
        int generic = full.IndexOfAny(['`', '[']);
        string name = generic >= 0 ? full[..generic] : full;
        return name[(name.LastIndexOfAny(['.', '+']) + 1)..];
    }

    // Kerf (decision 3336): a point's state with the shape's loose faces (those no shell holds) tested by LooseFaces, which
    // the classifier never walks: ON on one of them; with no shell, OUT off them, or undecided where their test couldn't
    // be made (an UndecidedPointException where decided, Unknown otherwise); with shells too, the classifier's state
    private static Containment StateWithLooseFaces(in Shape s, in Point3D point, double tolerance, bool decided)
    {
        if (LooseFaces.Of(s) is { } loose)
        {
            bool? on = LooseFaces.IsOnAny(loose, point, tolerance);
            if (on == true)
            {
                return Containment.On;
            }
            if (!LooseFaces.HasShells(s))
            {
                if (on == false)
                {
                    return Containment.Out;
                }
                Diagnostic why = Diagnostic.Error(MeasurementDiagnostics.ClassificationUnknown, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"Whether the point ({point.X:G9}, {point.Y:G9}, {point.Z:G9}) is on the face couldn't be decided: the search of the face for a point within the tolerance couldn't finish."));
                return decided ? throw new UndecidedPointException(why) : Containment.Unknown;
            }
        }

        return decided ? KeptClassifiers.Decided(s, point, tolerance) : KeptClassifiers.State(s, point, tolerance);
    }

    private static Result<DistanceResult> DistanceCore(in Shape a, in Shape b, DistanceOptions options, CancellationToken cancellationToken)
    {
        cancellationToken = Cancellation.Effective(cancellationToken);
        using Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken);
        Cancellation.ThrowIfRequested(cancellationToken);
        var indicator = new ProgressIndicator(cancellationToken);
        var calc = new DistanceShapeShape();
        calc.SetDeflection(options.Deflection);
        calc.SetMultiThread(options.Parallel);
        calc.SetSolidsWithin(true); // Kerf (decision 3471): inside a solid of a compound (any Part's) is inside
        calc.LoadS1(a);
        calc.LoadS2(b);
        try
        {
            calc.Perform(indicator.Start());
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ExpectedFailures.Is(e))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            return Result<DistanceResult>.Failure(OperationDiagnostics.FromException(e));
        }

        Cancellation.ThrowIfRequested(cancellationToken);
        if (!calc.IsDone || calc.SolutionCount == 0)
        {
            return Result<DistanceResult>.Failure(Diagnostic.Error(MeasurementDiagnostics.DistanceFailed, "The distance between the shapes couldn't be computed."));
        }

        var solutions = ImmutableArray.CreateBuilder<DistanceSolution>(calc.SolutionCount);
        for (int i = 1; i <= calc.SolutionCount; i++)
        {
            SupportType typeA = calc.SupportTypeShape1(i), typeB = calc.SupportTypeShape2(i);
            solutions.Add(new DistanceSolution(calc.PointOnShape1(i), calc.PointOnShape2(i),
                                               Kind(typeA), calc.SupportOnShape1(i), Parameters(calc, i, typeA, first: true),
                                               Kind(typeB), calc.SupportOnShape2(i), Parameters(calc, i, typeB, first: false)));
        }

        // Kerf (decision 2733): the solutions kept are those within the deflection of the least; the nearest first, so that
        // the first pair's points are the value's (a vertex 5.7e-8 from a point on its edge came first, the value 0)
        var ordered = solutions.MoveToImmutable().OrderBy(s => s.PointOnA.DistanceTo(s.PointOnB)).ToImmutableArray();

        // Kerf (decision 2727): the searches prove the least to within the deflection or a thousandth of the distance; the
        // allowance is what they did prove (decision 2795): the deflection where every pair near enough was settled in
        // closed form, as far below the value as a search's proof or an unproved bound reaches otherwise, never more than
        // the share, past which the warning below says what was proved
        double tolerance = Math.Max(options.Deflection, Tolerances.Linear);
        double share = Math.Max(tolerance, AllowanceShare * calc.Value());
        double floor = Math.Min(calc.ProvedFloor, calc.UnprovenBelow);
        double allowance = double.IsFinite(floor) ? Math.Min(share, Math.Max(tolerance, calc.Value() - floor)) : tolerance;
        // Kerf (decision 2949): a face's own boundary, its pcurves' points, may be nearer than its edges' curves, which are
        // measured in its place, by as much as they are apart, for any shapes with faces. The pair of edges found is proved
        // only to its own proof, so the value may be above the truth by that proof and both shapes' gaps: they are added,
        // past the share's cap, which is the proof's alone
        if (!calc.InnerSolution())
        {
            allowance += calc.BoundaryGap;
        }

        // Kerf (decision 2795, the review's nit): a vertex inside a solid by no more than the classifier's margin (the
        // model's tolerance, or an edge's or vertex's own, within which the point is on it) reads as its distance to the
        // boundary, up to about that margin, where 0 is right: the allowance covers it, twice over, wherever a solid was
        // classified against and no point was found inside. Twice the model's tolerance always; an edge's or vertex's own
        // only where it could have done it (decisions 2751 and 2949: near such a vertex, and at least half the value)
        if (!calc.InnerSolution() && calc.HasSolid)
        {
            allowance = Math.Max(allowance, 2 * Math.Max(Tolerances.Linear, calc.ClassifierMargin));
        }

        // Kerf (decision 3473): a foot nearer than the value that the classifier could tell only as on a face's boundary may be
        // inside the face, within 1e-9 of its parameters (3e-6 on a radius of 3000): the allowance covers it
        double beside = calc.InnerSolution() ? 0 : calc.Value() - calc.OnBoundary;
        if (beside > allowance)
        {
            allowance = beside + tolerance;
        }

        var result = new DistanceResult
        {
            Value = calc.Value(), Solutions = ordered, IsInside = calc.InnerSolution(), Uncertainty = allowance,
        };

        // Kerf (decision 2792): a vertex near a solid's boundary that couldn't be classified may be inside, the distance 0.
        // A value within the model's tolerance is 0 already, as near as a distance is known
        if (!result.IsInside && calc.InsideUndecided && result.Value > Tolerances.Linear)
        {
            var warning = Diagnostic.Warning(MeasurementDiagnostics.DistanceUnproven, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The distance {result.Value:G6} isn't proved: whether a vertex of one shape is inside a solid of the other couldn't be decided, so the shapes may overlap and the distance may be 0."))
                .WithValue("found", result.Value).WithValue("lower", 0.0);
            return Result<DistanceResult>.Success(result, [warning]);
        }

        // Kerf (decision 2736): a face searched only so far leaves the value unproved by what it left
        if (!result.IsInside && calc.UnprovenBelow < result.Value - share)
        {
            double lower = calc.UnprovenBelow;
            var warning = Diagnostic.Warning(MeasurementDiagnostics.DistanceUnproven, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The distance {result.Value:G6} isn't proved the least: a face couldn't be searched to the end for a nearer point, and the least distance may be as low as {lower:G6}."))
                .WithValue("found", result.Value).WithValue("lower", lower);
            return Result<DistanceResult>.Success(result, [warning]);
        }

        return result;
    }

    private static ClosestFeatureKind Kind(SupportType type) => type switch
    {
        SupportType.IsVertex => ClosestFeatureKind.Vertex,
        SupportType.IsOnEdge => ClosestFeatureKind.Edge,
        _ => ClosestFeatureKind.Face,
    };

    private static Point2D Parameters(DistanceShapeShape calc, int i, SupportType type, bool first)
    {
        double u = 0, v = 0;
        switch (type)
        {
            case SupportType.IsOnEdge when first:
                calc.ParOnEdgeS1(i, out u);
                break;
            case SupportType.IsOnEdge:
                calc.ParOnEdgeS2(i, out u);
                break;
            case SupportType.IsInFace when first:
                calc.ParOnFaceS1(i, out u, out v);
                break;
            case SupportType.IsInFace:
                calc.ParOnFaceS2(i, out u, out v);
                break;
        }

        return new Point2D(u, v);
    }

    private static Shape NotNull(Shape shape, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(shape))] string? name = null)
        => shape.IsDefault ? throw new KernelArgumentException("The shape is null.", name) : shape;

    // Kerf (decision 3686): a point to classify with a NaN or infinite coordinate, or a NaN tolerance, is the caller's argument,
    // refused before any work on every shape alike (a NaN tolerance threw only where the shape had a loose face)
    internal static void Finite(in Point3D point, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(point))] string? name = null)
    {
        // OCCT's infinity, Precision.Infinite() (2e100), is the bound: past it the classifier's ray from the point squares its
        // coordinates past a double's range, and a point at 1e300 threw a zero-norm direction from inside the classifier
        double at = Precision.Infinite();
        if (!(Math.Abs(point.X) < at) || !(Math.Abs(point.Y) < at) || !(Math.Abs(point.Z) < at))
        {
            throw new KernelArgumentException(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The point ({point.X}, {point.Y}, {point.Z}) isn't finite, or is past the kernel's infinity, 2e100, so it has no place to classify."), name);
        }
    }

    internal static void NotNaN(double tolerance, [System.Runtime.CompilerServices.CallerArgumentExpression(nameof(tolerance))] string? name = null)
    {
        if (double.IsNaN(tolerance))
        {
            throw new KernelArgumentException("The tolerance is NaN.", name);
        }
    }
}

/// <summary>
/// A shape as the queries that read solids take it (decision 2809): each mesh in it the solid it bounds, or a failure
/// naming why one bounds none and where to see it made (<c>TriangleMesh.ToSolid</c>, the modelling layer's
/// <c>Operations.MeshToSolid</c>).
/// </summary>
internal static class MeshSolids
{
    public static Result<Shape> Of(Shape shape, string what, List<Diagnostic> warnings)
    {
        if (shape.IsDefault || !TriangleMesh.HasMeshOnlyFace(shape))
        {
            return shape;
        }

        Result<Shape> solid = MeshParts.SolidOf(shape);
        if (!solid.TryGetValue(out Shape made))
        {
            return Result<Shape>.Failure([.. solid.Diagnostics.Select(d => d.IsError ? d with
            {
                Message = $"{what} of a mesh is the solid's it bounds, and it bounds none: {d.Message} (TriangleMesh.ToSolid, Operations.MeshToSolid in the modelling layer, say the same.)",
            } : d)]);
        }

        warnings.AddRange(solid.Diagnostics);
        return made;
    }

    public static Shape OrThrow(Shape shape, string what)
    {
        Result<Shape> solid = Of(shape, what, []);
        return solid.TryGetValue(out Shape made) ? made : throw new UnconfirmedMeasureException(solid.Diagnostics.First(d => d.IsError));
    }
}

