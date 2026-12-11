// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Construction.Curves;
using Kerf.Engine.Construction.Values;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine;

namespace Kerf.Geometry;

/// <summary>
/// Geometry's operations (docs/api/geometry.md): arcs and segments, fitting, conversion, projection and intersection.
/// Each is a C# 14 extension member, so <c>TrimmedCurve3D.ArcThrough(…)</c>, <c>curve.Project(point)</c> and
/// <c>GeometryOperations.Project(curve, point)</c> all work. A failure a caller should expect is a failed result;
/// misuse (a null, too few points) throws.
/// </summary>
public static partial class GeometryOperations
{
    // --- Arcs and segments (GC_MakeArcOf…, GC_MakeSegment)

    extension(TrimmedCurve3D)
    {
        /// <summary>The arc of circle from <paramref name="start"/> through <paramref name="middle"/> to <paramref name="end"/>.</summary>
        public static Result<TrimmedCurve3D> ArcThrough(Point3D start, Point3D middle, Point3D end) =>
            Made(() => new MakeArcOfCircle(start, middle, end), static m => m.IsDone, static m => m.Status(), static m => m.Value());

        /// <summary>The arc of circle from <paramref name="start"/> to <paramref name="end"/>, leaving
        /// <paramref name="start"/> along <paramref name="tangent"/>.</summary>
        public static Result<TrimmedCurve3D> ArcFromTangent(Point3D start, Vector3D tangent, Point3D end) =>
            Made(() => new MakeArcOfCircle(start, tangent, end), static m => m.IsDone, static m => m.Status(), static m => m.Value());

        /// <summary>The arc of <paramref name="circle"/> between two angles, counter-clockwise about its axis
        /// unless <paramref name="counterclockwise"/> is false.</summary>
        public static Result<TrimmedCurve3D> Arc(in Circle3D circle, Angle startAngle, Angle endAngle, bool counterclockwise = true)
            => Arc(circle, startAngle.Radians, endAngle.Radians, counterclockwise);

        /// <summary>The arc of <paramref name="circle"/> between two angles (radians), counter-clockwise about its axis
        /// unless <paramref name="counterclockwise"/> is false.</summary>
        internal static Result<TrimmedCurve3D> Arc(in Circle3D circle, double startAngle, double endAngle, bool counterclockwise = true)
        {
            Circle3D c = circle;
            return Made(() => new MakeArcOfCircle(c, startAngle, endAngle, counterclockwise), static m => m.IsDone, static m => m.Status(), static m => m.Value());
        }

        /// <summary>The arc of <paramref name="ellipse"/> between two parameters.</summary>
        public static Result<TrimmedCurve3D> Arc(in Ellipse3D ellipse, Angle startAngle, Angle endAngle, bool counterclockwise = true)
            => Arc(ellipse, startAngle.Radians, endAngle.Radians, counterclockwise);

        /// <summary>The arc of <paramref name="ellipse"/> between two parameters (radians).</summary>
        internal static Result<TrimmedCurve3D> Arc(in Ellipse3D ellipse, double startAngle, double endAngle, bool counterclockwise = true)
        {
            Ellipse3D e = ellipse;
            return Made(() => new MakeArcOfEllipse(e, startAngle, endAngle, counterclockwise), static m => m.IsDone, static m => m.Status(), static m => m.Value());
        }

        /// <summary>The arc of <paramref name="hyperbola"/> between two parameters.</summary>
        public static Result<TrimmedCurve3D> Arc(in Hyperbola3D hyperbola, double start, double end, bool counterclockwise = true)
        {
            Hyperbola3D h = hyperbola;
            return Made(() => new MakeArcOfHyperbola(h, start, end, counterclockwise), static m => m.IsDone, static m => m.Status(), static m => m.Value());
        }

        /// <summary>The arc of <paramref name="parabola"/> between two parameters.</summary>
        public static Result<TrimmedCurve3D> Arc(in Parabola3D parabola, double start, double end, bool counterclockwise = true)
        {
            Parabola3D p = parabola;
            return Made(() => new MakeArcOfParabola(p, start, end, counterclockwise), static m => m.IsDone, static m => m.Status(), static m => m.Value());
        }

        /// <summary>The straight segment from <paramref name="start"/> to <paramref name="end"/>.</summary>
        public static Result<TrimmedCurve3D> Segment(Point3D start, Point3D end) =>
            Made(() => new MakeSegment(start, end), static m => m.IsDone, static m => m.Status(), static m => m.Value());
    }

    // --- Fitting (GeomAPI_Interpolate, GeomAPI_PointsToBSpline…, GeomConvert_CompCurveToBSplineCurve)

    extension(BSplineCurve3D)
    {
        /// <summary>The B-spline through <paramref name="points"/>, in order.</summary>
        /// <exception cref="ArgumentException">Fewer than two points, or tangents or parameters of the wrong count.</exception>
        public static Result<BSplineCurve3D> Interpolate(ReadOnlySpan<Point3D> points, InterpolationOptions? options = null)
        {
            options ??= InterpolationOptions.Default;
            if (points.Length < 2)
            {
                throw new KernelArgumentException("Interpolation needs at least two points.", nameof(points));
            }
            ImmutableArray<Vector3D> tangents = options.Tangents.IsDefault ? [] : options.Tangents;
            ImmutableArray<double> parameters = options.Parameters.IsDefault ? [] : options.Parameters;
            int count = points.Length;
            if (tangents.Length is not (0 or 2) && tangents.Length != count)
            {
                throw new KernelArgumentException("Give no tangents, one at each end, or one at every point.", nameof(options));
            }
            if (!parameters.IsEmpty && parameters.Length != points.Length + (options.Periodic ? 1 : 0))
            {
                throw new KernelArgumentException("Give one parameter for every point (and one more, for the closing point, if periodic), or none.",
                                            nameof(options));
            }

            var poles = new NCollection_HArray1<Point3D>(GeometryArrays.Of(points));
            return Guarded(GeometryDiagnostics.InterpolationFailed, () =>
            {
                ApiInterpolate interpolate;
                try
                {
                    interpolate = parameters.IsEmpty
                        ? new ApiInterpolate(poles, options.Periodic, options.Tolerance)
                        : new ApiInterpolate(poles, new NCollection_HArray1<double>(GeometryArrays.Of(parameters.AsSpan())), options.Periodic, options.Tolerance);
                }
                catch (Exception caught) when (Refusal.Of(caught) is ConstructionErrorException)
                {
                    return Result<BSplineCurve3D>.Failure(Diagnostic.Error(GeometryDiagnostics.InterpolationFailed,
                        "Two points coincide (within the tolerance), so no curve passes through them in turn."));
                }

                if (tangents.Length == count)
                {
                    // A zero tangent leaves its point's tangent free
                    var flags = new NCollection_HArray1<bool>(1, count, true);
                    for (int i = 0; i < count; i++)
                    {
                        flags.SetValue(i + 1, tangents[i].MagnitudeSquared > 0);
                    }
                    interpolate.Load(GeometryArrays.Of(tangents.AsSpan()), flags, options.ScaleTangents);
                }
                else if (tangents.Length == 2)
                {
                    interpolate.Load(tangents[0], tangents[1], options.ScaleTangents);
                }

                interpolate.Perform();
                return interpolate.IsDone
                    ? interpolate.Curve()
                    : Result<BSplineCurve3D>.Failure(Diagnostic.Error(GeometryDiagnostics.InterpolationFailed, "No B-spline passes through the points with these tangents and parameters."));
            });
        }

        /// <summary>A B-spline fitted to <paramref name="points"/> within the options' tolerance.</summary>
        /// <exception cref="ArgumentException">Fewer than two points, or degrees out of order.</exception>
        public static Result<BSplineCurve3D> Approximate(ReadOnlySpan<Point3D> points, ApproximationOptions? options = null)
        {
            options ??= ApproximationOptions.Default;
            if (points.Length < 2)
            {
                throw new KernelArgumentException("Approximation needs at least two points.", nameof(points));
            }
            CheckDegrees(options);
            NCollection_Array1<Point3D> array = GeometryArrays.Of(points);
            return Guarded(GeometryDiagnostics.ApproximationFailed, () =>
            {
                var fit = options.Smoothing is var (length, curvature, torsion)
                    ? new PointsToBSpline(array, length, curvature, torsion, options.MaxDegree, options.Continuity, options.Tolerance)
                    : new PointsToBSpline(array, options.Parametrization, options.MinDegree, options.MaxDegree, options.Continuity, options.Tolerance);
                return fit.IsDone
                    ? fit.Curve()
                    : Result<BSplineCurve3D>.Failure(Diagnostic.Error(GeometryDiagnostics.ApproximationFailed, $"No B-spline of degree {options.MinDegree} to {options.MaxDegree} fits the points within {options.Tolerance}."));
            });
        }

        /// <summary>One B-spline joining <paramref name="curves"/> end to end, in order (each may be reversed to fit).</summary>
        /// <exception cref="ArgumentException">No curves, or a null among them.</exception>
        public static Result<BSplineCurve3D> Join(IEnumerable<BoundedCurve3D> curves, double tolerance = Tolerances.Linear)
        {
            KernelArgumentNullException.ThrowIfNull(curves);
            BoundedCurve3D[] list = [.. curves];
            if (list.Length == 0 || Array.IndexOf(list, null) >= 0)
            {
                throw new KernelArgumentException("Join needs at least one curve, and no nulls.", nameof(curves));
            }
            return Guarded(GeometryDiagnostics.ConversionFailed, () =>
            {
                var join = new CompCurveToBSplineCurve(list[0]);
                for (int i = 1; i < list.Length; i++)
                {
                    if (!join.Add(list[i], tolerance))
                    {
                        return Result<BSplineCurve3D>.Failure(Diagnostic.Error(GeometryDiagnostics.NotConnected,
                            $"Curve {i} doesn't meet the curves before it within {tolerance}."));
                    }
                }
                return join.BSplineCurve() is { } joined
                    ? joined
                    : Result<BSplineCurve3D>.Failure(Diagnostic.Error(GeometryDiagnostics.ConversionFailed, "The curves couldn't be joined."));
            });
        }
    }

    extension(BSplineSurface)
    {
        /// <summary>A B-spline surface fitted to a grid of points (rows along U, columns along V).</summary>
        /// <exception cref="ArgumentException">Fewer than two rows or columns, or degrees out of order.</exception>
        public static Result<BSplineSurface> Approximate(Grid<Point3D> points, ApproximationOptions? options = null)
        {
            options ??= ApproximationOptions.Default;
            if (points.RowCount < 2 || points.ColumnCount < 2)
            {
                throw new KernelArgumentException("Approximation needs at least two rows and two columns of points.", nameof(points));
            }
            CheckDegrees(options);
            NCollection_Array2<Point3D> array = GeometryArrays.Of(points);
            return Guarded(GeometryDiagnostics.ApproximationFailed, () =>
            {
                var fit = options.Smoothing is var (length, curvature, torsion)
                    ? new PointsToBSplineSurface(array, length, curvature, torsion, options.MaxDegree, options.Continuity, options.Tolerance)
                    : new PointsToBSplineSurface(array, options.Parametrization, options.MinDegree, options.MaxDegree, options.Continuity, options.Tolerance);
                return fit.IsDone
                    ? fit.Surface()
                    : Result<BSplineSurface>.Failure(Diagnostic.Error(GeometryDiagnostics.ApproximationFailed, $"No B-spline surface of degree {options.MinDegree} to {options.MaxDegree} fits the points within {options.Tolerance}."));
            });
        }
    }

    // --- Conversion, projection and intersection of curves

    /// <summary>
    /// The points of the curve nearest to <paramref name="point"/>, nearest first, as <c>Project</c> gives them, but
    /// empty only where OCCT's projection fails: a bug in the port (an exception that isn't OCCT's) is let through rather
    /// than taken as no foot, for callers that must tell the two apart (the 2D fillet's measures, decision 2884, round 9).
    /// </summary>
    internal static ImmutableArray<CurvePoint> ProjectOrFail(Curve3D curve, Point3D point)
    {
        try
        {
            var projection = new ProjectPointOnCurve(point, curve);
            var points = ImmutableArray.CreateBuilder<CurvePoint>(projection.NbPoints());
            for (int i = 1; i <= projection.NbPoints(); i++)
            {
                points.Add(new CurvePoint(projection.Parameter(i), projection.Point(i), projection.Distance(i)));
            }
            // Stable, so of equally near points the first OCCT found comes first, as its LowerDistance picks it
            return [.. points.OrderBy(static p => p.Distance)];
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return [];
        }
    }

    extension(Curve3D curve)
    {
        /// <summary>
        /// True if the curve lies in a plane within <paramref name="tolerance"/> (0 for the confusion tolerance), OCCT's
        /// <c>ShapeAnalysis_Curve::IsPlanar</c>: lines, conics, trimmed and offset curves of them, B-spline and Bezier
        /// curves by their poles; false for any other curve. With <paramref name="normal"/>, the plane must be normal to it.
        /// </summary>
        public bool IsPlanar(Direction3D? normal = null, double tolerance = 0)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            Engine.Geometry.Xyz n = normal is { } d ? d.XYZ() : default;
            return CurveAnalysis.IsPlanar(curve, ref n, tolerance);
        }

        /// <summary>The curve as a B-spline: exactly where OCCT can, else approximated within the options.</summary>
        /// <remarks>
        /// An approximation keeps the curve's parameter, and is checked against the curve at the same parameter at points
        /// spread densely along each of its spans and the curve's own. Where the whole curve's doesn't come within the
        /// tolerance (OCCT's approximation of a long offset curve can run out of segments and stop short of it, saying
        /// nothing), the curve is approximated piece by piece, between its own breaks of continuity and then halves of
        /// those, and the pieces joined, each as smooth to the next as the approximation's continuity, or the curve
        /// itself at that point, allows. Where even that doesn't come within the tolerance, the conversion fails with
        /// <see cref="GeometryDiagnostics.ConversionInexact"/>, never returning a curve further off than asked.
        /// </remarks>
        public Result<BSplineCurve3D> ToBSpline(ConversionOptions? options = null)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            options ??= ConversionOptions.Default;
            Curve3D source = curve;
            return Guarded(GeometryDiagnostics.ConversionFailed, () =>
            {
                if (!options.ForceApproximation)
                {
                    // Kerf (decision 2797): GeomConvert's conversion is exact but for an offset curve, which it
                    // approximates within a fixed 1e-4 and keeps, reporting where it misses: a conversion that reported
                    // anything isn't exact, and is approximated within the tolerance asked below
                    using InexactFits.Scope inexact = InexactFits.Watch();
                    try
                    {
                        if (!IsOffset(source))
                        {
                            BSplineCurve3D converted = GeomConvert.CurveToBSplineCurve(source, options.Parametrization switch
                            {
                                ConicParametrization.QuasiAngular => ParameterisationType.QuasiAngular,
                                ConicParametrization.RationalC1 => ParameterisationType.RationalC1,
                                _ => ParameterisationType.TgtThetaOver2,
                            });
                            if (inexact.Recorded.Count == 0)
                            {
                                return converted;
                            }
                        }
                    }
                    catch (Exception caught) when (Refusal.IsFailure(caught))
                    {
                        // Not convertible exactly (an untrimmed line): approximate
                    }
                }
                if (source.Range.IsInfinite)
                {
                    return Result<BSplineCurve3D>.Failure(Diagnostic.Error(GeometryDiagnostics.ConversionFailed, "An unbounded curve can't be converted to a B-spline."));
                }
                return CheckedApproximation.Of(source, options);
            });
        }

        /// <summary>The curve in the 2D coordinates of <paramref name="plane"/>; it must lie in the plane.</summary>
        public Result<Curve2D> ToCurve2D(in Plane3D plane)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            Plane3D p = plane;
            Curve3D source = curve;
            return Guarded(GeometryDiagnostics.ConversionFailed, () => Projections.To2d(source, p) is { } flat
                ? flat
                : Result<Curve2D>.Failure(Diagnostic.Error(GeometryDiagnostics.ConversionFailed, "The curve can't be expressed in the plane's coordinates.")));
        }

        /// <summary>The points of the curve nearest to <paramref name="point"/> (the extrema of the distance), nearest
        /// first; empty if there are none.</summary>
        public ImmutableArray<CurvePoint> Project(Point3D point)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            try
            {
                return ProjectOrFail(curve, point);
            }
            catch (Exception e) when (ModelAlgo.IsCaughtFailure(e))
            {
                return [];
            }
        }

        /// <summary>The point of the curve nearest to <paramref name="point"/>, if the projection finds one.</summary>
        public bool TryProjectNearest(Point3D point, out CurvePoint nearest)
        {
            ImmutableArray<CurvePoint> all = curve.Project(point);
            nearest = all.IsEmpty ? default : all[0];
            return !all.IsEmpty;
        }

        /// <summary>The points where the curve crosses <paramref name="surface"/>. Where the curve lies in the surface
        /// along a stretch, that stretch isn't a point, and the result carries a warning.</summary>
        public Result<ImmutableArray<CurveSurfaceHit>> Intersect(Surface surface)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            KernelArgumentNullException.ThrowIfNull(surface);
            Curve3D source = curve;
            return Guarded(GeometryDiagnostics.IntersectionFailed, () =>
            {
                var intersection = new CurveSurfaceIntersection(source, surface);
                if (!intersection.IsDone)
                {
                    return Result<ImmutableArray<CurveSurfaceHit>>.Failure(Diagnostic.Error(GeometryDiagnostics.IntersectionFailed, "The curve's intersection with the surface couldn't be computed."));
                }
                var hits = ImmutableArray.CreateBuilder<CurveSurfaceHit>(intersection.PointCount);
                for (int i = 1; i <= intersection.PointCount; i++)
                {
                    intersection.Parameters(i, out double u, out double v, out double w);
                    hits.Add(new CurveSurfaceHit(intersection.Point(i), w, u, v));
                }
                ImmutableArray<Diagnostic> warnings = intersection.SegmentCount > 0
                    ? [Diagnostic.Warning(GeometryDiagnostics.CurveInSurface, $"The curve lies in the surface along {intersection.SegmentCount} stretch(es), which aren't points.")]
                    : [];
                return Result<ImmutableArray<CurveSurfaceHit>>.Success(hits.MoveToImmutable(), warnings);
            });
        }

        /// <summary>
        /// The local extrema of the distance between the curve on <paramref name="curveRange"/> and the surface on
        /// <paramref name="uRange"/> by <paramref name="vRange"/> (OCCT's <c>GeomAPI_ExtremaCurveSurface</c>), the minima
        /// where the curve touches or comes nearest the surface among them; empty where there are none. Only extrema inside
        /// the ranges are given, not those on their bounds; and a place where the curve crosses the surface, the distance
        /// nought there but not smoothly least, needn't be among them. Fails where they can't be computed, or where the
        /// curve keeps one distance from the surface (lies on a surface parallel to it), so that they aren't points; that
        /// failure carries the distance (value <c>distance</c>).
        /// </summary>
        /// <exception cref="ArgumentException">A bound of a range is NaN.</exception>
        public Result<ImmutableArray<CurveSurfaceExtremum>> Extrema(Surface surface, Interval curveRange, Interval uRange, Interval vRange)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            KernelArgumentNullException.ThrowIfNull(surface);
            if (double.IsNaN(curveRange.Minimum) || double.IsNaN(curveRange.Maximum))
                throw new KernelArgumentException("The curve's range has a bound that is NaN.", nameof(curveRange));
            if (double.IsNaN(uRange.Minimum) || double.IsNaN(uRange.Maximum))
                throw new KernelArgumentException("The u range has a bound that is NaN.", nameof(uRange));
            if (double.IsNaN(vRange.Minimum) || double.IsNaN(vRange.Maximum))
                throw new KernelArgumentException("The v range has a bound that is NaN.", nameof(vRange));
            Curve3D source = curve;
            return Guarded(GeometryDiagnostics.ExtremaFailed, () =>
            {
                double tol = Precision.PConfusion();
                var extrema = new Engine.Extrema.ExtCS();
                extrema.Initialize(new Engine.Geometry.Adaptors.SurfaceAdaptor(surface, uRange.Minimum, uRange.Maximum, vRange.Minimum, vRange.Maximum),
                    uRange.Minimum, uRange.Maximum, vRange.Minimum, vRange.Maximum, tol, tol);
                extrema.Perform(new Engine.Geometry.Adaptors.CurveAdaptor(source, curveRange.Minimum, curveRange.Maximum), curveRange.Minimum, curveRange.Maximum);
                if (!extrema.IsDone)
                {
                    return Result<ImmutableArray<CurveSurfaceExtremum>>.Failure(Diagnostic.Error(GeometryDiagnostics.ExtremaFailed, "The extrema of the distance between the curve and the surface couldn't be computed."));
                }
                if (extrema.IsParallel)
                {
                    var parallel = Diagnostic.Error(GeometryDiagnostics.ExtremaFailed, "The curve keeps one distance from the surface, so the extrema of the distance aren't points.");
                    return Result<ImmutableArray<CurveSurfaceExtremum>>.Failure(extrema.ExtCount > 0 ? parallel.WithValue("distance", Math.Sqrt(extrema.SquareDistance(1))) : parallel);
                }
                var found = ImmutableArray.CreateBuilder<CurveSurfaceExtremum>(extrema.ExtCount);
                for (int i = 1; i <= extrema.ExtCount; i++)
                {
                    extrema.Points(i, out var onCurve, out var onSurface);
                    onSurface.Parameter(out double su, out double sv);
                    found.Add(new CurveSurfaceExtremum(onCurve.Parameter(), onCurve.Value(), su, sv, onSurface.Value(), Math.Sqrt(extrema.SquareDistance(i))));
                }
                return Result<ImmutableArray<CurveSurfaceExtremum>>.Success(found.MoveToImmutable());
            });
        }
    }

    extension(Curve2D curve)
    {
        /// <summary>The 2D curve placed in <paramref name="plane"/>.</summary>
        public Curve3D ToCurve3D(in Plane3D plane)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            return Projections.To3d(curve, plane);
        }

        /// <summary>The points of the curve nearest to <paramref name="point"/> (the extrema of the distance, OCCT's
        /// <c>Geom2dAPI_ProjectPointOnCurve</c>), nearest first; empty if there are none.</summary>
        public ImmutableArray<CurvePoint2D> Project(Point2D point)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            try
            {
                var projection = new ProjectPointOnCurve2D(point, curve);
                var points = ImmutableArray.CreateBuilder<CurvePoint2D>(projection.NbPoints());
                for (int i = 1; i <= projection.NbPoints(); i++)
                {
                    points.Add(new CurvePoint2D(projection.Parameter(i), projection.Point(i), projection.Distance(i)));
                }

                // Stable, so of equally near points the first OCCT found comes first, as its LowerDistance picks it
                return [.. points.OrderBy(static p => p.Distance)];
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
            {
                return [];
            }
        }

        /// <summary>The points where the two curves cross (and touch); where they overlap along a stretch, the
        /// result carries a warning.</summary>
        public Result<ImmutableArray<CurveCurveHit2D>> Intersect(Curve2D other, double tolerance = 1e-6)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            KernelArgumentNullException.ThrowIfNull(other);
            Curve2D first = curve;
            return Guarded(GeometryDiagnostics.IntersectionFailed, () =>
            {
                var intersection = new CurveCurveIntersection2D(first, other, tolerance);
                var hits = ImmutableArray.CreateBuilder<CurveCurveHit2D>(intersection.NbPoints());
                for (int i = 1; i <= intersection.NbPoints(); i++)
                {
                    var hit = intersection.Intersector().Point(i);
                    var found = new CurveCurveHit2D(hit.Value(), hit.ParamOnFirst(), hit.ParamOnSecond());
                    // Kerf (OCCT #402, decision 2633): one crossing found twice, at parameters apart where a curve's parameter is slow, is
                    // one hit: the two points within the tolerance, and each curve within it of them between their parameters
                    if (!hits.Any(h => SameCrossing(first, other, h, found, tolerance)))
                    {
                        hits.Add(found);
                    }
                }
                ImmutableArray<Diagnostic> warnings = intersection.NbSegments() > 0
                    ? [Diagnostic.Warning(GeometryDiagnostics.CurvesOverlap, $"The curves overlap along {intersection.NbSegments()} stretch(es), which aren't points.")]
                    : [];
                return Result<ImmutableArray<CurveCurveHit2D>>.Success(hits.ToImmutable(), warnings);
            });
        }

        /// <summary>
        /// Where the curve crosses itself, within <paramref name="tolerance"/> (OCCT's <c>Geom2dAPI_InterCurveCurve</c> on one
        /// curve): each crossing's point and its two parameters. A stretch where it runs along itself is a warning.
        /// </summary>
        public Result<ImmutableArray<CurveCurveHit2D>> SelfIntersections(double tolerance = 1e-6)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            Curve2D source = curve;
            return Guarded(GeometryDiagnostics.IntersectionFailed, () =>
            {
                var intersection = new CurveCurveIntersection2D(source, tolerance);
                var hits = ImmutableArray.CreateBuilder<CurveCurveHit2D>(intersection.NbPoints());
                for (int i = 1; i <= intersection.NbPoints(); i++)
                {
                    var hit = intersection.Intersector().Point(i);
                    hits.Add(new CurveCurveHit2D(hit.Value(), hit.ParamOnFirst(), hit.ParamOnSecond()));
                }
                ImmutableArray<Diagnostic> warnings = intersection.NbSegments() > 0
                    ? [Diagnostic.Warning(GeometryDiagnostics.CurvesOverlap, $"The curve runs along itself over {intersection.NbSegments()} stretch(es), which aren't points.")]
                    : [];
                return Result<ImmutableArray<CurveCurveHit2D>>.Success(hits.MoveToImmutable(), warnings);
            });
        }
    }

    // --- Surfaces

    extension(Surface surface)
    {
        /// <summary>The points of the surface nearest to <paramref name="point"/> (the extrema of the distance), nearest
        /// first; empty if there are none.</summary>
        public ImmutableArray<SurfacePoint> Project(Point3D point)
        {
            KernelArgumentNullException.ThrowIfNull(surface);
            try
            {
                var projection = new ProjectPointOnSurface(point, surface);
                var points = ImmutableArray.CreateBuilder<SurfacePoint>(projection.NbPoints());
                for (int i = 1; i <= projection.NbPoints(); i++)
                {
                    projection.Parameters(i, out double u, out double v);
                    points.Add(new SurfacePoint(u, v, projection.Point(i), projection.Distance(i)));
                }
                // Stable, so of equally near points the first OCCT found comes first, as its LowerDistance picks it
                return [.. points.OrderBy(static p => p.Distance)];
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
            {
                return [];
            }
        }

        /// <summary>The point of the surface nearest to <paramref name="point"/>, if the projection finds one.</summary>
        public bool TryProjectNearest(Point3D point, out SurfacePoint nearest)
        {
            ImmutableArray<SurfacePoint> all = surface.Project(point);
            nearest = all.IsEmpty ? default : all[0];
            return !all.IsEmpty;
        }

        /// <summary>The curves where the two surfaces meet (empty if they don't).</summary>
        public Result<ImmutableArray<Curve3D>> Intersect(Surface other, double tolerance = Tolerances.Linear)
        {
            KernelArgumentNullException.ThrowIfNull(surface);
            KernelArgumentNullException.ThrowIfNull(other);
            Surface first = surface;
            return Guarded(GeometryDiagnostics.IntersectionFailed, () =>
            {
                var intersection = new SurfaceSurfaceIntersection(first, other, tolerance);
                if (!intersection.IsDone)
                {
                    return Result<ImmutableArray<Curve3D>>.Failure(Diagnostic.Error(GeometryDiagnostics.IntersectionFailed, "The surfaces' intersection couldn't be computed."));
                }
                var curves = ImmutableArray.CreateBuilder<Curve3D>(intersection.LineCount);
                for (int i = 1; i <= intersection.LineCount; i++)
                {
                    curves.Add(intersection.Line(i));
                }
                return curves.MoveToImmutable();
            });
        }

        /// <summary>Whether the surface is planar within <paramref name="tolerance"/>, and its plane if so (OCCT's
        /// <c>GeomLib_IsPlanarSurface</c>).</summary>
        public bool TryGetPlane(double tolerance, out Plane3D plane)
        {
            KernelArgumentNullException.ThrowIfNull(surface);
            var check = new IsPlanarSurface(surface, tolerance);
            plane = check.IsPlanar ? check.Plan() : default;
            return check.IsPlanar;
        }
    }

    // Kerf (decision 2797): an offset curve, or one trimmed from one, which has no exact B-spline
    private static bool IsOffset(Curve3D curve) => (curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve) is OffsetCurve3D;

    private static void CheckDegrees(ApproximationOptions options)
    {
        KernelArgumentOutOfRangeException.ThrowIfLessThan(options.MinDegree, 1, nameof(options));
        KernelArgumentOutOfRangeException.ThrowIfLessThan(options.MaxDegree, options.MinDegree, nameof(options));
        KernelArgumentOutOfRangeException.ThrowIfGreaterThan(options.MaxDegree, BSplineCurve3D.MaxDegree, nameof(options));
    }

    // A GC maker's result, or its status as a diagnostic
    private static Result<TrimmedCurve3D> Made<TMaker>(Func<TMaker> make, Func<TMaker, bool> isDone, Func<TMaker, ErrorType> status,
                                                       Func<TMaker, TrimmedCurve3D> value) =>
        Guarded(GeometryDiagnostics.ConstructionFailed, () =>
        {
            TMaker maker = make();
            return isDone(maker)
                ? value(maker)
                : Result<TrimmedCurve3D>.Failure(Diagnostic.Error(GeometryDiagnostics.ConstructionFailed, Describe(status(maker))));
        });

    private static string Describe(ErrorType status) => status switch
    {
        ErrorType.ConfusedPoints => "Two of the points coincide.",
        ErrorType.ColinearPoints => "The points are collinear, so no circle passes through them.",
        ErrorType.NegativeRadius or ErrorType.NullRadius or ErrorType.InvertRadius => "The radius isn't valid.",
        ErrorType.NullAxis or ErrorType.InvertAxis or ErrorType.NullVector => "A direction is zero or reversed.",
        ErrorType.NullAngle or ErrorType.BadAngle => "The angles don't make an arc.",
        _ => $"The curve can't be constructed ({FailureDiagnostics.Kebab(status.ToString())}).",
    };

    // Two hits that are one crossing: their points within the tolerance, and each curve's point halfway between their
    // parameters within it too, which a curve passing the same point twice (a loop) isn't
    private static bool SameCrossing(Curve2D first, Curve2D other, CurveCurveHit2D a, CurveCurveHit2D b, double tolerance)
        => a.Point.DistanceTo(b.Point) <= tolerance
           && first.Value(0.5 * (a.FirstParameter + b.FirstParameter)).DistanceTo(a.Point) <= tolerance
           && other.Value(0.5 * (a.SecondParameter + b.SecondParameter)).DistanceTo(a.Point) <= tolerance;

    // The engine's failures inside a geometry operation as a failed result (decision 1369's step 2, for values)
    private static Result<T> Guarded<T>(DiagnosticCode code, Func<Result<T>> run)
    {
        try
        {
            // Kerf (decision 2797): watched for approximations kept past their tolerance, as every public boundary is
            return InexactFits.Watched(run);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            Diagnostic engine = FailureDiagnostics.ToDiagnostic(e);
            return Result<T>.Failure(Diagnostic.Error(code, engine.Message));
        }
    }
}
