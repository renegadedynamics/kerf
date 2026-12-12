// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
//
// Unit 10M1: the moving frames along an edge's or a wire's curve, which the modelling layer's locations along curves use
// (OCCT's GeomFill trihedron laws).

using System.Collections.Immutable;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Topology;

namespace Kerf.Geometry;

/// <summary>How a moving frame along a curve turns (OCCT's GeomFill trihedron laws).</summary>
public enum CurveFrameMode
{
    /// <summary>The Frenet frame: the normal points to the centre of curvature, so it can flip where the curve straightens.</summary>
    Frenet = 0,

    /// <summary>
    /// The rotation-minimizing frame: it doesn't turn about the tangent, as a profile swept along the curve doesn't
    /// (decision 86001). Exact on lines, conics and planar curves; elsewhere carried by double reflection to 1e-10 rad.
    /// </summary>
    MinimalTwist = 1,
}

/// <summary>A frame on a curve: its point, and the unit tangent, normal and binormal there.</summary>
/// <param name="Point">The point of the curve.</param>
/// <param name="Tangent">The unit tangent.</param>
/// <param name="Normal">The unit normal.</param>
/// <param name="Binormal">The unit binormal: the tangent crossed with the normal.</param>
public readonly record struct CurveFrame(Point3D Point, Vector3D Tangent, Vector3D Normal, Vector3D Binormal);

/// <summary>
/// A frame law set up once on an edge's curve, to be evaluated at many parameters in turn (decision 89806): the frames are
/// those <see cref="GeometryOperations.Frames(EdgeCurve, ReadOnlySpan{double}, CurveFrameMode)"/> gives, to the bit, but
/// the rotation-minimizing law carries its frame along the curve once rather than at each call. Not thread-safe: one
/// caller's own. It shares the <see cref="EdgeCurve"/>'s evaluator, so two laws on one <see cref="EdgeCurve"/> (or a law
/// and the curve's own evaluations) must not run at once either: make an <see cref="EdgeCurve"/> for each thread.
/// </summary>
public sealed class CurveFrameLaw
{
    private readonly CurveAdaptorBase _adaptor;
    private readonly TrihedronLaw _law;

    internal CurveFrameLaw(CurveAdaptorBase adaptor, CurveFrameMode law)
    {
        _adaptor = adaptor;
        _law = law switch
        {
            CurveFrameMode.Frenet => new Frenet(),
            CurveFrameMode.MinimalTwist => new MinimalTwist(),
            _ => throw new KernelArgumentOutOfRangeException(nameof(law), law, "An unknown frame law."),
        };
        _law.SetCurve(adaptor);
    }

    /// <summary>The frames at <paramref name="parameters"/> of the curve.</summary>
    public ImmutableArray<CurveFrame> Frames(ReadOnlySpan<double> parameters)
    {
        var frames = ImmutableArray.CreateBuilder<CurveFrame>(parameters.Length);
        foreach (double u in parameters)
        {
            Vector3D tangent = default, normal = default, binormal = default;
            _law.D0(u, ref tangent, ref normal, ref binormal);
            frames.Add(new CurveFrame(_adaptor.EvalD0(u), tangent, normal, binormal));
        }

        return frames.MoveToImmutable();
    }
}

public static partial class GeometryOperations
{
    extension(EdgeCurve curve)
    {
        /// <summary>
        /// The frames of a law at <paramref name="parameters"/> of the edge's curve (OCCT's <c>GeomFill_Frenet</c>, or Kerf's
        /// rotation-minimizing law): the law is set up on the curve once, and evaluated at each parameter.
        /// </summary>
        /// <exception cref="ArgumentNullException">The curve is null.</exception>
        /// <exception cref="InvalidOperationException">The law can't be set up on the curve.</exception>
        public ImmutableArray<CurveFrame> Frames(ReadOnlySpan<double> parameters, CurveFrameMode law = CurveFrameMode.Frenet)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            return FramesOf(curve.Adaptor, parameters, law);
        }

        /// <summary>
        /// A frame law set up on the edge's curve once, to evaluate at many parameters in turn: the frames
        /// <see cref="Frames(EdgeCurve, ReadOnlySpan{double}, CurveFrameMode)"/> gives, without setting the law up again.
        /// </summary>
        /// <exception cref="ArgumentNullException">The curve is null.</exception>
        /// <exception cref="InvalidOperationException">The law can't be set up on the curve.</exception>
        public CurveFrameLaw FrameLaw(CurveFrameMode law = CurveFrameMode.Frenet)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            return new CurveFrameLaw(curve.Adaptor, law);
        }

        /// <summary>
        /// The largest curvature of the edge's curve between two parameters (decision 89805), as a sweep's checks take it:
        /// exact on lines, circles and ellipses, and on B-splines and Béziers (each span's peaks found as its curvature's
        /// roots); an upper bound on a parabola's and a hyperbola's (their vertex's); any other curve sampled at 4097 points,
        /// its largest doubled.
        /// </summary>
        /// <exception cref="ArgumentNullException">The curve is null.</exception>
        public double LargestCurvature(double first, double last)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            return Kerf.Construction.SweepMeasures.LargestCurvature(curve.Adaptor, Math.Min(first, last), Math.Max(first, last));
        }
    }

    extension(WireCurve curve)
    {
        /// <summary>The frames of a law at <paramref name="parameters"/> of the wire's curve, as an edge's.</summary>
        /// <exception cref="ArgumentNullException">The curve is null.</exception>
        /// <exception cref="InvalidOperationException">The law can't be set up on the curve.</exception>
        public ImmutableArray<CurveFrame> Frames(ReadOnlySpan<double> parameters, CurveFrameMode law = CurveFrameMode.Frenet)
        {
            KernelArgumentNullException.ThrowIfNull(curve);
            return FramesOf(curve.Adaptor, parameters, law);
        }
    }

    private static ImmutableArray<CurveFrame> FramesOf(CurveAdaptorBase adaptor, ReadOnlySpan<double> parameters, CurveFrameMode law) =>
        new CurveFrameLaw(adaptor, law).Frames(parameters);
}
