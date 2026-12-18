// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>Where two faces meet, as geometry (<see cref="BooleanOperations.SectionCurves"/>): the curves, each with its
/// curves on both faces, and the points where the faces only touch.</summary>
public sealed class SectionCurves
{
    internal SectionCurves(ImmutableArray<SectionPiece> curves, ImmutableArray<SectionTouch> touches)
    {
        Curves = curves;
        Touches = touches;
    }

    /// <summary>The curves where the faces meet, each inside both faces and ending on a boundary of one, or closed.</summary>
    public ImmutableArray<SectionPiece> Curves { get; }

    /// <summary>The points where the faces touch with no curve through them (a sphere resting on a plane).</summary>
    public ImmutableArray<SectionTouch> Touches { get; }
}

/// <summary>A piece of the curve where two faces meet, ending where it leaves either face (or closed): <paramref name="Curve"/>
/// over <paramref name="Range"/>, and its curves in the first face's and the second face's parameters over the same range;
/// within <paramref name="Tolerance"/> of both faces. Pieces that meet end to end are one branch of the section, which
/// Kerf.Modeling's <c>SectionCurve</c> joins into one curve.</summary>
public sealed record SectionPiece(Curve3D Curve, Interval Range, Curve2D OnFirst, Curve2D OnSecond, double Tolerance);

/// <summary>A point where two faces touch, with its parameters on the first face and on the second.</summary>
public readonly record struct SectionTouch(Point3D Point, Point2D OnFirst, Point2D OnSecond);

public static partial class BooleanOperations
{
    /// <summary>
    /// The curves and points where <paramref name="first"/> and <paramref name="second"/> meet, with each curve's curves on
    /// both faces: <see cref="Section(IReadOnlyList{Shape}, IReadOnlyList{Shape}, BooleanOptions?, IProgress{double}?, CancellationToken)"/>'s
    /// answer as geometry, without the shape it builds.
    /// </summary>
    /// <remarks>
    /// Faces bounded by their own parameter ranges (<c>Face.FromSurface</c>'s, a sketch's curve extruded) are intersected
    /// directly, analytic pairs in closed form, at a fraction of the section's cost, each curve cut exactly to both faces.
    /// Trimmed faces, faces that coincide, faces with an edge lying on the other's surface (over all or part of it), and an
    /// answer the direct way can't stand behind go the section's way. Either way
    /// the section's checks apply: a curve that stops inside both faces fails as <c>result.invalid</c>, and a tangential
    /// contact the intersector didn't trace as <c>boolean.section-contact-missed</c> (decisions 2301, 3359), each carrying
    /// what was found for <see cref="Result{T}.TryGetInvalid"/>. <see cref="BooleanOptions.FuzzyTolerance"/>,
    /// <see cref="BooleanOptions.ApproximateSection"/> and <see cref="BooleanOptions.CheckResult"/> are read as the section
    /// reads them; the curves on the faces are always made.
    /// </remarks>
    /// <exception cref="Kerf.Engine.Foundation.KernelArgumentException">A face is empty.</exception>
    public static Result<SectionCurves> SectionCurves(Face first, Face second, BooleanOptions? options = null,
                                                       CancellationToken cancellationToken = default)
    {
        if (first.IsDefault)
        {
            throw new KernelArgumentException("The face is empty.", nameof(first));
        }
        if (second.IsDefault)
        {
            throw new KernelArgumentException("The face is empty.", nameof(second));
        }
        options ??= BooleanOptions.Default;
        KernelArgumentOutOfRangeException.ThrowIfNegative(options.FuzzyTolerance, nameof(options));
        return Booleans.SectionCurvesRoute.Run(first, second, options, cancellationToken);
    }
}
