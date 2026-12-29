// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

public static partial class Surfaces
{
    /// <summary>
    /// Whether a face's surface folds back on itself or passes through itself, proved (decision 3624): over the face's
    /// parameter box, the surface is proved to have a normal everywhere and to pass through no point twice, or it is said
    /// where it folds, where it crosses itself, or where it couldn't be proved either way.
    /// </summary>
    /// <remarks>
    /// <para>A proof, not a sample. The surface is cut into its Bézier patches, each halved until the cones of its
    /// derivatives' directions prove its normal never vanishes and the patch one-to-one; then every two patches whose
    /// boxes meet are proved to share no point: by their boxes or a plane between them, halving to a depth; next to each
    /// other, by the cones of the rectangle that holds both. A fold or a crossing anywhere, however small and however near
    /// the boundary, a flat bow-tie included, keeps the face from being <see cref="SurfaceFoldOutcome.Proved"/>.</para>
    /// <para>A closed face's seam (its first and last rows of poles equal, their weights equal or in one ratio, to 1e-13 of
    /// its size) and a pole (a boundary row of poles all one point, as a sphere's) are proved across: points that are one
    /// point there count as one. A row collapsed inside the box is a pinch, not a pole.</para>
    /// <para><see cref="SurfaceFoldOutcome.Folds"/> is said only where the normal is seen to vanish inside the face and to
    /// turn back across that point; <see cref="SurfaceFoldOutcome.CrossesItself"/> only where a point common to two
    /// separate parts of the surface is found by Newton's method to 5e-14 of its size (two parts a tolerance apart don't
    /// count as meeting), at parameters shown to be two points of the face: not beside opposite sides of an open face (a
    /// seam a little open), and with the surface leaving the point between them (not a row collapsed nearly to a point).
    /// Anything else not proved is <see cref="SurfaceFoldOutcome.NotProved"/>, naming where and why: a normal that turns
    /// over without being seen to vanish, or vanishes without turning back (a crease where a derivative stalls), two parts
    /// too near to tell apart, an interior crease sharper than the cones allow, a near-closed seam or a row nearly a point
    /// (never said to cross), poles along both directions, a box wider than a period or outside the surface, or the work
    /// limit. It is never proved where it isn't.</para>
    /// <para>B-spline and Bézier surfaces, and the trimmed ones of them, are proved over the face's parameter box; a
    /// cylinder, cone, sphere and torus are converted to a B-spline exactly first; a plane is proved at once. Other kinds
    /// are not proved. A face trimmed inside its box is proved over the whole box, so a fold outside the face but within
    /// its box keeps it from being proved.</para>
    /// </remarks>
    /// <param name="face">The face.</param>
    /// <param name="cancellationToken">Stops the proof (none given, the one in force, <see cref="Cancellation.Current"/>): it throws <see cref="OperationCanceledException"/>, never a result (decision 3694).</param>
    /// <returns>The outcome (never a failure: an engine failure, a face with no surface, or one whose parameter box couldn't
    /// be read, is not proved); a fit kept past its tolerance in reading the box is its warning.</returns>
    /// <exception cref="ArgumentException">The face is empty.</exception>
    public static Result<SurfaceFoldProof> Folds(Face face, CancellationToken cancellationToken = default)
    {
        if (face.IsDefault)
        {
            throw new KernelArgumentException("The face to prove free of folds is empty.", nameof(face));
        }
        // Inside a scope of fits (decision 2797): reading the face's parameter box projects its edges' curves where they have
        // no curve on the surface, a fit that can miss its tolerance; watched, that is the result's warning, never thrown
        return InexactFits.Watched(() => FaceFolds(face, cancellationToken));
    }

    private static Result<SurfaceFoldProof> FaceFolds(Face face, CancellationToken cancellationToken)
    {
        Surface? surface = Tool.Surface(face, out Placement placement);
        if (surface is null)
        {
            return new SurfaceFoldProof(SurfaceFoldOutcome.NotProved, null, "the face has no surface");
        }
        double u0, u1, v0, v1;
        try
        {
            BrepTools.UVBounds(face, out u0, out u1, out v0, out v1);
        }
        catch (Exception caught) when (caught is not OutOfMemoryException and not OperationCanceledException && !ExpectedFailures.Is(caught))
        {
            return new SurfaceFoldProof(SurfaceFoldOutcome.NotProved, null, "the face's parameter box couldn't be read: " + caught.Message);
        }
        SurfaceFoldProof proof = Proved(surface, u0, u1, v0, v1, Cancellation.Effective(cancellationToken));
        return placement.IsIdentity || proof.At is not { } at ? proof : proof with { At = at.Transformed(placement.Transform) };
    }

    /// <summary>
    /// Whether <paramref name="surface"/>, over <paramref name="bounds"/> (its own bounds where null), folds back on itself
    /// or passes through itself, proved: as <see cref="Folds(Face, CancellationToken)"/>, for a surface not yet a face.
    /// </summary>
    /// <param name="surface">The surface.</param>
    /// <param name="bounds">The rectangle of its parameters to prove; its own bounds where null.</param>
    /// <param name="cancellationToken">Stops the proof (none given, the one in force, <see cref="Cancellation.Current"/>): it throws <see cref="OperationCanceledException"/>, never a result (decision 3694).</param>
    /// <returns>The outcome.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    public static Result<SurfaceFoldProof> Folds(Surface surface, (Interval U, Interval V)? bounds = null, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(surface);
        double u0, u1, v0, v1;
        if (bounds is { } given)
        {
            (u0, u1, v0, v1) = (given.U.Minimum, given.U.Maximum, given.V.Minimum, given.V.Maximum);
        }
        else
        {
            surface.ParameterBounds(out u0, out u1, out v0, out v1);
        }
        if (KeptProofs.TryGetValue(surface, out KeptProof? kept) && kept.IsOver(u0, u1, v0, v1))
        {
            Cancellation.ThrowIfRequested(Cancellation.Effective(cancellationToken));
            return kept.Proof;
        }
        return InexactFits.Watched<SurfaceFoldProof>(() => Proved(surface, u0, u1, v0, v1, Cancellation.Effective(cancellationToken)));
    }

    // Kerf (decision 95452): the proofs that smooth networks don't fold, asked before each is kept and again by a caller that
    // needs a sheet: each held as long as its surface is, for that object alone, frozen before it is proved so that it can't
    // change, and for the range proved, to the bit. The proof takes no tolerance. Only one that is proved is kept
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<Surface, KeptProof> KeptProofs = new();

    private sealed record KeptProof(double U0, double U1, double V0, double V1, Result<SurfaceFoldProof> Proof)
    {
        public bool IsOver(double u0, double u1, double v0, double v1) => Same(U0, u0) && Same(U1, u1) && Same(V0, v0) && Same(V1, v1);

        private static bool Same(double a, double b) => BitConverter.DoubleToInt64Bits(a) == BitConverter.DoubleToInt64Bits(b);
    }

    // Whether the surface is proved over its own bounds, the proof kept for whoever asks for it next
    internal static bool IsProvedAndKept(BSplineSurface surface)
    {
        surface.Freeze();
        var (u, v) = surface.Bounds;
        Result<SurfaceFoldProof> asked = Folds(surface, (u, v), Cancellation.Current);
        if (!asked.TryGetValue(out SurfaceFoldProof? proof) || proof.Outcome != SurfaceFoldOutcome.Proved)
        {
            return false;
        }
        KeptProofs.AddOrUpdate(surface, new KeptProof(u.Minimum, u.Maximum, v.Minimum, v.Maximum, asked));
        return true;
    }

    private static SurfaceFoldProof Proved(Surface surface, double u0, double u1, double v0, double v1, CancellationToken cancellation)
    {
        try
        {
            // Checked against the surface as given, before anything is made of it: a span wider than a period would be
            // folded back into one by a trimmed surface, and a range outside the surface quietly cut to it
            if (FaceFoldProof.Fit(surface, ref u0, ref u1, ref v0, ref v1) is { } refused)
            {
                return new SurfaceFoldProof(SurfaceFoldOutcome.NotProved, null, refused);
            }
            if (surface is TrimmedSurface trimmed)
            {
                // Within the trimmed bounds now, which lie within the basis's (or a period of it)
                surface = trimmed.BasisSurface;
            }
            BSplineSurface? spline = null;
            switch (surface)
            {
                case PlaneSurface:
                    // A plane's map is affine and one-to-one: it neither folds nor crosses itself
                    return new SurfaceFoldProof(SurfaceFoldOutcome.Proved, null, "a plane neither folds nor crosses itself");
                case BSplineSurface b:
                    spline = b;
                    break;
                case BezierSurface:
                    spline = GeomConvert.SurfaceToBSplineSurface(surface);
                    break;
                case CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface:
                    // Exactly, over the box (at most a period each way, checked above): the converted surface's own
                    // parameters then cover just the box
                    spline = GeomConvert.SurfaceToBSplineSurface(new TrimmedSurface(surface, u0, u1, v0, v1));
                    spline.ParameterBounds(out u0, out u1, out v0, out v1);
                    break;
            }
            if (spline is null)
            {
                return new SurfaceFoldProof(SurfaceFoldOutcome.NotProved, null, $"a {surface.GetType().Name} isn't a kind the proof handles");
            }
            var found = FaceFoldProof.Prove(spline, u0, u1, v0, v1, cancellation);
            var outcome = found.Outcome switch
            {
                FaceFoldProof.Outcome.Proved => SurfaceFoldOutcome.Proved,
                FaceFoldProof.Outcome.Folds => SurfaceFoldOutcome.Folds,
                FaceFoldProof.Outcome.CrossesItself => SurfaceFoldOutcome.CrossesItself,
                _ => SurfaceFoldOutcome.NotProved,
            };
            return new SurfaceFoldProof(outcome, found.At, found.Reason);
        }
        catch (Exception caught) when (caught is not OutOfMemoryException and not OperationCanceledException)
        {
            return new SurfaceFoldProof(SurfaceFoldOutcome.NotProved, null, "the proof couldn't be carried out: " + caught.Message);
        }
    }
}

/// <summary>What <see cref="Surfaces.Folds(Face, CancellationToken)"/> found of a surface.</summary>
public enum SurfaceFoldOutcome
{
    /// <summary>Proved: its normal never vanishes, and it passes through no point twice.</summary>
    Proved,

    /// <summary>It folds or pinches: its normal is seen to vanish at <see cref="SurfaceFoldProof.At"/>, turning back across it.</summary>
    Folds,

    /// <summary>It passes through itself: <see cref="SurfaceFoldProof.At"/> is a point found on two separate parts of it.</summary>
    CrossesItself,

    /// <summary>Neither proved nor shown wrong: <see cref="SurfaceFoldProof.Reason"/> says why, near <see cref="SurfaceFoldProof.At"/>.</summary>
    NotProved,
}

/// <summary>The outcome of <see cref="Surfaces.Folds(Face, CancellationToken)"/>.</summary>
/// <param name="Outcome">Proved, or what it does, or not proved.</param>
/// <param name="At">Where (in the face's placement), for any outcome but Proved; null where the proof had no place to name.</param>
/// <param name="Reason">Why, in words.</param>
public sealed record SurfaceFoldProof(SurfaceFoldOutcome Outcome, Point3D? At, string Reason);
