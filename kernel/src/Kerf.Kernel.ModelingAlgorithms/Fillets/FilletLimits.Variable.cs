// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Fillets.Api;
using Kerf.Topology;

namespace Kerf.Fillets;

// Radius laws (lane VRF): what each spec's law is on the chain it runs along, settled before the fillet is built. A spec that
// varies comes out with a spline law (RadiusLawKind.Spline), or with a plain radius where its law is one radius all along,
// which is then the same fillet as a radius given
internal static partial class FilletLimits
{
    /// <summary>What <see cref="ResolveLaws"/> found.</summary>
    /// <param name="Specs">The specs to build: the array given where none has a law.</param>
    /// <param name="Warnings">What to say of the result.</param>
    /// <param name="Refused">Why nothing can be built, or null.</param>
    public readonly record struct Resolved(EdgeFillet[] Specs, ImmutableArray<Diagnostic> Warnings, Diagnostic? Refused);

    /// <summary>
    /// The specs with their laws settled on the chains they run along: one law a chain, the first given on it (its other
    /// edges must have the same, or none of their own); one that closes on a closed chain.
    /// </summary>
    public static Resolved ResolveLaws(Shape solid, EdgeFillet[] specs, Func<EdgeFillet[], MakeFillet> contours)
    {
        if (!specs.Any(static s => s.Law is not null))
        {
            return new Resolved(specs, [], null);
        }
        MakeFillet fillet = contours([.. specs.Select(static s => new EdgeFillet(s.Edge, s.Largest))]);
        EdgeFillet[] settled = [.. specs];
        foreach (IGrouping<int, int> chain in Enumerable.Range(0, specs.Length).GroupBy(i => fillet.Contour(specs[i].Edge)))
        {
            if (chain.Key == 0)
            {
                continue; // smooth, or in no contour: the pipeline's own answer
            }
            int[] own = [.. chain];
            int first = Array.Find(own, i => specs[i].Law is not null);
            if (specs[first].Law is not { } law)
            {
                continue;
            }
            EdgeFillet? unlike = own.Where(i => !law.Equals(specs[i].Law)).Select(i => (EdgeFillet?)specs[i]).FirstOrDefault();
            if (unlike is { } other)
            {
                return new Resolved(specs, [], Diagnostic.Error(FilletDiagnostics.ConflictingRadii,
                    $"The fillet on {Edges([specs[first].Edge])} has the radius {law}, which runs along the whole chain of tangent edges it belongs to, and {Edges([other.Edge])}, on the same chain, is given {(other.Law is { } theirs ? $"the radius {theirs}" : $"a radius of {RadiusLaw.Text(other.Radius)}")}. Give the chain one law, or its edges constant radii.")
                    .WithShapes([(Shape)specs[first].Edge, (Shape)other.Edge]));
            }
            if (law.IsConstant)
            {
                foreach (int i in own)
                {
                    settled[i] = new EdgeFillet(specs[i].Edge, law.Radii[0]);
                }
                continue;
            }
            if (fillet.ClosedAndTangent(chain.Key) && Math.Abs(law.Ends.Start - law.Ends.End) > Tolerance)
            {
                return new Resolved(specs, [], Diagnostic.Error(FilletDiagnostics.LawNotClosed,
                    $"The fillet on {Edges([specs[first].Edge])} runs round a closed chain of tangent edges, where the radius {law} starts at {RadiusLaw.Text(law.Ends.Start)} and comes back to the same point at {RadiusLaw.Text(law.Ends.End)}. Give a law that ends at the radius it starts at.")
                    .WithShapes(own.Select(i => (Shape)specs[i].Edge)));
            }
        }
        return new Resolved(settled, [], null);
    }
}
