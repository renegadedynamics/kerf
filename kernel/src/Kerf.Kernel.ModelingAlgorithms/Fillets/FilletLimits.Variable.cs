// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Construction.Laws;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// Radius laws (lane VRF): what each spec's law is on the chain it runs along, settled before the fillet is built. A spec that
// varies comes out with a spline law (RadiusLawKind.Spline), or with a plain radius where its law is one radius all along,
// which is then the same fillet as a radius given
internal static partial class FilletLimits
{
    /// <summary>A shape with its placements taken into its geometry; null where that can't be done (decision 81110).</summary>
    internal static Shape? WithoutPlacements(Shape shape)
    {
        var remover = new Kerf.Engine.Healing.Upgrade.RemoveLocations();
        remover.SetRemoveLevel(ShapeKind.Compound);
        return remover.Remove(shape) ? remover.GetResult() : null;
    }

    // The share of the room a tapering radius takes where the radius asked doesn't fit
    private const double TaperShare = 0.9;

    /// <summary>What <see cref="ResolveLaws"/> found.</summary>
    /// <param name="Specs">The specs to build: the array given where none has a law.</param>
    /// <param name="Warnings">What to say of the result.</param>
    /// <param name="Refused">Why nothing can be built, or null.</param>
    /// <param name="Chains">The chains whose radius varies, as they are to be built.</param>
    public readonly record struct Resolved(EdgeFillet[] Specs, ImmutableArray<Diagnostic> Warnings, Diagnostic? Refused, IReadOnlyList<LawChain> Chains);

    /// <summary>One chain of tangent edges with a radius that varies along it.</summary>
    /// <param name="Contour">Its contour in ChFi3d.</param>
    /// <param name="Own">The specs on it.</param>
    /// <param name="Given">The edge whose direction the law runs in: the first given on the chain.</param>
    /// <param name="Asked">The law asked for.</param>
    /// <param name="Edges">The chain's edges.</param>
    /// <param name="Chain">The chain as the ball rolls along it; null where it can't be read.</param>
    /// <param name="Backwards">Whether the law runs against the chain's stations.</param>
    /// <param name="Start">The station of the law's position 0.</param>
    public sealed record LawChain(int Contour, int[] Own, Edge Given, RadiusLaw Asked, ImmutableArray<Edge> Edges, RollingChain? Chain, bool Backwards, double Start)
    {
        /// <summary>The law as it is built: a spline.</summary>
        public RadiusLaw Law { get; init; } = Asked;

        /// <summary>How far a round sized by its width is from it at most, measured; null for the others.</summary>
        public double? WidthOff { get; init; }

        /// <summary>The chain's station at a position of the law.</summary>
        public double Station(double position) => Chain!.Wrapped(Start + (Backwards ? -1 : 1) * position * Chain.Length);

        /// <summary>The law's position at a station of the chain.</summary>
        public double Position(double station)
        {
            double along = (Backwards ? -1 : 1) * (station - Start) / Chain!.Length;
            return Math.Clamp(Chain.IsClosed ? along - Math.Floor(along) : along, 0, 1);
        }

        /// <summary>A law read over the chain's stations, as the fillet's builder reads it.</summary>
        public SpineLaw Over(RadiusLaw law)
        {
            double length = Chain!.Length;
            return new SpineLaw(law.Function(), 0, 1, Start, Start + (Backwards ? -length : length), Chain.IsClosed, -length, 2 * length);
        }
    }

    /// <summary>
    /// The specs with their laws settled on the chains they run along: one law a chain, in the direction of the first edge given on
    /// it (its other edges must have the same law); one that closes on a closed chain; a width's radii found from the faces; a
    /// radius that tapers, tapered where it doesn't fit; and any other refused where it doesn't fit, with how much of it does, and where.
    /// </summary>
    // builds: Whether the specs given build, asked of a law scaled to fit before it is said to (review 3's M1; decision 81118); null
    // where nothing is to be asked, as while such a law is itself being built.
    public static Resolved ResolveLaws(Shape solid, EdgeFillet[] specs, FilletOptions options, Func<EdgeFillet[], MakeFillet> contours,
                                       Func<EdgeFillet[], Diagnostic?>? builds = null)
    {
        if (!specs.Any(static s => s.Law is not null))
        {
            return new Resolved(specs, [], null, []);
        }
        MakeFillet fillet = contours([.. specs.Select(static s => new EdgeFillet(s.Edge, s.Largest))]);
        var neighbours = new Neighbours(solid);
        EdgeFillet[] settled = [.. specs];
        var chains = new List<LawChain>();
        foreach (IGrouping<int, int> group in Enumerable.Range(0, specs.Length).GroupBy(i => fillet.Contour(specs[i].Edge)))
        {
            if (group.Key == 0)
            {
                continue; // smooth, or in no contour: the pipeline's own answer
            }
            int[] own = [.. group];
            if (Array.FindIndex(own, i => specs[i].Law is not null) is < 0)
            {
                continue;
            }
            int first = own.First(i => specs[i].Law is not null);
            RadiusLaw law = specs[first].Law!;
            if (own.Any(i => !law.Equals(specs[i].Law)))
            {
                EdgeFillet other = specs[own.First(i => !law.Equals(specs[i].Law))];
                return Refusal(Diagnostic.Error(FilletDiagnostics.ConflictingRadii,
                    $"The fillet on {Edges([specs[first].Edge])} has the radius law {law}, which runs along the whole chain of tangent edges it belongs to, and {Edges([other.Edge])}, on the same chain, is given {(other.Law is { } theirs ? $"the law {theirs}" : $"a radius of {RadiusLaw.Text(other.Radius)}")}. Give the chain one law, or each of its edges a constant radius.")
                    .WithShapes([(Shape)specs[first].Edge, (Shape)other.Edge]));
            }
            if (law.IsConstant)
            {
                Plain(own, law.Radii[0]);
                continue;
            }
            if (law.Kind == RadiusLawKind.Spline && fillet.ClosedAndTangent(group.Key) && Math.Abs(law.Ends.Start - law.Ends.End) > Tolerance)
            {
                // The two radii in as many figures as tell them apart
                (string from, string back) = (RadiusLaw.Text(law.Ends.Start), RadiusLaw.Text(law.Ends.End));
                if (from == back)
                {
                    (from, back) = (law.Ends.Start.ToString("R", System.Globalization.CultureInfo.InvariantCulture), law.Ends.End.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
                }
                return Refusal(Diagnostic.Error(FilletDiagnostics.LawNotClosed,
                    $"The fillet on {Edges([specs[first].Edge])} runs round a closed chain of tangent edges, where its radius starts at {from} and comes back to the same point at {back} (the law {law}). Give a law that ends at the radius it starts at.")
                    .WithShapes(own.Select(i => (Shape)specs[i].Edge)));
            }
            var spine = fillet.InternalBuilder().Value(group.Key)!;
            (bool backwards, double start) = fillet.InternalBuilder().Lay(group.Key, specs[first].Edge);
            RollingChain? rolling = RollingChain.Read(neighbours, spine);
            start = !double.IsNaN(start) ? start : backwards ? spine.LastParameter(spine.EdgeCount) : 0;
            var chain = new LawChain(group.Key, own, specs[first].Edge, law, [.. Enumerable.Range(1, spine.EdgeCount).Select(i => spine.Edges(i))], rolling, backwards, start);
            if (rolling is null && law.Kind != RadiusLawKind.Spline)
            {
                return Refusal(Diagnostic.Error(FilletDiagnostics.Failed,
                    $"The fillet on {Edges([specs[first].Edge])} couldn't be built: the radius law {law} is worked out from the two faces beside each edge of its chain of tangent edges, and an edge of the chain doesn't lie between two.")
                    .WithShapes(own.Select(i => (Shape)specs[i].Edge)));
            }
            if (law.Kind == RadiusLawKind.ChordWidth)
            {
                if (OfWidth(chain, law.Size) is not { } sized)
                {
                    return Refusal(Diagnostic.Error(FilletDiagnostics.TooLarge,
                        $"The fillet {RadiusLaw.Text(law.Size)} wide on {Edges([specs[first].Edge])} couldn't be sized: somewhere along its chain of tangent edges no ball touches both faces that far apart.")
                        .WithShapes(own.Select(i => (Shape)specs[i].Edge)));
                }
                if (sized.Law.IsConstant)
                {
                    Plain(own, sized.Law.Radii[0]);
                    continue;
                }
                chain = sized;
            }
            chains.Add(chain);
        }

        // The room along each chain, those that taper last: they take what the others leave
        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        IReadOnlyList<FilletBend> bends = options.CheckResult || chains.Any(static c => c.Law.Kind == RadiusLawKind.TaperToFit) ? FilletBends(solid, fillet) : [];
        for (int c = 0; c < chains.Count; c++)
        {
            LawChain chain = chains[c];
            if (chain.Law.Kind == RadiusLawKind.Spline && chain.Chain is not null && options.CheckResult && Misfit(chain) is { } misfit)
            {
                return Refusal(misfit);
            }
        }
        // Those that fit beside one another as they are first, and then the rest, each for itself beside the same others, so that the
        // order they are given in doesn't matter
        foreach (LawChain chain in chains.Where(static c => c.Law.Kind == RadiusLawKind.TaperToFit).ToArray())
        {
            double radius = chain.Law.Size;
            if (Tightest(Room(chain, radius, chain.Chain!.Length / 8), _ => radius).Share >= 1 - 1e-9)
            {
                Plain(chain.Own, radius);
                chains.Remove(chain);
            }
        }
        var tapers = new List<(LawChain From, LawChain To)>();
        foreach (LawChain chain in chains.Where(static c => c.Law.Kind == RadiusLawKind.TaperToFit))
        {
            double radius = chain.Law.Size;
            RollingRoom room = Room(chain, radius, chain.Chain!.Length / 8);
            RollingRoom.Tightest tightest = Tightest(room, _ => radius);
            if (tightest.Share >= 1 - 1e-9)
            {
                tapers.Add((chain, chain with { Law = RadiusLaw.Linear(radius, radius) }));
            }
            else if (room.Ends(_ => radius).Share < 1 || Tapered(chain, room) is not { } tapered)
            {
                return Refusal(TooLargeAlong(chain, tightest, 0));
            }
            else
            {
                tapers.Add((chain, tapered));
                warnings.Add(TaperWarning(tapered));
            }
        }
        foreach ((LawChain from, LawChain to) in tapers)
        {
            if (to.Law.IsConstant)
            {
                Plain(to.Own, to.Law.Radii[0]); // one radius all along
                chains.Remove(from);
            }
            else
            {
                chains[chains.IndexOf(from)] = to;
            }
        }
        foreach (LawChain chain in chains)
        {
            foreach (int i in chain.Own)
            {
                settled[i] = EdgeFillet.Along(specs[i].Edge, chain.Law);
            }
            // The first given is the one whose direction it runs in, and is the one that sets it
        }
        return new Resolved(settled, warnings.ToImmutable(), null, chains);

        Resolved Refusal(Diagnostic refused) => new(specs, [], refused, []);

        void Plain(int[] own, double radius)
        {
            foreach (int i in own)
            {
                settled[i] = new EdgeFillet(specs[i].Edge, radius);
            }
        }

        static RollingRoom.Tightest Tightest(RollingRoom room, Func<double, double> radius)
        {
            RollingRoom.Tightest within = room.Worst(radius, rollsOver: true), ends = room.Ends(radius);
            return ends.Share < within.Share ? ends : within;
        }

        RollingRoom Room(LawChain chain, double largest, double fine)
        {
            var others = new List<RollingRoom.Other>();
            for (int ic = 1; ic <= fillet.ContourCount; ic++)
            {
                LawChain? theirs = chains.Find(o => o.Contour == ic);
                int spec = Array.FindIndex(specs, s => fillet.Contour(s.Edge) == ic);
                for (int j = 1; j <= fillet.NbEdges(ic); j++)
                {
                    Edge edge = fillet.Edge(ic, j);
                    if (ic == chain.Contour || (theirs?.Law.Kind == RadiusLawKind.TaperToFit && chain.Law.Kind == RadiusLawKind.TaperToFit))
                    {
                        others.Add(new RollingRoom.Other(edge, null));
                    }
                    else if (theirs is { Chain: { } rolling, Law.Kind: RadiusLawKind.Spline })
                    {
                        RollingChain.Link link = rolling.Links[j - 1];
                        SpineLaw law = theirs.Over(theirs.Law);
                        others.Add(new RollingRoom.Other(edge, t => law.Value(StationOf(link, t))));
                    }
                    else if (theirs is null && spec >= 0)
                    {
                        // A constant radius: the edge's own where it is given one, or else its chain's largest
                        double radius = Array.FindIndex(settled, s => s.Edge.IsSame(edge)) is >= 0 and int own ? settled[own].Radius
                            : settled.Where(s => fillet.Contour(s.Edge) == ic).Max(static s => s.Radius);
                        others.Add(new RollingRoom.Other(edge, _ => radius));
                    }
                }
            }
            IEnumerable<(Edge, double)> closing = bends.Where(b => b.Contour == chain.Contour && b.MayReach(largest)).Select(static b => (b.Edge, b.Said));
            return new RollingRoom(neighbours, chain.Chain!, largest, fine, others, closing);
        }

        Diagnostic? Misfit(LawChain chain)
        {
            SpineLaw law = chain.Over(chain.Law);
            double[] breaks = chain.Law.Breaks();
            double fine = chain.Chain!.Length * breaks.Zip(breaks.Skip(1), static (a, b) => b - a).Min();
            RollingRoom.Tightest tightest = Tightest(Room(chain, chain.Law.Size, fine), law.Value);
            double length = chain.Chain.Length;
            if (!chain.Chain.IsClosed && (tightest.Station <= 1e-6 * length || tightest.Station >= (1 - 1e-6) * length))
            {
                // At an open chain's end the round is cut off, and may use the room up
                return tightest.Radius - tightest.Room > Tolerance ? TooLargeAlong(chain, tightest, Built(chain, tightest, tightest.Share)) : null;
            }
            // In the middle of a chain a round that comes just to the room touches the face's end at a point, the face left in
            // two parts that meet there: not a solid's face, and what ChFi3d made of it wasn't valid (review 2: at the limit said,
            // and a hair either side, the answer was that the result wasn't valid). The law has to clear the room by the
            // tolerance, and the share said to fit clears it by twice that, so that the law scaled as said is built
            return tightest.Radius > tightest.Room - Tolerance
                ? TooLargeAlong(chain, tightest, Built(chain, tightest, Math.Max((tightest.Room - 2 * Tolerance) / tightest.Radius, 0)), tightest.Radius <= tightest.Room + Tolerance)
                : null;
        }

        // The share of a law that is said to fit, which is one that builds (review 3's M1; decision 81118): the share the room gives
        // where the law scaled by it builds, and where it doesn't, the largest that does of those that clear the room by the fit's
        // tolerance and by 4, 16, 64 and 512 times it; nothing where none does. The room is exact, but the round's edge on a face is a
        // fitted curve, within the fit's tolerance of the contact it stands for: beside a straight wall that the contact runs
        // along both are straight and the share the room gives builds, and beside a round one, which the contact touches at a
        // point, the fitted edge crossed the wall's (38 of the review's 38, each refused as crossing itself)
        double Built(LawChain chain, RollingRoom.Tightest tightest, double share)
        {
            if (builds is null || !(share > 0))
            {
                return share;
            }
            double clear = Math.Max(options.Tolerances.Approximation3D, 2 * Tolerance);
            foreach (double margin in (ReadOnlySpan<double>)[0, clear, 4 * clear, 16 * clear, 64 * clear, 512 * clear])
            {
                double less = margin == 0 ? share : Math.Min(share, (tightest.Room - margin) / tightest.Radius);
                if (!(less > 0))
                {
                    break;
                }
                RadiusLaw scaled = chain.Asked.Scaled(less);
                if (builds([.. specs.Select((s, i) => Array.IndexOf(chain.Own, i) >= 0 ? EdgeFillet.Along(s.Edge, scaled) : s)]) is not { } failure)
                {
                    return less;
                }
                // A little less room cures only what a touch causes: the round's edges meeting the wall's, or a result not
                // valid or off its round there. A law that isn't built for another reason (a tent round a loop, refused as a
                // radius changing at a corner) isn't built smaller either, and is tried once, not six times
                if (failure.Code != FilletDiagnostics.SelfIntersecting && failure.Code != FilletDiagnostics.TooLarge
                    && failure.Code != FilletDiagnostics.OffRound && failure.Code != DiagnosticCode.InvalidResult)
                {
                    break;
                }
            }
            return 0;
        }
    }

    // The station of a parameter of a link's curve
    private static double StationOf(RollingChain.Link link, double t)
    {
        double a = link.Curve.FirstParameter(), b = link.Curve.LastParameter();
        double share = link.Curve.GetType() is CurveKind.Line or CurveKind.Circle ? (t - a) / (b - a) : AbscissaPoint.Length(link.Curve, a, t) / link.Length;
        return link.First + link.Length * (link.Forward ? share : 1 - share);
    }

    // The greatest radius a law reaches: read 32 times on each of its spans, and closed in on about the greatest read
    private static double Greatest(RadiusLaw law)
    {
        double[] breaks = law.Breaks();
        double best = 0, at = 0, step = 0;
        for (int i = 0; i + 1 < breaks.Length; i++)
        {
            for (int k = 0; k <= 32; k++)
            {
                double t = breaks[i] + (breaks[i + 1] - breaks[i]) * k / 32;
                if (law.Value(t) is var r && r > best)
                {
                    (best, at, step) = (r, t, (breaks[i + 1] - breaks[i]) / 32);
                }
            }
        }
        double lo = Math.Max(at - step, 0), hi = Math.Min(at + step, 1), g = (Math.Sqrt(5) - 1) / 2;
        for (int k = 0; k < 60 && hi - lo > 1e-15; k++)
        {
            double c = hi - g * (hi - lo), d = lo + g * (hi - lo);
            if (law.Value(c) > law.Value(d))
            {
                hi = d;
            }
            else
            {
                lo = c;
            }
        }
        return Math.Max(best, law.Value((lo + hi) / 2));
    }

    // The refusal of a law that doesn't fit: where it doesn't, and the share of it that does
    private static Diagnostic TooLargeAlong(LawChain chain, RollingRoom.Tightest tightest, double share, bool touches = false)
    {
        static string T(double v) => v.ToString("G6", CultureInfo.CurrentCulture);
        RollingChain.Frame(chain.Chain!.At(tightest.Station), chain.Chain.Wrapped(tightest.Station), out Point3D at, out _, out _);
        double position = chain.Position(tightest.Station);
        // Rounded down, so that what is said to fit does
        double size = Math.Floor(share * chain.Asked.Size * 1e9) / 1e9;
        // The law's greatest radius is its size only where it reaches its largest control radius: a quadratic 2, 30, 2 goes to 16
        double greatest = chain.Asked.Kind == RadiusLawKind.Spline ? Math.Floor(share * Greatest(chain.Asked) * 1e9) / 1e9 : size;
        string what = chain.Asked.Kind == RadiusLawKind.ChordWidth ? $"The fillet {RadiusLaw.Text(chain.Asked.Size)} wide" : $"The fillet with the radius law {chain.Asked}";
        string fits = share > 0
            ? chain.Asked.Kind == RadiusLawKind.ChordWidth ? $" Scaled as a whole, a width of {size.ToString("G12", CultureInfo.CurrentCulture)} fits."
              : Scaled()
            : chain.Asked.Kind == RadiusLawKind.TaperToFit ? " No tapering makes room there." : "";
        string Scaled()
        {
            string scaled = $" The law scaled by {share.ToString("G6", CultureInfo.CurrentCulture)} fits, its greatest radius then {greatest.ToString("G12", CultureInfo.CurrentCulture)}";
            return greatest < size - 1e-9 ? scaled + $" (and its size, the largest of its control radii, {size.ToString("G12", CultureInfo.CurrentCulture)})." : scaled + ".";
        }
        if (touches)
        {
            fits = " A round that comes just to the end of a face part way along its chain would leave the face in two parts meeting at a point: it has to clear it." + fits;
        }
        Diagnostic refused = Diagnostic.Error(FilletDiagnostics.TooLarge,
                $"{what} is too large for {Edges([chain.Given])}: at position {T(position)} along its chain, {LocalFrame.Said(at, T)}, its radius is {T(tightest.Radius)}, and the most that fits there is {T(tightest.Room)}, where its contact comes to the end of a face beside the edge at {LocalFrame.Said(tightest.At, T)}.{fits}")
            .WithShapes([(Shape)chain.Given])
            .WithValue("position", position).WithValue("radius", tightest.Radius).WithValue("room", tightest.Room);
        // The limit is the greatest radius the law scaled to fit really reaches (before review 2 the largest of its control
        // radii, which a law of degree 2 or more needn't come near), and the scale is carried beside it
        return share > 0 ? refused.WithValue(DiagnosticValue.Limit, greatest).WithValue("scale", share) : refused;
    }

    // The radius asked, tapered where it doesn't fit (SolidCore's law): a clamped cubic on even spans, each control radius the one
    // asked or nine tenths of the room at its place, whichever is less. Where that law still passes the room somewhere, as beside a
    // feature narrower than a span, each control radius takes the least room anywhere it has a share in, so the law keeps within
    // nine tenths of the room throughout (a spline is nowhere above the greatest control radius that has a share there). Null where
    // there is no room at all somewhere
    private static LawChain? Tapered(LawChain chain, RollingRoom room)
    {
        double asked = chain.Law.Size, length = chain.Chain!.Length;
        foreach (int spans in (ReadOnlySpan<int>)[8, Math.Clamp((int)Math.Ceiling(length / (2 * asked)), 8, 256)])
        {
            bool sure = spans != 8;
            foreach (bool least in (ReadOnlySpan<bool>)[false, true])
            {
                if (sure && !least)
                {
                    continue;
                }
                if (Law(spans, least) is not { } law)
                {
                    return null;
                }
                SpineLaw radius = chain.Over(law);
                if (room.Worst(radius.Value).Share > 1 + 1e-9 && room.Ends(radius.Value).Share >= 1)
                {
                    return chain with { Law = law };
                }
            }
        }
        return null;

        RadiusLaw? Law(int spans, bool least)
        {
            double[] knots = [0, 0, 0, .. Enumerable.Range(0, spans + 1).Select(i => (double)i / spans), 1, 1, 1];
            double[] radii = new double[spans + 3];
            for (int j = 0; j < radii.Length; j++)
            {
                double place = (knots[j + 1] + knots[j + 2] + knots[j + 3]) / 3;
                double there;
                if (least)
                {
                    double a = chain.Station(0) + (chain.Backwards ? -1 : 1) * knots[j] * length, b = chain.Station(0) + (chain.Backwards ? -1 : 1) * knots[j + 4] * length;
                    there = room.Least(Math.Min(a, b), Math.Max(a, b)).Room;
                }
                else
                {
                    there = room.At(chain.Station(place)).Room;
                }
                radii[j] = Math.Min(asked, TaperShare * there);
                if (!(radii[j] > 1e-3 * asked))
                {
                    return null;
                }
            }
            if (chain.Chain.IsClosed)
            {
                // Level where it closes, so the round has no corner there
                double meet = Math.Min(Math.Min(radii[0], radii[1]), Math.Min(radii[^1], radii[^2]));
                radii[0] = radii[1] = radii[^1] = radii[^2] = meet;
            }
            return RadiusLaw.Spline(3, knots, radii);
        }
    }

    private static Diagnostic TaperWarning(LawChain chain)
    {
        static string T(double v) => v.ToString("G6", CultureInfo.CurrentCulture);
        double asked = chain.Asked.Size, smallest = asked, where = 0;
        var parts = new List<(double From, double To)>();
        const int count = 2048;
        for (int i = 0; i <= count; i++)
        {
            double u = (double)i / count, r = chain.Law.RadiusAt(u)!.Value;
            if (r < smallest)
            {
                (smallest, where) = (r, u);
            }
            if (r < asked * (1 - 1e-6))
            {
                if (parts.Count > 0 && parts[^1].To >= u - 1.5 / count)
                {
                    parts[^1] = (parts[^1].From, u);
                }
                else
                {
                    parts.Add((u, u));
                }
            }
        }
        RollingChain.Frame(chain.Chain!.At(chain.Station(where)), chain.Station(where), out Point3D at, out _, out _);
        string ranges = string.Join(", ", parts.Take(4).Select(p => $"from {p.From:0.###} to {p.To:0.###}")) + (parts.Count > 4 ? $" and {parts.Count - 4} more" : "");
        return Diagnostic.Warning(FilletDiagnostics.TaperedToFit,
                $"The fillet's radius of {T(asked)} doesn't fit all along the chain of tangent edges of {Edges([chain.Given])}: it is made smaller at positions {ranges} along the chain (0 to 1 by length), down to {T(smallest)} at {LocalFrame.Said(at, T)}.")
            .WithShapes([(Shape)chain.Given])
            .WithValue("smallest-radius", smallest).WithValue("position", where);
    }

    // The law that keeps the round one width across: at each station the ball whose contacts are that far apart. One radius where it is
    // the same all along; otherwise a cubic through the radii of even stations on each edge, as many as bring the width to within a
    // millionth of the one asked between them
    private static LawChain? OfWidth(LawChain chain, double width)
    {
        RollingChain rolling = chain.Chain!;
        var pieces = new List<(double From, double To, double[] Radii)>();
        double off = 0, low = double.PositiveInfinity, high = 0;
        foreach (RollingChain.Link link in rolling.Links)
        {
            double[]? radii = null;
            for (int spans = 4; spans <= 512; spans *= 2)
            {
                Cancellation.ThrowIfRequested();
                double[] through = new double[spans + 1];
                RollingChain.Ball? near = null;
                for (int i = 0; i <= spans; i++)
                {
                    if (RadiusOfWidth(link, link.First + link.Length * i / spans, width, ref near) is not { } r)
                    {
                        return null;
                    }
                    through[i] = r;
                    (low, high) = (Math.Min(low, r), Math.Max(high, r));
                }
                radii = Interpolated(through);
                RadiusLaw piece = RadiusLaw.Spline(3, NotAKnot(spans), radii.Select(static r => Math.Max(r, 0)));
                double worst = 0;
                near = null;
                for (int i = 0; i < 4 * spans; i++)
                {
                    double u = (i + 0.5) / (4 * spans);
                    if (RollingChain.Solve(link, link.First + link.Length * u, piece.Value(u), 0, near) is not { } ball)
                    {
                        return null;
                    }
                    near = ball;
                    worst = Math.Max(worst, Math.Abs(ball.One.DistanceTo(ball.Two) - width));
                }
                if (worst <= 1e-7 * width || spans == 512)
                {
                    off = Math.Max(off, worst);
                    if (worst > 1e-4 * width)
                    {
                        return null;
                    }
                    break;
                }
            }
            pieces.Add((link.First, link.Last, radii!));
        }
        if (high - low <= 1e-9 * high)
        {
            return chain with { Law = RadiusLaw.Linear((low + high) / 2, (low + high) / 2), WidthOff = off };
        }
        // The pieces one after another, a knot three times where two edges meet
        var knots = new List<double> { 0, 0, 0, 0 };
        var all = new List<double>();
        foreach ((double from, double to, double[] radii) in pieces)
        {
            double a = from / rolling.Length, b = to / rolling.Length;
            double[] own = NotAKnot(radii.Length - 1);
            knots.AddRange(own.Skip(4).Take(own.Length - 8).Select(u => a + (b - a) * u));
            bool last = to == rolling.Length;
            knots.AddRange(last ? [1, 1, 1, 1] : [b, b, b]);
            if (all.Count > 0)
            {
                // The radius where the edges meet, the same from both sides but for rounding
                all[^1] = (all[^1] + radii[0]) / 2;
                all.AddRange(radii.Skip(1));
            }
            else
            {
                all.AddRange(radii);
            }
        }
        if (rolling.IsClosed)
        {
            all[0] = all[^1] = (all[0] + all[^1]) / 2;
        }
        // In the stations' own direction from station 0: turned to run as the law asked does, so that laying it gives it back
        RadiusLaw law = RadiusLaw.Spline(3, knots, all);
        return chain with { Law = chain.Backwards ? law.Reversed() : law, Start = chain.Backwards ? rolling.Length : 0, WidthOff = off };
    }

    // The knots of a cubic through n + 1 even places: none at the second and the last but one, so that it is as smooth there as
    // the places allow
    private static double[] NotAKnot(int n) => [0, 0, 0, 0, .. Enumerable.Range(2, n - 3).Select(i => (double)i / n), 1, 1, 1, 1];

    // The control radii of that cubic: the values solved for by elimination
    private static double[] Interpolated(double[] values)
    {
        int n = values.Length;
        double[] knots = NotAKnot(n - 1);
        var m = new double[n, n];
        double[] f = [.. values];
        Span<double> basis = stackalloc double[4];
        for (int i = 0; i < n; i++)
        {
            double t = (double)i / (n - 1);
            int span = 3;
            while (span < n - 1 && t >= knots[span + 1])
            {
                span++;
            }
            basis.Clear();
            basis[0] = 1;
            for (int p = 1; p <= 3; p++)
            {
                double saved = 0;
                for (int k = 0; k < p; k++)
                {
                    double right = knots[span + k + 1], left = knots[span + 1 - p + k];
                    double share = basis[k] / (right - left);
                    basis[k] = saved + (right - t) * share;
                    saved = (t - left) * share;
                }
                basis[p] = saved;
            }
            for (int k = 0; k <= 3; k++)
            {
                m[i, span - 3 + k] = basis[k];
            }
        }
        // Banded and totally positive: no pivoting is needed
        for (int k = 0; k < n; k++)
        {
            for (int i = k + 1; i < Math.Min(n, k + 5); i++)
            {
                double share = m[i, k] / m[k, k];
                if (share != 0)
                {
                    for (int j = k; j < Math.Min(n, k + 6); j++)
                    {
                        m[i, j] -= share * m[k, j];
                    }
                    f[i] -= share * f[k];
                }
            }
        }
        for (int k = n - 1; k >= 0; k--)
        {
            for (int j = k + 1; j < Math.Min(n, k + 6); j++)
            {
                f[k] -= m[k, j] * f[j];
            }
            f[k] /= m[k, k];
        }
        return f;
    }

    // The radius of the ball at a station whose contacts are a width apart: by the secant method on the width over the radius
    private static double? RadiusOfWidth(RollingChain.Link link, double station, double width, ref RollingChain.Ball? near)
    {
        double turn = RollingChain.Turn(link, station, out _, out _);
        if (!(turn > 1e-6))
        {
            return null; // the faces meet smoothly: no ball is that wide there
        }
        double r = near is { } n ? new Vector3D(n.Center, n.One).Magnitude : width / (2 * Math.Sin(turn / 2));
        for (int i = 0; i < 60; i++)
        {
            if (RollingChain.Solve(link, station, r, 0, near) is not { } ball)
            {
                return null;
            }
            near = ball;
            double wide = ball.One.DistanceTo(ball.Two);
            if (!(wide > 0))
            {
                return null;
            }
            double next = r * width / wide;
            // As near as the coordinates there say: the width is the distance of two points, each rounded to its size. (Before
            // review 2 only 1e-14 of the radius would do, or 1e-12 after 40 steps: a box built 3e4 away, whose points are rounded
            // to 4e-12, never came to it, and the width was refused as one that couldn't be sized.)
            Point3D c = ball.Center;
            double rounding = 64 * 2.220446049250313e-16 * Math.Max(Math.Abs(c.X), Math.Max(Math.Abs(c.Y), Math.Abs(c.Z))) * r / wide;
            if (Math.Abs(next - r) <= Math.Max(1e-14 * r, rounding) || (i > 40 && Math.Abs(next - r) <= 1e-12 * r))
            {
                return next;
            }
            r = next;
        }
        return null;
    }

    /// <summary>What a fillet settled on its way: its laws, and the contours it was built on.</summary>
    internal sealed class Settled
    {
        public Resolved Laws { get; set; } = new([], [], null, []);

        public MakeFillet? Built { get; set; }

        /// <summary>Whether <see cref="FilletLimits.AtTangentEnds"/> built it, a concave edge's ball then rolling on over the convex edges' rounds.</summary>
        public bool AtTangentEnds { get; set; }

        /// <summary>Whether it was built one kind after the other because the rounds overlap (decision 88712).</summary>
        public bool OneByOne { get; set; }

        // Whether that was for a corner of both kinds with an edge left sharp (decision 95102)
        public bool MixedInTurn { get; set; }

        // Refused only for patches near enough to be kept, with a warning, where nothing else builds (decision 95903)
        public KeptPatches? NearPatches { get; set; }

        // Built flush with an opening, on nothing past it (decision 88715)
        public bool Flush { get; set; }

        // At a boss's foot: whether the whole circle's round is asked for, and otherwise whether ChFi3d's own was kept (decision 87809)
        public bool WholeFoot { get; init; }

        public bool OwnFoot { get; set; }
    }

    // One chain's round to measure: its radius over the chain's stations, and what it is called
    private readonly record struct RolledChain(RollingChain Chain, IReadOnlyList<Edge> Edges, Edge Named, Func<double, (double Radius, double Slope)> Radius, double Size, string What, IReadOnlyList<double> Cuts, double? WidthOff = null, double Width = 0);

    // The chains to measure: those with laws, and where asked, the others by the radii ChFi3d gave them
    private static IEnumerable<RolledChain> ToMeasure(Shape solid, Settled settled, FilletOptions options)
    {
        foreach (LawChain chain in settled.Laws.Chains)
        {
            if (chain.Chain is { } rolling)
            {
                SpineLaw law = chain.Over(chain.Law);
                yield return new RolledChain(rolling, chain.Edges, chain.Given, Of(law), chain.Law.Size, $"radius law {chain.Law}", law.Cuts(), chain.WidthOff, chain.Asked.Size);
            }
        }
        if (!options.MeasureRounds || settled.OneByOne || settled.Built is not { } fillet)
        {
            yield break;
        }
        var neighbours = new Neighbours(solid);
        // Where it rolls on over another edge's round, its ball rests on more than the faces beside its own edge, which is all the figure knows:
        // not measured, nor stated (decision 88703)
        bool rolledOver = options.MeasuresConvexOnly || (settled.AtTangentEnds && Enumerable.Range(1, fillet.ContourCount).Any(c => !IsConcave(neighbours, fillet.Edge(c, 1))));
        for (int ic = 1; ic <= fillet.ContourCount; ic++)
        {
            Edge[] edges = [.. Enumerable.Range(1, fillet.NbEdges(ic)).Select(j => fillet.Edge(ic, j))];
            if (rolledOver && IsConcave(neighbours, edges[0]))
            {
                continue;
            }
            if (settled.Laws.Chains.Any(c => c.Edges.Any(e => e.IsSame(edges[0]))) || fillet.InternalBuilder().Value(ic) is not Kerf.Engine.Fillets.Data.FilSpine spine
                || RollingChain.Read(neighbours, spine) is not { } rolling)
            {
                continue;
            }
            if (spine.IsConstant())
            {
                double radius = spine.Radius();
                yield return new RolledChain(rolling, edges, edges[0], _ => (radius, 0), radius, $"radius {RadiusLaw.Text(radius)}", []);
                continue;
            }
            // Edges of unlike radii on one chain: each its own, and between them the law ChFi3d joined them by
            var laws = new List<Composite>();
            for (int j = 1; j <= edges.Length; j++)
            {
                if (!spine.IsConstant(j) && spine.ElSpine(j) is { } guide && spine.Law(guide) is { } law)
                {
                    laws.Add(law);
                }
                else if (!spine.IsConstant(j))
                {
                    laws.Clear();
                    break;
                }
            }
            if (laws.Count == 0)
            {
                continue;
            }
            yield return new RolledChain(rolling, edges, edges[0], station =>
            {
                double at = Math.Clamp(rolling.Wrapped(station), 0, rolling.Length);
                int j = Math.Max(1, rolling.Links.ToList().IndexOf(rolling.At(at)) + 1);
                if (spine.IsConstant(j))
                {
                    return (spine.Radius(j), 0);
                }
                spine.Law(spine.ElSpine(j)!)!.D1(at, out double r, out double slope);
                return (r, slope);
            }, spine.MaxRadFromSeqAndLaws(), "radii as given", []);
        }

        static Func<double, (double, double)> Of(LawsFunction law) => station =>
        {
            law.D1(station, out double r, out double slope);
            return (r, slope);
        };
    }

    /// <summary>
    /// What a fillet's rounds came to (lane VRF): for each chain whose radius varies, or each where asked
    /// (<see cref="FilletOptions.MeasureRounds"/>), how far its round is from the surface the ball sweeps, measured on the round's faces
    /// against balls solved apart from its construction (<see cref="RollingFigure"/>), stated as an information
    /// (<c>fillet.round-measured</c>); or, further than its limit, the failure <c>fillet.off-round</c>.
    /// </summary>
    public static (ImmutableArray<Diagnostic> Stated, Diagnostic? Problem) MeasureRounds(Shape solid, Settled settled, ShapeWithHistory<Shape> made, FilletOptions options)
    {
        var stated = ImmutableArray.CreateBuilder<Diagnostic>();
        double fit = options.Tolerances.Approximation3D;
        foreach (RolledChain chain in ToMeasure(solid, settled, options))
        {
            // Each of the round's faces, with the chain's edges it was made on
            var faces = new List<Face>();
            var madeOn = new List<HashSet<int>>();
            foreach (Edge edge in chain.Edges)
            {
                int[] places = [.. Enumerable.Range(0, chain.Chain.Links.Count).Where(i => chain.Chain.Links[i].Edge.IsSame(edge))];
                foreach (Shape face in made.History.Generated(edge).Where(static s => s.Type == ShapeKind.Face))
                {
                    int known = faces.FindIndex(f => ((Shape)f).IsSame(face));
                    if (known < 0)
                    {
                        faces.Add((Face)face);
                        madeOn.Add([]);
                        known = faces.Count - 1;
                    }
                    madeOn[known].UnionWith(places);
                }
            }
            var figure = new RollingFigure(chain.Chain, chain.Radius, chain.Cuts, 64);
            if (faces.Count == 0 || !figure.IsReady)
            {
                continue;
            }
            // Ten times the fit's tolerance, within a hundredth of the radius; never under twice the tolerance, which a corner of
            // the ball's path met within it needs, nor what a fit between curved faces comes to however fine it is asked
            double limit = Math.Max(Math.Max(2 * fit, 1e-5 * chain.Size), Math.Min(10 * fit, 1e-2 * chain.Size));
            (double largest, double scale, Point3D at) = figure.Measure(faces.Select((f, i) => (f, (IReadOnlyCollection<int>)madeOn[i])));
            if (!(largest <= limit) && options.CheckResult)
            {
                return ([], Diagnostic.Error(FilletDiagnostics.OffRound, string.Create(CultureInfo.InvariantCulture,
                        $"The fillet on {Edges([chain.Named])}, its {chain.What}, came out {largest:G3} from the surface its ball sweeps, at {LocalFrame.Said(at, "G6")}, where {limit:G3} is allowed (from the fit's tolerance and the radius): the ball may have come to rest on something beside the edge, or a face there bends more tightly than it."))
                    .WithShapes([(Shape)chain.Named]).WithValue("deviation", largest));
            }
            Figure deviation = Figure.Measured(largest, scale);
            Diagnostic said = Diagnostic.Info(FilletDiagnostics.RoundMeasured, string.Create(CultureInfo.InvariantCulture,
                    $"The round on {Edges([chain.Named])}, its {chain.What}, is within {deviation.Value:G3} of the surface its ball sweeps (measured on every knot span of its faces and along their boundaries, each peak followed up)")
                    + (chain.WidthOff is { } wide ? string.Create(CultureInfo.InvariantCulture, $", and its width within {wide:G3} of the {chain.Width:G6} asked.") : "."))
                .WithShapes(faces.Select(static f => (Shape)f)).WithValue("deviation", deviation.Value);
            stated.Add(chain.WidthOff is { } off ? said.WithValue("width-deviation", off) : said);
        }
        return (stated.ToImmutable(), null);
    }
}
