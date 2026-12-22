using Kerf.Construction;
using System.Globalization;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // A section is square to its centerline where its normal is within this of the centerline's tangent (decision 3234)
    private const double SquareTilt = 1e-7;
    // An arc's band turns at most a third of a turn, so its rational quadratic's middle weight stays at least a half
    private const double LargestArcBand = 2 * Math.PI / 3;
    // The degree along the loft of a band fitted to its centerline (decision 3233): 5, measured against 3 on a helix and an
    // S-spline at the same tolerance, has a sixth and a third of the poles, builds 5 to 10 times faster and 3.5 times
    // faster, and a cut and an offset of it run 3 to 12 times faster
    private const int CenterlineFitDegree = 5;
    // Samples to each piece of the centerline where the sections' planes are sought, and to each span where a fit is measured
    private const int CenterlineSamples = 64;
    // The most spans a fitted band is cut into before the loft is refused as inexact
    private const int MostFitSpans = 1 << 12;
    // The most work one band's fit may take before the loft is refused as inexact (review 3, so a fit that won't settle
    // can't hang Swarf; each band its own, review 3b): the centerline's derivatives it evaluates (Piece.Evaluations), each
    // weighted (p + 1)² + 36 for a centerline of degree p (one costs 0.1 + 0.0027(p + 1)² µs, measured at degrees 3 to
    // 25), and each round's LU and solves as n²(r + 1) (n poles a row, r rows). A unit is 2.3 to 3.5 ns. The slowest fit
    // that settles in the reviews' probes (a degree-7 B-spline of 200 poles) takes 9.4e8, 3.2 s
    private const double MostFitWork = 1.2e9;
    // Halvings of a span where the bend is neither proved nor found before the loft is refused as unproved
    private const int BendDepth = 24;
    // Halvings across of a patch of the local loft whose bend bound doesn't settle, before its stretch is halved
    private const int MostBendCuts = 12;

    private enum BandKind { Line, Arc, Other }

    /// <summary>
    /// A stretch of the centerline between two of the loft's cuts along it (decision 3233): a line, an arc of at most a
    /// third of a turn, or any other curve's piece between knots where it is less smooth than C3. Along it the loft's v
    /// runs from <see cref="V0"/> to <see cref="V1"/>, and its own parameter λ from 0 to 1: the line's parameter affinely,
    /// an arc's angle as its rational quadratic takes it, so the frame there is rational in λ and the loft exact (within 7%
    /// of the arc's length at a quarter of a third of a turn, 4% on a quarter turn), any other curve's length (review 1,
    /// S5: the fit doesn't care how λ runs, so it runs by length).
    /// </summary>
    private sealed class CenterBand
    {
        public required BandKind Kind { get; init; }
        public required int Index { get; init; }
        public required Piece Piece { get; init; }
        public required int PieceIndex { get; init; }
        // Its piece's parameters where it starts and ends, the way the loft runs
        public required double T0 { get; init; }
        public required double T1 { get; init; }
        public double V0 { get; set; }
        public double V1 { get; set; }
        public double Length { get; set; }
        // Its piece's length to where it starts
        public double C0 { get; set; }
        // The frame where it starts, carried from the band before without turning about the tangent
        public Frame Start { get; set; }
        // An arc's center, the axis it turns about the loft's way, its radius and its angle
        public Point3D Center { get; set; }
        public Vector3D Axis { get; set; }
        public double Radius { get; set; }
        public double Theta { get; set; }
        // Any other curve's turn from the kernel's MinimalTwist frame to the loft's: constant, as between any two
        public double Cos { get; set; } = 1;
        public double Sin { get; set; }

        public double TOf(double lambda) => Kind switch
        {
            BandKind.Arc => T0 + (T1 - T0) * ArcAngle(lambda) / Theta,
            BandKind.Other => lambda <= 0 ? T0 : lambda >= 1 ? T1 : Piece.TAt(C0 + Length * lambda, LoftPairing.ArcLength),
            _ => T0 + (T1 - T0) * lambda,
        };

        // The arc's angle at λ, as its rational quadratic runs (decision 3233)
        public double ArcAngle(double lambda)
        {
            if (lambda <= 0)
                return 0;
            if (lambda >= 1)
                return Theta;
            return Theta / 2 + 2 * Math.Atan(Math.Tan(Theta / 4) * (2 * lambda - 1));
        }

        public double Omega(double lambda)
        {
            if (Kind != BandKind.Arc)
                return 1;
            var c = Math.Cos(Theta / 2);
            return (1 - lambda) * (1 - lambda) + 2 * lambda * (1 - lambda) * c + lambda * lambda;
        }

        public double LambdaOf(double t)
        {
            var f = (t - T0) / (T1 - T0);
            if (Kind == BandKind.Other)
                return f <= 0 ? 0 : f >= 1 ? 1 : (Piece.CoordinateOf(t, LoftPairing.ArcLength) - C0) / Length;
            if (Kind != BandKind.Arc)
                return f;
            var theta = Theta * f;
            return (1 + Math.Tan((theta - Theta / 2) / 2) / Math.Tan(Theta / 4)) / 2;
        }

        public double VOf(double lambda) => lambda <= 0 ? V0 : lambda >= 1 ? V1 : V0 + (V1 - V0) * lambda;

        public double LambdaAt(double v) => v <= V0 ? 0 : v >= V1 ? 1 : (v - V0) / (V1 - V0);
    }

    /// <summary>The loft's centerline as read, and as placed against its sections.</summary>
    private sealed class CenterlinePath
    {
        public required Shape Given { get; init; }
        public required List<Piece> Pieces { get; set; }
        public required bool Closed { get; init; }
        public List<CenterBand> Bands { get; } = [];
        public double Length { get; set; }
        public double Tolerance { get; set; }
        // Each section's v along the loft, its frame there, and where the centerline crosses it, in the loft's order
        public double[] V { get; set; } = [];
        public Frame[] Frames { get; set; } = [];
        public Point3D[] Crossings { get; set; } = [];
        public double SectionTilt { get; set; }
        // Each section's tilt from square at its crossing (decision 3241), and its plane in its frame there, z = a·x + b·y;
        // whether any is tilted past SquareTilt, whose tilt is then blended out (T2)
        public double[] Tilts { get; set; } = [];
        public double[] TiltA { get; set; } = [];
        public double[] TiltB { get; set; } = [];
        public bool Tilted { get; set; }
        public double BlendTilt { get; set; }
        // What building along it found
        public double Deviation { get; set; }
        // The largest coordinate magnitude of the loft's points along it: what its deviation rounds with (decision 98701)
        public double Scale { get; set; }
        public double SurfaceTilt { get; set; }
        public bool Fitted { get; set; }
        public double TightestRatio { get; set; }
        public double TightestRadius { get; set; } = double.PositiveInfinity;
        public Point3D TightestPoint { get; set; }
        public double[] Cuts { get; set; } = [];
        // The rails' fits' work on each band (decision 3239: each band's rail fits are held to MostFitWork together, apart
        // from the bend's own, which counts its own from nothing; review 1, N1), and the share of the tolerance the rails'
        // fits take (half, where any is fitted; the bend has the rest)
        public Dictionary<int, double> RailWork { get; } = [];
        // Where its tangent has turned a sixteenth of a turn since the last (the rails' feet's samples), made when first asked
        public List<double>? TurnStops { get; set; }
        public double RailShare { get; set; }

        public CenterBand BandAt(double v)
        {
            foreach (var band in Bands)
                if (v <= band.V1)
                    return band;
            return Bands[^1];
        }
    }

    /// <summary>The refusals a centerline makes before anything is read (decisions 3232, 3236 and 3237).</summary>
    private static void CenterlineConflicts(ModelLoftOptions options)
    {
        if (options.Centerline is null)
            return;
        string? conflict = null;
        if (options.Closed)
            conflict = "A ring along a centerline isn't built in this version: open the loft, or close it without a centerline.";
        // A curvature end's second derivative is the faces' curvature at a pace of its own; along a centerline the pace and
        // the bend are the centerline's, which that field doesn't yet take (decision 3238)
        else if (options.Start is SectionCondition.Curvature || options.End is SectionCondition.Curvature)
            conflict = $"A Curvature condition at the loft's {(options.Start is SectionCondition.Curvature ? "start" : "end")} isn't taken along a Centerline in this version: the centerline sets how the loft bends as it leaves its ends. Make it a Tangent condition, or loft without the centerline.";
        else
            foreach (var (condition, name) in new[] { (options.Start, "start"), (options.End, "end") })
                if (WeightOf(condition) is { } weight && weight != 1)
                {
                    conflict = string.Create(CultureInfo.InvariantCulture,
                        $"The loft's {name} condition has a weight of {weight:G6}, but along a centerline the centerline sets how fast the loft leaves its end: give it a weight of 1.");
                    break;
                }
        if (conflict is not null)
            throw Refusal(ModelingDiagnostics.LoftOptionsConflict, conflict, []);
    }

    /// <summary>The centerline as one run of pieces (an edge or a wire), the way it was drawn.</summary>
    private static CenterlinePath ReadCenterline(Curve curve)
    {
        var shape = ((IShape)curve).AsShape();
        Wire wire;
        if (shape.TryAs<Wire>(out var w))
            wire = w;
        else if (shape.TryAs<Edge>(out var e))
            wire = Failures.Get(Wire.FromEdges([e]), () => "a centerline's wire");
        else if (curve.Wires() is { Count: 1 } wires)
            wire = wires[0];
        else
            throw Refusal(ConstructionDiagnostics.WireNotConnected, "The loft's centerline isn't one connected curve, so the loft can't follow it.", [], shape);
        // Its arc length, the loft's λ, tabulated between its knots (decision 3289)
        var read = ReadWire(wire, shape, -1, -1, open: true, byKnots: true);
        return new CenterlinePath { Given = shape, Pieces = read.Pieces, Closed = !read.Open };
    }

    // A point on the centerline: its piece, the piece's parameter, the point, and its place along the centerline (the
    // piece's index and the fraction of it, the way the centerline runs)
    private readonly record struct PathPoint(int Piece, double T, Point3D Point, double G);

    private static double Along(Piece piece, int index, double t) => index + (t - piece.T0) / (piece.T1 - piece.T0);

    /// <summary>Where the centerline crosses a plane: each sign change of the distance from it, refined to the bit.</summary>
    private static List<PathPoint> PlaneCrossings(List<Piece> pieces, bool closed, Point3D origin, Vector3D normal, double size)
    {
        var found = new List<PathPoint>();
        // Within rounding of the plane: there (an end of the centerline in the plane is a crossing too)
        var zero = 1e-12 * Math.Max(1, size);
        void Add(int i, double t)
        {
            var p = pieces[i].At(t);
            // Once each: a closed centerline's start, where its last piece ends too, is a crossing once
            var apart = 1e-9 * Math.Max(1, size);
            if (found.Count == 0 || found[^1].Point.DistanceTo(p) > apart && !(closed && found[0].Point.DistanceTo(p) <= apart))
                found.Add(new PathPoint(i, t, p, Along(pieces[i], i, t)));
        }
        for (int i = 0; i < pieces.Count; i++)
        {
            var piece = pieces[i];
            double F(double t) => (piece.At(t) - origin).Dot(normal);
            var n = piece.Kind == PieceKind.Line ? 1 : CenterlineSamples;
            var (ta, fa) = (piece.T0, F(piece.T0));
            for (int c = 1; c <= n; c++)
            {
                var tb = c == n ? piece.T1 : piece.T0 + (piece.T1 - piece.T0) * c / n;
                var fb = F(tb);
                if (Math.Abs(fa) <= zero)
                    Add(i, ta);
                else if (fa * fb < 0 && !(Math.Abs(fb) <= zero))
                {
                    // The Illinois variant of the false position, which keeps both ends and settles to the bit
                    var (a, b, f0, f1) = (ta, tb, fa, fb);
                    var side = 0;
                    for (int step = 0; step < 200 && Math.Abs(b - a) > 1e-15 * Math.Max(1, Math.Abs(a)); step++)
                    {
                        var m = (a * f1 - b * f0) / (f1 - f0);
                        if (!(m > Math.Min(a, b) && m < Math.Max(a, b)))
                            m = (a + b) / 2;
                        var fm = F(m);
                        if (fm == 0)
                        {
                            (a, b) = (m, m);
                            break;
                        }
                        if (fm * f1 < 0)
                        {
                            (a, f0) = (b, f1);
                            side = side == -1 ? side : -1;
                        }
                        else if (side == 1)
                            f0 /= 2;
                        else
                            side = 1;
                        (b, f1) = (m, fm);
                    }
                    Add(i, Math.Abs(f0) < Math.Abs(f1) ? a : b);
                }
                (ta, fa) = (tb, fb);
            }
            if (Math.Abs(fa) <= zero)
                Add(i, ta);
        }
        return found;
    }

    /// <summary>A point's foot on the centerline: its nearest point there, refined by Newton's method.</summary>
    private static PathPoint Foot(List<Piece> pieces, Point3D p)
    {
        var best = (Distance: double.MaxValue, Piece: 0, T: 0.0);
        for (int i = 0; i < pieces.Count; i++)
        {
            var piece = pieces[i];
            var (lo, hi) = (Math.Min(piece.T0, piece.T1), Math.Max(piece.T0, piece.T1));
            for (int c = 0; c <= CenterlineSamples; c++)
            {
                var t = piece.T0 + (piece.T1 - piece.T0) * c / CenterlineSamples;
                for (int step = 0; step < 50; step++)
                {
                    var d = piece.At(t) - p;
                    var (d1, d2) = (piece.Curve.Derivative(t, 1), piece.Curve.Derivative(t, 2));
                    var g = d.Dot(d1);
                    var slope = d1.Dot(d1) + d.Dot(d2);
                    if (!(slope > 0))
                        break;
                    var next = Math.Clamp(t - g / slope, lo, hi);
                    var moved = Math.Abs(next - t);
                    t = next;
                    if (moved < 1e-15 * Math.Max(1, Math.Abs(t)))
                        break;
                }
                var distance = piece.At(t).DistanceTo(p);
                if (distance < best.Distance)
                    best = (distance, i, t);
            }
        }
        return new PathPoint(best.Piece, best.T, pieces[best.Piece].At(best.T), Along(pieces[best.Piece], best.Piece, best.T));
    }

    /// <summary>
    /// Each section's place on the centerline (decision 3234), the bands along it between the first and the last, and each
    /// section's frame: where the centerline passes square through its plane (a point's foot on it), the one nearest its
    /// center, refused where there is none, where two are as near, or where the sections don't lie along it in order.
    /// </summary>
    private static void PlaceOnCenterline(CenterlinePath path, int count, Func<int, bool> isTip, int first, List<Section> sections,
                                          List<List<Section>> holes, Point3D[] centers, IReadOnlyList<Shape> given, bool railed)
    {
        var size = Math.Max(sections.Max(x => x.Size), centers.Max(x => x.DistanceTo(centers[0])));
        var at = new PathPoint[count];
        var tilt = 0.0;
        var tilts = new double[count];
        for (int s = 0; s < count; s++)
        {
            if (isTip(s))
            {
                var foot = Foot(path.Pieces, centers[s]);
                var off = (centers[s] - foot.Point).Dot(path.Pieces[foot.Piece].Tangent(foot.T));
                if (!(Math.Abs(off) <= 1e-9 * Math.Max(1, size)))
                    throw Refusal(ModelingDiagnostics.LoftCenterlineMisses, string.Create(CultureInfo.InvariantCulture,
                        $"The point ending the loft (section {s + 1}) has no foot on the centerline: no plane square to it passes through the point, so the loft can't end there along it."),
                        [("section", s)], given[s]);
                at[s] = foot;
                continue;
            }
            var section = sections[s - first];
            if (!section.Planar || section.Straight)
                throw Refusal(ModelingDiagnostics.NotPlanar, section.Straight
                        ? $"Section {s + 1} is straight, so it has no plane to hold square to the centerline."
                        : string.Create(CultureInfo.InvariantCulture, $"Section {s + 1} is {section.Flatness:G3} mm out of its plane, so it can't lie square to the centerline."),
                    [("section", s), ("distance", section.Flatness)], section.Given);
            var crossings = PlaneCrossings(path.Pieces, path.Closed, section.Centroid, section.Normal, size);
            if (crossings.Count == 0)
                throw Refusal(ModelingDiagnostics.LoftCenterlineMisses,
                    $"The centerline doesn't pass through section {s + 1}'s plane, so the section has no place along it.", [("section", s)], section.Given);
            double TiltAt(PathPoint x)
            {
                var tangent = path.Pieces[x.Piece].Tangent(x.T);
                return Math.Atan2(tangent.Cross(section.Normal).Magnitude, Math.Abs(tangent.Dot(section.Normal)));
            }
            // A square crossing, where there is one, as round 1 took it (decision 3244: an eccentric square section stays at
            // its square place, not at a tilted crossing nearer its center); else the crossing nearest the section's center
            // (decision 3241), the next more than twice as far, or which is meant can't be told
            var square = crossings.Where(x => TiltAt(x) <= SquareTilt).OrderBy(x => x.Point.DistanceTo(section.Centroid)).ToList();
            if (square.Count == 0)
            {
                var nearest = crossings.OrderBy(x => x.Point.DistanceTo(section.Centroid)).ToList();
                var angle = TiltAt(nearest[0]);
                if (nearest.Count > 1)
                {
                    var (d0, d1) = (nearest[0].Point.DistanceTo(section.Centroid), nearest[1].Point.DistanceTo(section.Centroid));
                    if (d1 <= 2 * d0 || d1 - d0 <= 1e-9 * Math.Max(1, size))
                    {
                        var (p, q) = (nearest[0].Point, nearest[1].Point);
                        throw Refusal(ModelingDiagnostics.LoftCenterlineAmbiguous, string.Create(CultureInfo.InvariantCulture,
                            $"The centerline passes through section {s + 1}'s plane, which is tilted {angle * 180 / Math.PI:G3}° from square to it, at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}) and at ({q.X:G6}, {q.Y:G6}, {q.Z:G6}), {d0:G6} and {d1:G6} mm from its center: within twice as far, so which is the section's place along it can't be told. Square the section to the centerline, or move it nearer its place."),
                            [("section", s), ("apart", p.DistanceTo(q)), ("tilt", angle)], section.Given);
                    }
                }
                // Rails with a tilted section (decision 3243): a rail meets each plane square to the centerline, not the
                // tilted plane, so it can't pass through the section there
                if (railed)
                    throw Refusal(ModelingDiagnostics.LoftOptionsConflict, string.Create(CultureInfo.InvariantCulture,
                        $"Section {s + 1} is tilted {angle * 180 / Math.PI:G3}° from square to the centerline, and the loft has Rails: along a centerline a rail is followed where it crosses the planes square to the centerline, which a tilted section isn't, so in this release a loft with rails takes only sections square to its centerline. Square the section (with the centerline's PlacementAt), or loft without the rails."),
                        [("section", s), ("tilt", angle)], section.Given);
                at[s] = nearest[0];
                tilts[s] = angle;
                continue;
            }
            if (square.Count > 1)
            {
                var (d0, d1) = (square[0].Point.DistanceTo(section.Centroid), square[1].Point.DistanceTo(section.Centroid));
                if (d1 - d0 <= 1e-6 * Math.Max(1, size))
                    throw Refusal(ModelingDiagnostics.LoftCenterlineAmbiguous, string.Create(CultureInfo.InvariantCulture,
                        $"The centerline passes square through section {s + 1}'s plane at two places as near its center, {square[0].Point.DistanceTo(square[1].Point):G6} mm apart, so which is the section's place along it can't be told."),
                        [("section", s), ("apart", square[0].Point.DistanceTo(square[1].Point))], section.Given);
            }
            at[s] = square[0];
            tilt = Math.Max(tilt, TiltAt(square[0]));
            tilts[s] = TiltAt(square[0]);
        }
        // The loft runs the centerline's way, or against it: then the centerline is taken the other way round. A closed
        // one is followed its way from the first section, through its start where the sections lie past it, or against
        // its way where only that reading holds three or more sections in their order (decision 3234)
        var n = path.Pieces.Count;
        var given0 = (Pieces: path.Pieces, At: (PathPoint[])at.Clone());
        void Reverse()
        {
            path.Pieces = [.. Enumerable.Range(0, n).Select(i => given0.Pieces[n - 1 - i].Reversed())];
            for (int s = 0; s < count; s++)
            {
                var i = n - 1 - given0.At[s].Piece;
                at[s] = given0.At[s] with { Piece = i, G = Along(path.Pieces[i], i, given0.At[s].T) };
            }
        }
        bool InOrder() => Enumerable.Range(1, count - 1).All(s => at[s].G > at[s - 1].G
            && !(at[s].Point.DistanceTo(at[s - 1].Point) <= 1e-9 * Math.Max(1, size) && at[s].G - at[s - 1].G < 0.5));
        if (!path.Closed)
        {
            if (at[count - 1].G < at[0].G)
                Reverse();
        }
        else
        {
            // Round it all and back to the first section: a ring, with its ends' caps one on the other
            if (at[count - 1].Point.DistanceTo(at[0].Point) <= 1e-9 * Math.Max(1, size))
                throw Refusal(ModelingDiagnostics.LoftCenterlineAmbiguous,
                    "The loft's first and last sections lie at one place on the closed centerline, so the loft would run round it to meet itself: a ring, which along a centerline isn't built in this version. End the loft short of where it starts.",
                    [("section", count - 1), ("at", 0.0)], given[count - 1]);
            Unrolled(path, at, count, given0.Pieces, size);
            if (!InOrder() && count > 2)
            {
                Reverse();
                Unrolled(path, at, count, path.Pieces, size);
                if (!InOrder())
                {
                    Array.Copy(given0.At, at, count);
                    Unrolled(path, at, count, given0.Pieces, size);
                }
            }
        }
        for (int s = 1; s < count; s++)
            if (!(at[s].G > at[s - 1].G) || at[s].Point.DistanceTo(at[s - 1].Point) <= 1e-9 * Math.Max(1, size) && at[s].G - at[s - 1].G < 0.5)
            {
                var same = at[s].Point.DistanceTo(at[s - 1].Point) <= 1e-9 * Math.Max(1, size);
                throw Refusal(ModelingDiagnostics.LoftCenterlineAmbiguous, same
                        ? $"Sections {s} and {s + 1} lie at one place on the centerline, so the loft can't run along it between them."
                        : $"Sections {s} and {s + 1} don't lie along the centerline in their order{(path.Closed ? " either way round it from section 1" : "")}, so the loft can't run along it through them.",
                    [("section", s), ("at", DistanceAlong(path.Pieces, at[s]))], given[s]);
            }

        Bands(path, at[0], at[count - 1], size);
        path.Tolerance = Math.Max(5e-8, 1e-9 * size);
        path.SectionTilt = tilt;
        path.Tilts = tilts;
        path.Tilted = tilts.Any(x => x > SquareTilt);
        path.TiltA = new double[count];
        path.TiltB = new double[count];
        // Each section's v and frame: on the band that holds its crossing (at a band's end, the band before)
        path.V = new double[count];
        path.Frames = new Frame[count];
        path.Crossings = new Point3D[count];
        for (int s = 0; s < count; s++)
        {
            CenterBand band;
            double lambda;
            if (s == 0)
                (band, lambda) = (path.Bands[0], 0.0);
            else if (s == count - 1)
                (band, lambda) = (path.Bands[^1], 1.0);
            else
            {
                band = path.Bands.First(b => b.Index == path.Bands.Count - 1 || BandHolds(b, at[s]));
                lambda = band.LambdaOf(at[s].T);
                if (lambda < 1e-9 && band.Index > 0)
                    (band, lambda) = (path.Bands[band.Index - 1], 1.0);
                else if (lambda > 1 - 1e-9)
                    lambda = 1;
                else if (lambda < 1e-9)
                    lambda = 0;
            }
            path.V[s] = band.VOf(lambda);
            path.Frames[s] = FramesAt(band, [lambda])[0];
            path.Crossings[s] = isTip(s) ? at[s].Point : path.Frames[s].Origin;
            if (!isTip(s))
            {
                sections[s - first].CenterlineFrame = path.Frames[s];
                foreach (var hole in holes[s - first])
                    hole.CenterlineFrame = path.Frames[s];
                // Its plane in its frame: z = a·x + b·y, from its normal there (either way round)
                var plane = path.Frames[s].In(H4.OfVector(sections[s - first].Normal)).Spatial;
                if (path.Tilted)
                    (path.TiltA[s], path.TiltB[s]) = (-plane.X / plane.Z, -plane.Y / plane.Z);
            }
        }
    }

    // How far along the centerline a point lies, from its first piece's start, the way it runs
    private static double DistanceAlong(List<Piece> pieces, PathPoint p) =>
        pieces.Take(p.Piece).Sum(x => x.ArcLength)
        + Math.Abs(pieces[p.Piece].CoordinateOf(p.T, LoftPairing.ArcLength) - pieces[p.Piece].CoordinateOf(pieces[p.Piece].T0, LoftPairing.ArcLength));

    // A closed centerline's pieces from the first section's, once round and to it again (the same piece twice), with
    // each section's place along them: past the first section, through the start
    private static void Unrolled(CenterlinePath path, PathPoint[] at, int count, List<Piece> pieces, double size)
    {
        var n = pieces.Count;
        var p0 = at[0].Piece;
        path.Pieces = [.. Enumerable.Range(0, n + 1).Select(k => pieces[(p0 + k) % n])];
        var f0 = at[0].G - p0;
        for (int s = 0; s < count; s++)
        {
            var k = (at[s].Piece - p0 + n) % n;
            var f = at[s].G - at[s].Piece;
            if (s > 0 && k == 0 && f < f0)
                k = n;
            at[s] = at[s] with { Piece = k, G = k + f };
        }
    }

    // Whether a crossing lies on a band or before its end (the first such band along its piece holds it)
    private static bool BandHolds(CenterBand band, PathPoint p) =>
        p.Piece == band.PieceIndex && (p.T - band.T0) / (band.T1 - band.T0) <= 1 + 1e-12;

    /// <summary>
    /// The places strictly inside the knot spans of <paramref name="spline"/> within [<paramref name="lo"/>,
    /// <paramref name="hi"/>] where the speed |C′| is at most <paramref name="limit"/>: where the curve stops between knots
    /// (decision 3304). On a non-rational, non-periodic spline, C′ on a span is a convex combination of the span's p
    /// hodograph poles Qᵢ = p(Pᵢ₊₁ − Pᵢ)/(uᵢ₊ₚ₊₁ − uᵢ₊₁), so where some Qⱼ has a positive dot product with every one of them,
    /// C′ can't vanish there and the span isn't searched: an ordinary centerline costs p² dot products a span and no
    /// evaluation. The other spans (and every span of a rational or periodic spline) are sampled at 16 places, and from
    /// each local least of the speed, Newton's method on (|C′|²)′/2 = C′·C″ settles on the least of the speed nearby.
    /// </summary>
    private static List<double> SpeedZeros(Piece piece, BSplineCurve3D spline, double lo, double hi, double limit)
    {
        var found = new List<double>();
        var spans = new List<(double A, double B)>();
        if (!spline.IsRational && !spline.IsPeriodic)
        {
            var (u, poles, p) = (spline.KnotSequence, spline.ControlPoints, spline.Degree);
            var q = new Vector3D[p];
            for (int j = p; j < poles.Count; j++)
            {
                var (a, b) = (Math.Max(lo, u[j]), Math.Min(hi, u[j + 1]));
                if (!(u[j] < u[j + 1]) || !(a < b))
                    continue;
                for (int i = 0; i < p; i++)
                    q[i] = (poles[j - p + i + 1] - poles[j - p + i]) * (p / (u[j + i + 1] - u[j - p + i + 1]));
                if (!q.Any(d => q.All(e => e.Dot(d) > 0)))
                    spans.Add((a, b));
            }
        }
        else
        {
            var breaks = Enumerable.Range(0, spline.KnotCount).Select(k => spline.Knots[k]).Where(k => k > lo && k < hi).Append(lo).Append(hi).Distinct().Order().ToList();
            for (int k = 0; k + 1 < breaks.Count; k++)
                spans.Add((breaks[k], breaks[k + 1]));
        }
        const int samples = 16;
        var speeds = new double[samples];
        foreach (var (a, b) in spans)
        {
            for (int s = 0; s < samples; s++)
                speeds[s] = piece.Curve.Derivative(a + (b - a) * (s + 0.5) / samples, 1).Magnitude;
            for (int s = 0; s < samples; s++)
            {
                if ((s > 0 && speeds[s - 1] < speeds[s]) || (s + 1 < samples && speeds[s + 1] < speeds[s]))
                    continue;
                var t = a + (b - a) * (s + 0.5) / samples;
                for (int step = 0; step < 60; step++)
                {
                    var d1 = piece.Curve.Derivative(t, 1);
                    if (d1.Magnitude <= limit)
                        break;
                    var (d2, d3) = (piece.Curve.Derivative(t, 2), piece.Curve.Derivative(t, 3));
                    var slope = d2.Dot(d2) + d1.Dot(d3);
                    if (!(slope > 0))
                        break;
                    var next = Math.Clamp(t - d1.Dot(d2) / slope, a, b);
                    if (next == t)
                        break;
                    t = next;
                }
                if (t > a && t < b && piece.Curve.Derivative(t, 1).Magnitude <= limit && !found.Contains(t))
                    found.Add(t);
            }
        }
        return found;
    }

    /// <summary>
    /// The bands between two places on the centerline: a band to each line, to each arc of at most a third of a turn, and
    /// to each other curve's piece between its knots less smooth than C3 (where the loft's faces are cut); each with its
    /// length and its share of v, and the frame carried along them without turning about the tangent, from the kernel's
    /// MinimalTwist frame at the first place. A corner between them is refused.
    /// </summary>
    private static void Bands(CenterlinePath path, PathPoint from, PathPoint to, double size)
    {
        var pieces = path.Pieces;
        for (int i = from.Piece; i <= to.Piece; i++)
        {
            var piece = pieces[i];
            var (ta, tb) = (i == from.Piece ? from.T : piece.T0, i == to.Piece ? to.T : piece.T1);
            if (i > from.Piece)
            {
                var before = pieces[i - 1];
                var turn = Math.Atan2(before.Tangent(before.T1).Cross(piece.Tangent(piece.T0)).Magnitude, before.Tangent(before.T1).Dot(piece.Tangent(piece.T0)));
                if (turn > AngularTolerance)
                {
                    var p = piece.At(piece.T0);
                    throw Refusal(ModelingDiagnostics.LoftCenterlineCorner, string.Create(CultureInfo.InvariantCulture,
                        $"The centerline turns a corner of {turn:G3} rad at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}), between the loft's sections, where the planes square to it jump: join its curves smoothly there."),
                        [("angle", turn), ("x", p.X), ("y", p.Y), ("z", p.Z)], path.Given);
                }
            }
            if (ta == tb)
                continue;
            List<double> cuts = [ta];
            BandKind kind;
            if (piece.Kind == PieceKind.Line)
                kind = BandKind.Line;
            else if (piece.Curve.Kind == CurveKind.Circle)
            {
                kind = BandKind.Arc;
                var n = (int)Math.Ceiling(Math.Abs(tb - ta) / LargestArcBand - 1e-9);
                for (int c = 1; c < n; c++)
                    cuts.Add(ta + (tb - ta) * c / n);
            }
            else
            {
                kind = BandKind.Other;
                var basis = piece.Basis is TrimmedCurve3D trimmed ? trimmed.BasisCurve : piece.Basis;
                if (basis is BSplineCurve3D spline)
                {
                    var (lo, hi) = (Math.Min(ta, tb), Math.Max(ta, tb));
                    var inner = new List<double>();
                    for (int k = 0; k < spline.KnotCount; k++)
                    {
                        var knot = spline.Knots[k];
                        if (knot > lo + 1e-12 * Math.Max(1, Math.Abs(knot)) && knot < hi - 1e-12 * Math.Max(1, Math.Abs(knot))
                            && spline.Degree - spline.Multiplicities[k] < 3)
                            inner.Add(knot);
                    }
                    cuts.AddRange(tb > ta ? inner.Order() : inner.OrderDescending());
                }
            }
            cuts.Add(tb);
            // Where the curve stops (its speed vanishes: coincident poles, decision 3304) at its ends or at a knot between, cut
            // or not: where it leaves in another direction than it came, a corner, refused as one between curves is; where
            // it goes on the same way, refused as a stop, as the kernel's MinimalTwist frames, which the loft's are carried
            // from, can't be taken there (both threw before, "vector has zero norm"). A stop between knots is found by
            // SpeedZeros, cheaply: only spans whose speed can vanish are searched
            if (piece.Basis is BSplineCurve3D or TrimmedCurve3D { BasisCurve: BSplineCurve3D } && kind == BandKind.Other)
            {
                var spline = (piece.Basis as BSplineCurve3D) ?? (BSplineCurve3D)((TrimmedCurve3D)piece.Basis).BasisCurve;
                var (lo, hi) = (Math.Min(ta, tb), Math.Max(ta, tb));
                var mean = piece.ArcLength / Math.Max(piece.ParameterLength, double.Epsilon);
                IEnumerable<double> sites = [ta, .. Enumerable.Range(0, spline.KnotCount).Select(k => spline.Knots[k]).Where(k => k > lo && k < hi), .. SpeedZeros(piece, spline, lo, hi, 1e-12 * mean), tb];
                foreach (var at in sites)
                {
                    if (piece.Curve.Derivative(at, 1).Magnitude > 1e-12 * mean)
                        continue;
                    var p = piece.At(at);
                    var inner = at != ta && at != tb;
                    var (into, outOf) = inner ? (piece.Leaving(at, -Math.Sign(tb - ta)), piece.Leaving(at, Math.Sign(tb - ta))) : (default, default);
                    var turn = inner ? Math.Atan2(into.Cross(outOf).Magnitude, into.Dot(outOf)) : 0;
                    if (turn > AngularTolerance)
                        throw Refusal(ModelingDiagnostics.LoftCenterlineCorner, string.Create(CultureInfo.InvariantCulture,
                            $"The centerline stops and turns a corner of {turn:G3} rad at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}), between the loft's sections, where the planes square to it jump: join its curves smoothly there."),
                            [("angle", turn), ("x", p.X), ("y", p.Y), ("z", p.Z)], path.Given);
                    throw Refusal(ModelingDiagnostics.LoftCenterlineAmbiguous, string.Create(CultureInfo.InvariantCulture,
                        $"The centerline stops at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}) (its speed is zero there: poles at one place), where the loft can't carry its frames: remove the repeated poles."),
                        [("x", p.X), ("y", p.Y), ("z", p.Z)], path.Given);
                }
            }
            for (int c = 0; c + 1 < cuts.Count; c++)
            {
                var band = new CenterBand { Kind = kind, Index = path.Bands.Count, Piece = piece, PieceIndex = i, T0 = cuts[c], T1 = cuts[c + 1] };
                band.C0 = piece.CoordinateOf(band.T0, LoftPairing.ArcLength);
                band.Length = Math.Abs(piece.CoordinateOf(band.T1, LoftPairing.ArcLength) - band.C0);
                path.Bands.Add(band);
            }
        }
        if (path.Bands.Count == 0)
            throw Refusal(ModelingDiagnostics.LoftCenterlineAmbiguous, "The loft's first and last sections lie at one place on the centerline, so there is nothing to loft along it.", [("section", 0), ("at", DistanceAlong(pieces, from))], path.Given);
        path.Length = path.Bands.Sum(b => b.Length);
        var run = 0.0;
        foreach (var band in path.Bands)
        {
            band.V0 = run / path.Length;
            run += band.Length;
            band.V1 = band.Index == path.Bands.Count - 1 ? 1 : run / path.Length;
        }
        path.Bands[0].V0 = 0;
        path.Cuts = [.. path.Bands.Skip(1).Select(b => b.V0)];

        // The frame: the kernel's MinimalTwist at the start, then carried band to band by the least turn of the tangent
        Frame? end = null;
        foreach (var band in path.Bands)
        {
            var piece = band.Piece;
            var origin = piece.At(band.T0);
            var tangent = piece.Tangent(band.T0);
            Frame start;
            if (end is not { } previous)
            {
                var kernel = KernelFrame(piece, band.T0);
                start = kernel;
            }
            else
            {
                var e1 = LeastTurnOf(previous.E3, tangent, previous.E1);
                e1 = (e1 - tangent * e1.Dot(tangent)).Normalized();
                start = new Frame(origin, e1, tangent.Cross(e1), tangent);
            }
            band.Start = start;
            switch (band.Kind)
            {
                case BandKind.Arc:
                {
                    var (d1, d2) = (piece.Curve.Derivative(band.T0, 1), piece.Curve.Derivative(band.T0, 2));
                    var curvature = d1.Cross(d2).Cross(d1) / Math.Pow(d1.Magnitude, 4);
                    band.Radius = 1 / curvature.Magnitude;
                    band.Center = origin + curvature * (band.Radius * band.Radius);
                    band.Axis = (origin - band.Center).Cross(tangent).Normalized();
                    band.Theta = Math.Abs(band.T1 - band.T0) * d1.Magnitude / band.Radius;
                    break;
                }
                case BandKind.Other:
                {
                    var kernel = KernelFrame(piece, band.T0);
                    var angle = Math.Atan2(start.E1.Dot(kernel.E2), start.E1.Dot(kernel.E1));
                    (band.Sin, band.Cos) = Math.SinCos(angle);
                    break;
                }
            }
            end = FramesAt(band, [1.0])[0];
        }
    }

    // The kernel's MinimalTwist frame on a piece, the way the loft runs: (N, B, T), or (N, −B, −T) on a piece run backwards
    private static Frame KernelFrame(Piece piece, double t) => KernelFrames(piece, [t])[0];

    private static Frame[] KernelFrames(Piece piece, ReadOnlySpan<double> ts)
    {
        // The kernel's law extrapolates off the curve, or (CorrectedFrenet before decision 3291) never returns: a
        // parameter off the piece fails here, loudly (decision 3290)
        foreach (var t in ts)
            OnPiece(t, piece.T0, piece.T1, "a frame");
        var frames = piece.MinimalTwistFrames(ts);
        var backwards = piece.T1 < piece.T0;
        var result = new Frame[frames.Length];
        for (int i = 0; i < frames.Length; i++)
        {
            var f = frames[i];
            var tangent = backwards ? -f.Tangent : f.Tangent;
            var normal = (f.Normal - tangent * f.Normal.Dot(tangent)).Normalized();
            result[i] = new Frame(f.Point, normal, tangent.Cross(normal), tangent);
        }
        return result;
    }

    // x turned by the least rotation that takes the unit a to the unit b
    private static Vector3D LeastTurnOf(Vector3D a, Vector3D b, Vector3D x)
    {
        var k = a.Cross(b);
        var c = a.Dot(b);
        if (!(c > -1 + 1e-12))
            return -x;
        return x * c + k.Cross(x) + k * (k.Dot(x) / (1 + c));
    }

    // v turned by an angle (its sine and cosine) about the unit axis
    private static Vector3D Turned(Vector3D v, Vector3D axis, double sin, double cos) =>
        v * cos + axis.Cross(v) * sin + axis * (axis.Dot(v) * (1 - cos));

    /// <summary>The loft's frame on a band at each λ: exact on a line and an arc, the kernel's MinimalTwist turned elsewhere.</summary>
    private static Frame[] FramesAt(CenterBand band, ReadOnlySpan<double> lambdas)
    {
        var result = new Frame[lambdas.Length];
        switch (band.Kind)
        {
            case BandKind.Line:
                for (int i = 0; i < lambdas.Length; i++)
                    result[i] = band.Start with { Origin = lambdas[i] <= 0 ? band.Start.Origin : band.Piece.At(band.TOf(lambdas[i])) };
                break;
            case BandKind.Arc:
                for (int i = 0; i < lambdas.Length; i++)
                {
                    if (lambdas[i] <= 0)
                    {
                        result[i] = band.Start;
                        continue;
                    }
                    var (sin, cos) = Math.SinCos(band.ArcAngle(lambdas[i]));
                    var f = band.Start;
                    result[i] = new Frame(band.Center + Turned(f.Origin - band.Center, band.Axis, sin, cos), Turned(f.E1, band.Axis, sin, cos),
                                          Turned(f.E2, band.Axis, sin, cos), Turned(f.E3, band.Axis, sin, cos));
                }
                break;
            default:
            {
                var ts = new double[lambdas.Length];
                for (int i = 0; i < ts.Length; i++)
                {
                    ts[i] = band.TOf(lambdas[i]);
                    OnPiece(ts[i], band.T0, band.T1, "a frame on its centerline");
                }
                var kernel = KernelFrames(band.Piece, ts);
                for (int i = 0; i < ts.Length; i++)
                {
                    if (lambdas[i] <= 0)
                    {
                        result[i] = band.Start;
                        continue;
                    }
                    var k = kernel[i];
                    var e1 = k.E1 * band.Cos + k.E2 * band.Sin;
                    var e2 = k.E2 * band.Cos - k.E1 * band.Sin;
                    result[i] = new Frame(k.Origin, e1, e2, k.E3);
                }
                break;
            }
        }
        return result;
    }

    /// <summary>
    /// How the frame moves on a band at λ, along v: σ, the centerline's speed (ds/dv), and its curvature's components along
    /// the frame's first two axes, κ₁ and κ₂, so that E1′ = −σκ₁T, E2′ = −σκ₂T, T′ = σ(κ₁E1 + κ₂E2) and C′ = σT.
    /// </summary>
    private static (double Sigma, double K1, double K2) Motion(CenterBand band, double lambda, Frame frame)
    {
        var t = band.TOf(lambda);
        double dt;
        if (band.Kind == BandKind.Arc)
        {
            var k = Math.Tan(band.Theta / 4);
            var s = 2 * lambda - 1;
            dt = (band.T1 - band.T0) / band.Theta * (4 * k / (1 + k * k * s * s));
        }
        else
            dt = band.T1 - band.T0;
        var (d1, d2) = (band.Piece.Curve.Derivative(t, 1), band.Piece.Curve.Derivative(t, 2));
        var speed = d1.Magnitude;
        var curvature = d1.Cross(d2).Cross(d1) / Math.Pow(speed, 4);
        // By length on any other curve: its speed along v is its length over its share of v
        var sigma = band.Kind == BandKind.Other ? band.Length / (band.V1 - band.V0) : speed * Math.Abs(dt) / (band.V1 - band.V0);
        return (sigma, curvature.Dot(frame.E1), curvature.Dot(frame.E2));
    }

    // ---- The loft in the centerline's frame ----

    /// <summary>
    /// A column taken into its sections' frames on the centerline (decision 3233): each section's curve (a tip's too) by
    /// its own frame, rigidly, and each end's derivative along the loft made the one the centerline allows (decision 3236).
    /// Along it the surface's speed down the tangent is set, σ(w − κ₁x − κ₂y), so a direction d asked at a pole is met
    /// with the multiple m of d whose tangent part is that: m·d_T = σ(w − κ·p). Square, d = T, and the row is nothing.
    /// For a tangent end, the derivative fitted to the faces at that speed (by <see cref="TangentField"/>) is taken in.
    /// </summary>
    private static Column LocalColumn(CenterlinePath path, Column column, IReadOnlyList<(int Section, SectionCondition End)> ends)
    {
        var count = column.Curves.Length;
        var local = new Column { B0 = column.B0, B1 = column.B1, Piece = column.Piece, TA = column.TA, TB = column.TB, Collapsed = column.Collapsed };
        local.Curves = new HCurve[count];
        for (int s = 0; s < count; s++)
        {
            var frame = path.Frames[s];
            var curve = column.Curves[s];
            local.Curves[s] = new HCurve(curve.Degree, [.. curve.Knots], [.. curve.Poles.Select(frame.In)]);
        }
        local.Derivatives = new H4[]?[count];
        foreach (var (s, end) in ends)
        {
            if (end is SectionCondition.Free)
                continue;
            var frame = path.Frames[s];
            var band = path.BandAt(path.V[s]);
            var (sigma, k1, k2) = Motion(band, band.LambdaAt(path.V[s]), frame);
            var poles = local.Curves[s].Poles;
            var row = new H4[poles.Length];
            // A tangent or tapered end's field, fitted at the centerline's pace in the world, taken into the frame
            if (end is SectionCondition.Tangent || Tapered(end))
            {
                var global = column.Derivatives[s]!;
                for (int i = 0; i < poles.Length; i++)
                {
                    var (l, g) = (poles[i], frame.In(global[i]));
                    row[i] = new H4(g.X - sigma * k1 * l.Z, g.Y - sigma * k2 * l.Z, 0, g.W);
                }
            }
            else if (!path.Tilted)
            {
                var direction = end is SectionCondition.Along along ? along.Direction.Normalized() : frame.E3;
                var (dx, dy, dz) = (direction.Dot(frame.E1), direction.Dot(frame.E2), direction.Dot(frame.E3));
                for (int i = 0; i < poles.Length; i++)
                {
                    var l = poles[i];
                    var m = sigma * (l.W - k1 * l.X - k2 * l.Y) / dz;
                    row[i] = new H4(m * dx - sigma * k1 * l.Z, m * dy - sigma * k2 * l.Z, 0, 0);
                }
            }
            else
            {
                // With a tilted section (decisions 3241 and 3243): Perpendicular along the section's normal; its z along the
                // loft is the tilt's blend's, a·x′ + b·y′ at the section, so the multiple m of d is that whose part along
                // the tangent, with it, is the centerline's pace: m·(d_T − a·d_x − b·d_y) = σ(w − κ·p − z·(a·κ₁ + b·κ₂))
                var (a, b) = (path.TiltA[s], path.TiltB[s]);
                var normal = new Vector3D(-a, -b, 1).Normalized();
                var (dx, dy, dz) = end is SectionCondition.Along along
                    ? (along.Direction.Normalized().Dot(frame.E1), along.Direction.Normalized().Dot(frame.E2), along.Direction.Normalized().Dot(frame.E3))
                    : (normal.X, normal.Y, normal.Z);
                for (int i = 0; i < poles.Length; i++)
                {
                    var l = poles[i];
                    var m = sigma * (l.W - k1 * l.X - k2 * l.Y - l.Z * (a * k1 + b * k2)) / (dz - a * dx - b * dy);
                    row[i] = new H4(m * dx - sigma * k1 * l.Z, m * dy - sigma * k2 * l.Z, 0, 0);
                }
            }
            local.Derivatives[s] = row;
        }
        return local;
    }

    /// <summary>
    /// The basis along a local loft with a tilted section (decision 3241): the loft's own raised by 3, each section a knot
    /// at most C1 (the hats' joins), every other knot as smooth as it was.
    /// </summary>
    private static LoftBasis TiltBasis(LoftBasis basis, double[] v, int count)
    {
        var degree = basis.Degree + 3;
        var (values, multiplicities) = basis.Distinct();
        var continuity = new SortedDictionary<double, int>();
        for (int a = 1; a + 1 < values.Length; a++)
            continuity[values[a]] = basis.Degree - multiplicities[a];
        // Each section's knot at its own v: a knot of the loft's within 1e-9 of it (an average of the sections' v that
        // falls on one, rounded its own way) is taken there, as a span of no width would leave the fold proof patches it
        // can't part (and the loft's surface moves by far less than rounding)
        for (int s = 1; s + 1 < count; s++)
        {
            var key = continuity.Keys.FirstOrDefault(x => Math.Abs(x - v[s]) <= KnotMerge, double.NaN);
            var c = 1;
            if (!double.IsNaN(key))
            {
                c = Math.Min(c, continuity[key]);
                continuity.Remove(key);
            }
            continuity[v[s]] = c;
        }
        var knots = new List<double>(Enumerable.Repeat(values[0], degree + 1));
        foreach (var (x, c) in continuity)
            knots.AddRange(Enumerable.Repeat(x, Math.Clamp(degree - c, 1, degree)));
        knots.AddRange(Enumerable.Repeat(values[^1], degree + 1));
        return new LoftBasis(degree, [.. knots]);
    }

    /// <summary>
    /// A local loft's z made the tilts' blend (decision 3241, T2): Z = Σ H_s(v)·(a_s·X + b_s·Y + R_s(u)), each section's
    /// plane z = a_s·x + b_s·y in its frame carried by its <see cref="Hat"/> (1 there, none at its neighbors, no slope at
    /// any), R_s the section's own z off that plane (its flatness, within the edges' tolerance), so the loft passes through
    /// every section exactly, every iso-curve lies in a plane through the centerline, and the spans between two square
    /// sections are square. X, Y and W are the loft's own; interpolated at Greville's points of
    /// <see cref="TiltBasis"/>, which holds them exactly.
    /// </summary>
    private static H4[,] TiltField(CenterlinePath path, H4[,] grid, LoftBasis basis, LoftBasis made, HCurve[] curves, double[] v, int count)
    {
        var sites = made.Greville();
        var lu = LoftLu.Of([.. sites.Select(x => made.Row(x, 0))])
            ?? throw Refusal(ModelingDiagnostics.LoftFailed, "The loft's tilt along its centerline couldn't be blended: its interpolation is singular.", [], path.Given);
        var (across, along) = (grid.GetLength(0), grid.GetLength(1));
        var hats = sites.Select(x => Enumerable.Range(0, count).Select(s => Hat(x, s, v, count)).ToArray()).ToArray();
        var result = new H4[across, sites.Length];
        var row = new H4[along];
        var rhs = new H4[sites.Length];
        for (int i = 0; i < across; i++)
        {
            for (int m = 0; m < along; m++)
                row[m] = grid[i, m];
            for (int j = 0; j < sites.Length; j++)
            {
                var h = basis.Evaluate(row, sites[j]);
                var z = 0.0;
                for (int s = 0; s < count; s++)
                {
                    if (hats[j][s] == 0)
                        continue;
                    var (a, b) = (path.TiltA[s], path.TiltB[s]);
                    var own = curves[s].Poles[i];
                    z += hats[j][s] * (a * h.X + b * h.Y + own.Z - a * own.X - b * own.Y);
                }
                rhs[j] = h with { Z = z };
            }
            var solved = lu.Solve(rhs);
            for (int j = 0; j < sites.Length; j++)
                result[i, j] = solved[j];
        }
        return result;
    }

    /// <summary>
    /// The speed a tangent end leaves its section at along a centerline, for <see cref="TangentField"/>: at a point p, along
    /// d, the multiple of d whose part along the tangent is the centerline's, σ(1 − κ·p)/d_T (decision 3236).
    /// </summary>
    private static Func<Point3D, Vector3D, double> CenterlineSpeed(CenterlinePath path, int s)
    {
        var frame = path.Frames[s];
        var band = path.BandAt(path.V[s]);
        var (sigma, k1, k2) = Motion(band, band.LambdaAt(path.V[s]), frame);
        if (path.Tilted)
        {
            // At a tilted section, the multiple whose part along the tangent, with the tilt's blend's z′, is the pace
            // (decision 3243; LocalColumn)
            var (a, b) = (path.TiltA[s], path.TiltB[s]);
            return (p, d) =>
            {
                var (x, y, z) = frame.Of(p);
                var u = d.Normalized();
                var (dx, dy, dz) = (u.Dot(frame.E1), u.Dot(frame.E2), u.Dot(frame.E3));
                return sigma * (1 - k1 * x - k2 * y - z * (a * k1 + b * k2)) / (dz - a * dx - b * dy);
            };
        }
        return (p, d) =>
        {
            var (x, y, _) = frame.Of(p);
            return sigma * (1 - k1 * x - k2 * y) / d.Normalized().Dot(frame.E3);
        };
    }

    // ---- The bend ----

    /// <summary>
    /// The loft's reach from the centerline against its curvature (decision 3235): on each stretch of a band that bends,
    /// κ₁x + κ₂y is bounded over the local loft there and is under 1, proved; else the loft's own points there reach 1,
    /// found, and refused; else the stretch is halved. The bound is directional (review 1, S1): the largest curvature there
    /// (exact on arcs, the kernel's on other curves) times the most, over the local loft's Bézier poles there, of their
    /// reach towards the center of curvature, ĉ·q, widened by the spread of the curvature's direction over the stretch,
    /// s·|q| with s = 2·sin(φ/2): none on an arc, whose curvature is fixed in its frame; elsewhere φ is
    /// <see cref="TorsionTurn"/>'s bound on how far the direction turns from the stretch's middle (∫|τ| ds; none on a
    /// planar curve whose curvature keeps one sign), and where that isn't bounded, or is past a half turn, s = 2, the full
    /// reach; never more than κ·|q|. A patch whose bound doesn't settle is halved
    /// across, up to <see cref="MostBendCuts"/> times, since the hull of a section's rational poles reaches past it (a
    /// circle's by up to √2 of its radius). A stretch still unsettled after <see cref="BendDepth"/> halvings is refused as
    /// unproved. The largest κ·p met at the middles is the report's tightest.
    /// </summary>
    private static void ProveBend(CenterlinePath path, IReadOnlyList<(H4[,] Grid, LoftBasis U)> local, LoftBasis vBasis, IReadOnlyList<Shape> given)
    {
        var p = vBasis.Degree;
        // The Bézier poles of a row on a stretch within one span, from its values at p + 1 points (the Bernstein matrix's
        // inverse, made once)
        var bernstein = new double[p + 1][];
        for (int j = 0; j <= p; j++)
        {
            var tau = p == 0 ? 0 : (double)j / p;
            bernstein[j] = new double[p + 1];
            for (int r = 0; r <= p; r++)
                bernstein[j][r] = Binomial(p, r) * Math.Pow(tau, r) * Math.Pow(1 - tau, p - r);
        }
        var lu = LoftLu.Of(bernstein)!;
        // The local loft over a stretch as Bézier patches, a patch to each span across
        List<Patch> PatchesOn(double a, double b)
        {
            var result = new List<Patch>();
            var bezier = new LoftBasis(p, [.. Enumerable.Repeat(a, p + 1), .. Enumerable.Repeat(b, p + 1)]);
            var values = new H4[p + 1];
            foreach (var (grid, u) in local)
            {
                var (across, along) = (grid.GetLength(0), grid.GetLength(1));
                var poles = new H4[across, p + 1];
                var row = new H4[along];
                for (int i = 0; i < across; i++)
                {
                    for (int m = 0; m < along; m++)
                        row[m] = grid[i, m];
                    for (int j = 0; j <= p; j++)
                        values[j] = vBasis.Evaluate(row, a + (b - a) * (p == 0 ? 0 : (double)j / p));
                    var solved = lu.Solve(values);
                    for (int j = 0; j <= p; j++)
                        poles[i, j] = solved[j];
                }
                result.AddRange(BezierPatches(poles, u, bezier, 0));
            }
            return result;
        }
        // The curvature over a stretch: the largest, the direction towards its center in the frame, and the spread s
        (double Kappa, double Cx, double Cy, double Spread) Curving(CenterBand band, double a, double b)
        {
            if (band.Kind == BandKind.Line)
                return (0, 1, 0, 0);
            if (band.Kind == BandKind.Arc)
            {
                var frame = FramesAt(band, [0.5])[0];
                var (_, k1, k2) = Motion(band, 0.5, frame);
                var size = Math.Sqrt(k1 * k1 + k2 * k2);
                return (1 / band.Radius, k1 / size, k2 / size, 0);
            }
            // Elsewhere about the direction at the middle, which turns about the tangent in the frame by at most the
            // torsion's integral over the stretch (review 2, S1′); where that isn't bounded, every way
            var kappa = LargestCurvature(band.Piece, band.TOf(band.LambdaAt(a)), band.TOf(band.LambdaAt(b)));
            var lambda = band.LambdaAt((a + b) / 2);
            var (_, m1, m2) = Motion(band, lambda, FramesAt(band, [lambda])[0]);
            var length = Math.Sqrt(m1 * m1 + m2 * m2);
            var turn = TorsionTurn(band.Piece, band.TOf(band.LambdaAt(a)), band.TOf(band.LambdaAt(b)));
            if (!(length > 0) || !(turn < Math.PI))
                return (kappa, 1, 0, 2);
            return (kappa, m1 / length, m2 / length, 2 * Math.Sin(turn / 2));
        }
        // The most of ĉ·q + s·|q| over a patch's poles (never more than |q|), or infinite where a weight isn't positive
        static double Toward(Patch patch, double cx, double cy, double spread)
        {
            var most = 0.0;
            foreach (var h in patch.Poles)
            {
                if (!(h.W > 0))
                    return double.PositiveInfinity;
                var (x, y) = (h.X / h.W, h.Y / h.W);
                var reach = Math.Sqrt(x * x + y * y);
                most = Math.Max(most, Math.Min(reach, cx * x + cy * y + spread * reach));
            }
            return most;
        }
        // κ·p on the local loft's points at v, the most
        (double Ratio, Point3D At) Actual(CenterBand band, double v)
        {
            var lambda = band.LambdaAt(v);
            var frame = FramesAt(band, [lambda])[0];
            var (_, k1, k2) = Motion(band, lambda, frame);
            var most = 0.0;
            foreach (var (grid, u) in local)
            {
                var across = new H4[grid.GetLength(0)];
                var row = new H4[grid.GetLength(1)];
                for (int i = 0; i < across.Length; i++)
                {
                    for (int m = 0; m < row.Length; m++)
                        row[m] = grid[i, m];
                    across[i] = vBasis.Evaluate(row, v);
                }
                var (values, _) = u.Distinct();
                for (int a = 0; a + 1 < values.Length; a++)
                    for (int n = 0; n <= 8; n++)
                    {
                        var h = u.Evaluate(across, values[a] + (values[a + 1] - values[a]) * n / 8);
                        most = Math.Max(most, (k1 * h.X + k2 * h.Y) / h.W);
                    }
            }
            return (most, frame.Origin);
        }
        // With a tilted section, the loft's pace along the tangent, σ(1 − κ·p) + z′, at the local loft's points at v: the
        // least (decision 3242)
        (double Speed, Point3D At) Forward(CenterBand band, double v)
        {
            var lambda = band.LambdaAt(v);
            var frame = FramesAt(band, [lambda])[0];
            var (sigma, k1, k2) = Motion(band, lambda, frame);
            var least = (Speed: double.MaxValue, At: frame.Origin);
            foreach (var (grid, u) in local)
            {
                var (at, slope) = (new H4[grid.GetLength(0)], new H4[grid.GetLength(0)]);
                var row = new H4[grid.GetLength(1)];
                for (int i = 0; i < at.Length; i++)
                {
                    for (int m = 0; m < row.Length; m++)
                        row[m] = grid[i, m];
                    (at[i], slope[i]) = (vBasis.Evaluate(row, v), vBasis.Evaluate(row, v, 1));
                }
                var (values, _) = u.Distinct();
                for (int a = 0; a + 1 < values.Length; a++)
                    for (int n = 0; n <= 8; n++)
                    {
                        var x = values[a] + (values[a + 1] - values[a]) * n / 8;
                        var (h, d) = (u.Evaluate(at, x), u.Evaluate(slope, x));
                        var speed = sigma * (1 - (k1 * h.X + k2 * h.Y) / h.W) + (d.Z * h.W - h.Z * d.W) / (h.W * h.W);
                        if (speed < least.Speed)
                            least = (speed, frame.Out(h).Point);
                    }
            }
            return least;
        }
        // A lower bound on z′ over a patch: (Z′W − ZW′)/W², its numerator's Bernstein coefficients (degrees 2P by 2Q − 1)
        // exact from the patch's poles, over the weights' least or largest square
        static double LeastSlope(Patch patch)
        {
            var (p, q) = (patch.P, patch.Q);
            if (q < 1)
                return 0;
            var poles = patch.Poles;
            double wLeast = double.MaxValue, wMost = 0;
            foreach (var h in poles)
                (wLeast, wMost) = (Math.Min(wLeast, h.W), Math.Max(wMost, h.W));
            if (!(wLeast > 0))
                return double.NegativeInfinity;
            var least = double.MaxValue;
            for (int i = 0; i <= 2 * p; i++)
                for (int j = 0; j <= 2 * q - 1; j++)
                {
                    var c = 0.0;
                    for (int i1 = Math.Max(0, i - p); i1 <= Math.Min(p, i); i1++)
                        for (int j1 = Math.Max(0, j - q); j1 <= Math.Min(q - 1, j); j1++)
                        {
                            var (i2, j2) = (i - i1, j - j1);
                            var zv = q * (poles[i1, j1 + 1].Z - poles[i1, j1].Z);
                            var wv = q * (poles[i1, j1 + 1].W - poles[i1, j1].W);
                            var weight = Binomial(p, i1) * Binomial(p, i2) / Binomial(2 * p, i) * (Binomial(q - 1, j1) * Binomial(q, j2) / Binomial(2 * q - 1, j));
                            c += weight * (zv * poles[i2, j2].W - poles[i2, j2].Z * wv);
                        }
                    least = Math.Min(least, c);
                }
            least /= patch.V1 - patch.V0;
            return least < 0 ? least / (wLeast * wLeast) : least / (wMost * wMost);
        }
        // The least of σ over a stretch: at its ends (on an arc it is least where its rational parameter is furthest from
        // the middle), else constant
        double LeastPace(CenterBand band, double a, double b) =>
            new[] { a, b, (a + b) / 2 }.Min(x => Motion(band, band.LambdaAt(x), FramesAt(band, [band.LambdaAt(x)])[0]).Sigma) * (1 - 1e-12);
        var (knots, _) = vBasis.Distinct();
        foreach (var band in path.Bands)
        {
            if (band.Kind == BandKind.Line && !path.Tilted)
                continue;
            var stops = new List<double> { band.V0 };
            stops.AddRange(knots.Where(x => x > band.V0 && x < band.V1));
            stops.Add(band.V1);
            var stack = new Stack<(double A, double B, int Depth)>();
            for (int i = stops.Count - 2; i >= 0; i--)
                stack.Push((stops[i], stops[i + 1], 0));
            while (stack.Count > 0)
            {
                var (a, b, depth) = stack.Pop();
                var (kappa, cx, cy, spread) = Curving(band, a, b);
                var pace = path.Tilted ? LeastPace(band, a, b) : 0;
                (double Speed, Point3D At) slowest = (double.MaxValue, default);
                // The loft's own κ·p at nine points of the stretch and at three of each span of the centerline's curve
                // there, the most (review 2, N12: the report's tightest, so a bend between the nine is met)
                (double Ratio, Point3D At) middle = (double.MinValue, default);
                var places = new List<double>();
                for (int n = 0; n <= 8; n++)
                    places.Add(a + (b - a) * n / 8);
                if (band.Kind == BandKind.Other && (band.Piece.Basis is TrimmedCurve3D cut ? cut.BasisCurve : band.Piece.Basis) is BSplineCurve3D curve)
                {
                    var (ta, tb) = (band.TOf(band.LambdaAt(a)), band.TOf(band.LambdaAt(b)));
                    var (tlo, thi) = (Math.Min(ta, tb), Math.Max(ta, tb));
                    var spans = new List<double> { tlo };
                    spans.AddRange(curve.Knots.Where(x => x > tlo && x < thi).Order());
                    spans.Add(thi);
                    for (int c = 0; c + 1 < spans.Count && spans.Count > 2; c++)
                        foreach (var f in new[] { 0.25, 0.5, 0.75 })
                            places.Add(band.VOf(band.LambdaOf(spans[c] + (spans[c + 1] - spans[c]) * f)));
                }
                foreach (var v in places)
                {
                    if (path.Tilted && Forward(band, v) is var forward && forward.Speed < slowest.Speed)
                        slowest = forward;
                    var actual = Actual(band, v);
                    if (actual.Ratio > middle.Ratio)
                        middle = actual;
                    if (actual.Ratio > path.TightestRatio)
                    {
                        path.TightestRatio = actual.Ratio;
                        var at = band.Piece.Curve.Derivative(band.TOf(band.LambdaAt(v)), 1);
                        var at2 = band.Piece.Curve.Derivative(band.TOf(band.LambdaAt(v)), 2);
                        path.TightestRadius = Math.Pow(at.Magnitude, 3) / Math.Max(at.Cross(at2).Magnitude, double.Epsilon);
                        path.TightestPoint = actual.At;
                    }
                }
                // Each patch, halved across where its bound doesn't settle
                var reach = 0.0;
                var settled = true;
                var backwards = false;
                var pieces = new Stack<(Patch Patch, int Cuts)>();
                foreach (var patch in PatchesOn(a, b))
                    pieces.Push((patch, 0));
                while (pieces.Count > 0)
                {
                    var (patch, cuts) = pieces.Pop();
                    var toward = Toward(patch, cx, cy, spread);
                    // With a tilted section, the pace forward along the tangent too (decision 3242)
                    var forward = !path.Tilted || pace * (1 - kappa * toward) + LeastSlope(patch) > 0;
                    if (kappa * toward < 1 && forward)
                    {
                        reach = Math.Max(reach, toward);
                        continue;
                    }
                    backwards |= kappa * toward < 1;
                    if (cuts >= MostBendCuts || double.IsInfinity(toward))
                    {
                        (reach, settled) = (Math.Max(reach, toward), false);
                        break;
                    }
                    var (low, high) = patch.Split(true);
                    pieces.Push((high, cuts + 1));
                    pieces.Push((low, cuts + 1));
                }
                if (settled)
                    continue;
                // Running back along the centerline: found where the loft's own pace isn't forward, else unproved at the depth
                if (path.Tilted && (slowest.Speed <= 0 || (depth >= BendDepth && backwards && middle.Ratio < 1)))
                {
                    var found = slowest.Speed <= 0;
                    var q = slowest.At;
                    var v = (a + b) / 2;
                    var s = Enumerable.Range(0, path.V.Length).Where(x => path.Tilts[x] > SquareTilt).MinBy(x => Math.Abs(path.V[x] - v));
                    throw Refusal(ModelingDiagnostics.LoftSectionNotSquare, found
                            ? string.Create(CultureInfo.InvariantCulture, $"Section {s + 1} is tilted {path.Tilts[s] * 180 / Math.PI:G3}° from square to the centerline, so far that the loft between it and its neighbor runs back along the centerline near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}), and would fold there. Tilt the section less, or move its neighbor further along.")
                            : string.Create(CultureInfo.InvariantCulture, $"Section {s + 1} is tilted {path.Tilts[s] * 180 / Math.PI:G3}° from square to the centerline, and the loft between it and its neighbor couldn't be shown to run on along the centerline near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}), so it may fold there. Tilt the section less, or move its neighbor further along."),
                        [("section", s), ("tilt", path.Tilts[s]), ("found", found ? 1 : 0), ("x", q.X), ("y", q.Y), ("z", q.Z)], [path.Given, .. given]);
                }
                if (middle.Ratio >= 1 || depth >= BendDepth)
                {
                    var found = middle.Ratio >= 1;
                    var radius = 1 / Math.Max(kappa, double.Epsilon);
                    var q = middle.At;
                    var ratio = found ? middle.Ratio : kappa * reach;
                    var message = found
                        ? string.Create(CultureInfo.InvariantCulture, $"The loft reaches past the centerline's center of curvature near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}): it reaches {ratio:G3} of the bend's radius ({radius:G6} mm) towards it, so it would fold back through itself there. Ease the bend, or bring the sections in towards the centerline there.")
                        : string.Create(CultureInfo.InvariantCulture, $"The loft couldn't be shown not to reach past the centerline's center of curvature near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}): it may reach {ratio:G3} of the bend's radius ({radius:G6} mm) towards it, so it may fold back through itself there. Ease the bend, or bring the sections in towards the centerline there.");
                    throw Refusal(ModelingDiagnostics.LoftCenterlineTooTight, message,
                        [("ratio", ratio), ("radius", radius), ("extent", reach), ("x", q.X), ("y", q.Y), ("z", q.Z)], [path.Given, .. given]);
                }
                var half = (a + b) / 2;
                stack.Push((half, b, depth + 1));
                stack.Push((a, half, depth + 1));
            }
        }
    }

    /// <summary>
    /// A bound on how far the curvature's direction turns about the tangent, in the rotation-minimizing frame, between two
    /// parameters of a piece (review 2, S1′): it turns at the torsion's rate, so by at most ∫|τ| ds, and
    /// |τ| = |(r′×r″)·r‴| / |r′×r″|² ≤ |r‴| / |r′×r″|. On each span of a polynomial curve (a B-spline's or a Bézier's,
    /// not rational), the curve's Bézier poles there (from its points, by the Bernstein matrix's inverse) bound |r′| and
    /// |r‴| by their differences' largest, and |r′×r″| from below by its own Bézier coefficients' least along its
    /// direction at the middle (the cross product of two Béziers is one, its coefficients exact). A planar piece has no
    /// torsion (review 3, S8), so its curvature's direction turns only by flipping where the curvature passes through
    /// none: a conic never does, so none; a B-spline or Bézier, rational or not, whose poles lie in a plane, none where
    /// <see cref="PlanarTurn"/> finds its curvature one sign through the stretch. Infinite where it can't be bounded: a
    /// rational curve out of a plane or another curve, or a span where r′×r″ may vanish (no curvature, so no direction).
    /// </summary>
    private static double TorsionTurn(Piece piece, double ta, double tb)
    {
        var basis = piece.Basis is TrimmedCurve3D trimmed ? trimmed.BasisCurve : piece.Basis;
        if (basis is ConicCurve3D)
            return 0;
        int p;
        IReadOnlyList<double> knots;
        IReadOnlyList<Point3D> controls;
        IReadOnlyList<double> weights;
        double[] sequence;
        bool rational;
        switch (basis)
        {
            case BSplineCurve3D spline:
                (p, knots, controls, weights, rational) = (spline.Degree, spline.Knots, spline.ControlPoints, spline.Weights, spline.IsRational);
                sequence = spline.IsPeriodic ? [] : [.. spline.KnotSequence];
                break;
            case BezierCurve3D bezier:
                (p, knots, controls, weights, rational) = (bezier.Degree, [], bezier.ControlPoints, bezier.Weights, bezier.IsRational);
                sequence = [.. Enumerable.Repeat(0.0, bezier.Degree + 1), .. Enumerable.Repeat(1.0, bezier.Degree + 1)];
                break;
            default:
                return double.PositiveInfinity;
        }
        if (p < 2)
            return double.PositiveInfinity;
        var (lo, hi) = (Math.Min(ta, tb), Math.Max(ta, tb));
        var cuts = new List<double> { lo };
        cuts.AddRange(knots.Where(x => x > lo && x < hi).Order());
        cuts.Add(hi);
        if (sequence.Length > 0 && PlaneOf(controls) is { } plane && weights.All(w => w > 0))
            return PlanarTurn(controls, weights, sequence, p, cuts, plane);
        if (rational)
            return double.PositiveInfinity;
        if (p == 2)
            return 0;
        var bernstein = new double[p + 1][];
        for (int j = 0; j <= p; j++)
        {
            bernstein[j] = new double[p + 1];
            for (int r = 0; r <= p; r++)
                bernstein[j][r] = Binomial(p, r) * Math.Pow((double)j / p, r) * Math.Pow(1 - (double)j / p, p - r);
        }
        var lu = LoftLu.Of(bernstein)!;
        static Vector3D[] Differences(Vector3D[] poles, int degree)
        {
            var result = new Vector3D[poles.Length - 1];
            for (int i = 0; i < result.Length; i++)
                result[i] = (poles[i + 1] - poles[i]) * degree;
            return result;
        }
        var n = 2 * p - 3;
        var turn = 0.0;
        var values = new H4[p + 1];
        for (int c = 0; c + 1 < cuts.Count; c++)
        {
            var (t0, t1) = (cuts[c], cuts[c + 1]);
            if (!(t1 > t0))
                continue;
            for (int j = 0; j <= p; j++)
                values[j] = H4.Of(piece.At(t0 + (t1 - t0) * j / p), 1);
            var poles = lu.Solve(values).Select(h => new Vector3D(h.X, h.Y, h.Z)).ToArray();
            var d1 = Differences(poles, p);
            var d2 = Differences(d1, p - 1);
            var d3 = Differences(d2, p - 2);
            var (most1, most3) = (d1.Max(x => x.Magnitude), d3.Max(x => x.Magnitude));
            if (most3 == 0)
                continue;
            var cross = new Vector3D[n + 1];
            for (int i = 0; i < d1.Length; i++)
                for (int j = 0; j < d2.Length; j++)
                    cross[i + j] += d1[i].Cross(d2[j]) * (Binomial(p - 1, i) * Binomial(p - 2, j) / Binomial(n, i + j));
            var middle = default(Vector3D);
            for (int k = 0; k <= n; k++)
                middle += cross[k] * (Binomial(n, k) / Math.Pow(2, n));
            if (!(middle.Magnitude > 0))
                return double.PositiveInfinity;
            var axis = middle.Normalized();
            var least = cross.Min(x => x.Dot(axis));
            if (!(least > 0))
                return double.PositiveInfinity;
            turn += most3 * most1 / least;
        }
        return turn;
    }

    /// <summary>
    /// The plane a B-spline's or Bézier's poles lie in, within rounding (1e-12 of their extent), as a point and two axes;
    /// none where they don't, or lie on a line. With positive weights the curve lies in the poles' hull, so in that plane.
    /// </summary>
    private static (Point3D Origin, Vector3D E1, Vector3D E2)? PlaneOf(IReadOnlyList<Point3D> poles)
    {
        var origin = poles[0];
        var far = poles.MaxBy(x => x.DistanceTo(origin));
        var size = far.DistanceTo(origin);
        if (!(size > 0))
            return null;
        var e1 = (far - origin).Normalized();
        var normal = poles.Select(x => e1.Cross(x - origin)).MaxBy(c => c.Magnitude);
        if (!(normal.Magnitude > 1e-9 * size))
            return null;
        normal = normal.Normalized();
        return poles.All(x => Math.Abs((x - origin).Dot(normal)) <= 1e-12 * size) ? (origin, e1, normal.Cross(e1)) : null;
    }

    /// <summary>
    /// The turn of a planar B-spline's or Bézier's curvature direction over a stretch (review 3, S8): none where its
    /// curvature keeps one sign through the stretch, else infinite. In the plane, with the homogeneous point P = (w·x, w·y,
    /// w), det[P, P′, P″] = w³ (r′×r″)·n, so with positive weights its sign is the curvature's. On each span it is a
    /// polynomial, its Bernstein coefficients (of degree 3p − 3) exact from the span's homogeneous Bézier poles (from its
    /// values at p + 1 points, by the Bernstein matrix's inverse); every coefficient over all the stretch's spans must have
    /// one sign, past a billionth of the largest (so rounding in the poles can't hide a dip through none).
    /// </summary>
    private static double PlanarTurn(IReadOnlyList<Point3D> controls, IReadOnlyList<double> weights, double[] sequence, int p, List<double> cuts,
                                     (Point3D Origin, Vector3D E1, Vector3D E2) plane)
    {
        var whole = new LoftBasis(p, sequence);
        var homogeneous = controls.Select((x, i) => H4.Of(x, weights[i])).ToArray();
        var bernstein = new double[p + 1][];
        for (int j = 0; j <= p; j++)
        {
            bernstein[j] = new double[p + 1];
            for (int r = 0; r <= p; r++)
                bernstein[j][r] = Binomial(p, r) * Math.Pow((double)j / p, r) * Math.Pow(1 - (double)j / p, p - r);
        }
        var lu = LoftLu.Of(bernstein)!;
        var n = 3 * p - 3;
        var values = new H4[p + 1];
        var sign = 0;
        for (int c = 0; c + 1 < cuts.Count; c++)
        {
            var (t0, t1) = (cuts[c], cuts[c + 1]);
            if (!(t1 > t0))
                continue;
            for (int j = 0; j <= p; j++)
                values[j] = whole.Evaluate(homogeneous, t0 + (t1 - t0) * j / p);
            // In the plane's coordinates, homogeneous: (w·x, w·y, w)
            var a = lu.Solve(values).Select(h =>
            {
                var d = new Vector3D(h.X - h.W * plane.Origin.X, h.Y - h.W * plane.Origin.Y, h.Z - h.W * plane.Origin.Z);
                return new Vector3D(d.Dot(plane.E1), d.Dot(plane.E2), h.W);
            }).ToArray();
            var b = new Vector3D[p];
            for (int i = 0; i < p; i++)
                b[i] = (a[i + 1] - a[i]) * p;
            var e = new Vector3D[p - 1];
            for (int i = 0; i + 1 < p; i++)
                e[i] = (b[i + 1] - b[i]) * (p - 1);
            var coefficients = new double[n + 1];
            for (int i = 0; i <= p; i++)
                for (int j = 0; j < p; j++)
                    for (int k = 0; k < p - 1; k++)
                        coefficients[i + j + k] += a[i].Dot(b[j].Cross(e[k])) * (Binomial(p, i) * Binomial(p - 1, j) * Binomial(p - 2, k) / Binomial(n, i + j + k));
            var largest = coefficients.Max(Math.Abs);
            if (!(largest > 0))
                return double.PositiveInfinity;
            foreach (var x in coefficients)
            {
                var s = x > 1e-9 * largest ? 1 : x < -1e-9 * largest ? -1 : 0;
                if (s == 0 || (sign != 0 && s != sign))
                    return double.PositiveInfinity;
                sign = s;
            }
        }
        return 0;
    }

    // The kernel's largest curvature between two parameters; on a stretch too short for it to split (under 1e-9 of the
    // parameter), the larger of its ends' own, a millionth over
    private static double LargestCurvature(Piece piece, double ta, double tb)
    {
        if (Math.Abs(tb - ta) > 1e-9 * Math.Max(1, Math.Abs(ta)))
            return piece.Curve.LargestCurvature(ta, tb);
        double At(double t)
        {
            var (d1, d2) = (piece.Curve.Derivative(t, 1), piece.Curve.Derivative(t, 2));
            return d1.Cross(d2).Magnitude / Math.Pow(d1.Magnitude, 3);
        }
        return Math.Max(At(ta), At(tb)) * (1 + 1e-6);
    }

    private static double Binomial(int n, int k)
    {
        double r = 1;
        for (int i = 1; i <= k; i++)
            r = r * (n - k + i) / i;
        return r;
    }

    /// <summary>
    /// The loft carried along its centerline (decision 3233): each pole row of each local grid, as a function of v, taken
    /// out of the frame there, ω(λ)·F(v).Out(L(v)), and made a spline on one basis shared by every column, band by band,
    /// the bands joined C0 (the faces are cut there). On a line the row is of the local degree plus one (plus none where its
    /// weights are constant), on an arc plus two, so interpolating at Greville's points in the space whose knots are the
    /// local ones raised to that degree's continuity gives it exactly. Elsewhere it is fitted at degree
    /// <see cref="CenterlineFitDegree"/>, through the sections exactly and with the ends' derivatives where they have
    /// conditions, its spans halved until the bound on its distance from the row as defined is within the tolerance at
    /// every sample. Returns the basis, each grid's poles, the largest bound met, and whether any band was fitted.
    /// </summary>
    private static (LoftBasis Basis, H4[][,] Grids) Bend(CenterlinePath path, IReadOnlyList<H4[,]> grids, LoftBasis local,
                                                          bool startConditioned, bool endConditioned)
    {
        var p = local.Degree;
        var rows = new List<H4[]>();
        foreach (var grid in grids)
            for (int i = 0; i < grid.GetLength(0); i++)
            {
                var row = new H4[grid.GetLength(1)];
                for (int m = 0; m < row.Length; m++)
                    row[m] = grid[i, m];
                rows.Add(row);
            }
        var rational = rows.Any(r => r.Any(h => h.W != r[0].W));
        var degree = path.Bands.Max(b => b.Kind switch
        {
            BandKind.Line => rational ? p + 1 : p,
            BandKind.Arc => p + 2,
            _ => Math.Max(p, CenterlineFitDegree),
        });
        var (values, multiplicities) = local.Distinct();
        var deviation = 0.0;
        var fitted = false;
        var tolerance = path.Tolerance - path.RailShare;
        var bandPoles = new List<H4[][]>();
        var bandKnots = new List<List<double>>();
        foreach (var band in path.Bands)
        {
            var exact = band.Kind != BandKind.Other;
            fitted |= !exact;
            // The local knots within the band: one within rounding of its end is the band's end (a section there, whose v
            // and the band's are each rounded their own way), where the bands are joined C0 anyway (review 1, S4)
            var inner = new List<double>();
            for (int a = 0; a < values.Length; a++)
                if (values[a] > band.V0 + 1e-9 && values[a] < band.V1 - 1e-9)
                    for (int n = 0; n < Math.Min(degree, multiplicities[a] + degree - p); n++)
                        inner.Add(values[a]);
            // The sections strictly within a fitted band, interpolated exactly
            var through = exact ? [] : path.V.Where(x => x > band.V0 + 1e-9 && x < band.V1 - 1e-9).ToList();
            var (derivativeStart, derivativeEnd) = (!exact && startConditioned && band.V0 == 0, !exact && endConditioned && band.V1 == 1);
            if (!exact)
            {
                // Enough spans that every section has a site of its own, and an end's derivative a pole of its own
                var spans = Math.Max(2, through.Count + 2);
                var knotted = new List<double>(inner);
                // (one within rounding of a local knot is that knot: a rail's stretch ends there, each rounded its own way)
                for (int c = 1; c < spans; c++)
                {
                    var x = band.V0 + (band.V1 - band.V0) * c / spans;
                    if (!inner.Any(k => Math.Abs(k - x) <= KnotMerge))
                        knotted.Add(x);
                }
                inner = [.. knotted.Order()];
            }
            // The band's fit's work (MostFitWork), its own: the centerline's derivatives it evaluates, each by its degree's
            // cost, and its interpolations' LU and solves
            var work = 0.0;
            var weight = 36 + Math.Pow(1 + ((band.Piece.Basis is TrimmedCurve3D cut ? cut.BasisCurve : band.Piece.Basis) switch
            {
                BSplineCurve3D s => s.Degree,
                BezierCurve3D z => z.Degree,
                _ => 3,
            }), 2);
            for (int round = 0; ; round++)
            {
                var basis = new LoftBasis(degree, [.. Enumerable.Repeat(band.V0, degree + 1), .. inner, .. Enumerable.Repeat(band.V1, degree + 1)]);
                var sites = basis.Greville();
                var orders = new int[sites.Length];
                var clash = false;
                if (!exact)
                {
                    var taken = new bool[sites.Length];
                    taken[0] = taken[^1] = true;
                    if (derivativeStart)
                        (orders[1], sites[1], taken[1]) = (1, band.V0, true);
                    if (derivativeEnd)
                        (orders[^2], sites[^2], taken[^2]) = (1, band.V1, true);
                    foreach (var x in through)
                    {
                        var nearest = -1;
                        for (int i = 0; i < sites.Length; i++)
                            if (!taken[i] && (nearest < 0 || Math.Abs(sites[i] - x) < Math.Abs(sites[nearest] - x)))
                                nearest = i;
                        if (nearest < 0)
                        {
                            clash = true;
                            break;
                        }
                        (sites[nearest], taken[nearest]) = (x, true);
                    }
                }
                var evaluated = band.Piece.Evaluations;
                work += (double)sites.Length * sites.Length * (rows.Count + 1);
                var lu = clash ? null : LoftLu.Of([.. sites.Select((x, i) => basis.Row(x, orders[i]))]);
                if (lu is null)
                {
                    if (exact || inner.Count > MostFitSpans)
                        throw Refusal(ModelingDiagnostics.LoftInexact, "The loft couldn't be carried along its centerline: its interpolation there is singular.", [], path.Given);
                    inner = HalvedSpans(inner, band, degree, null);
                    continue;
                }
                var targets = Targets(path, band, rows, local, sites, orders);
                var poles = new H4[rows.Count][];
                var rhs = new H4[sites.Length];
                for (int r = 0; r < rows.Count; r++)
                {
                    for (int i = 0; i < sites.Length; i++)
                        rhs[i] = targets[i][r];
                    poles[r] = lu.Solve(rhs);
                    // Its ends the rows' own, as made
                    (poles[r][0], poles[r][^1]) = (targets[0][r], targets[^1][r]);
                }
                // The bound at samples within each span: the poles' homogeneous misses about the frame's origin, over the
                // smallest weight
                var (distinct, _) = basis.Distinct();
                var worst = new double[distinct.Length - 1];
                var samples = new List<double>();
                for (int a = 0; a + 1 < distinct.Length; a++)
                    for (int n = 0; n < degree + 3; n++)
                        samples.Add(distinct[a] + (distinct[a + 1] - distinct[a]) * (n + 0.5) / (degree + 3));
                var sampleTargets = Targets(path, band, rows, local, [.. samples], new int[samples.Count]);
                var sampleFrames = FramesAt(band, [.. samples.Select(band.LambdaAt)]);
                var spent = band.Piece.Evaluations - evaluated;
                work += weight * spent;
                var largest = 0.0;
                // The bound at one place: the poles' homogeneous misses about the frame's origin, over the smallest weight
                double BoundAt(H4[] targets, Point3D origin, double x)
                {
                    double miss = 0, missW = 0, reach = 0, least = double.MaxValue;
                    for (int r = 0; r < rows.Count; r++)
                    {
                        var target = targets[r];
                        var made = basis.Evaluate(poles[r], x);
                        var d = made - target;
                        miss = Math.Max(miss, new Vector3D(d.X - origin.X * d.W, d.Y - origin.Y * d.W, d.Z - origin.Z * d.W).Magnitude);
                        missW = Math.Max(missW, Math.Abs(d.W));
                        reach = Math.Max(reach, target.Point.DistanceTo(origin));
                        least = Math.Min(least, made.W);
                    }
                    return least > 0 ? (miss + reach * missW) / least : double.PositiveInfinity;
                }
                var bounds = new double[samples.Count];
                // What the measure rounds with (decision 98701): the loft's points' magnitude, its targets' here
                foreach (var row in sampleTargets)
                    foreach (var target in row)
                        if (target.W != 0)
                            path.Scale = Math.Max(path.Scale, Math.Max(Math.Abs(target.Point.X), Math.Max(Math.Abs(target.Point.Y), Math.Abs(target.Point.Z))));
                for (int n = 0; n < samples.Count; n++)
                {
                    var bound = BoundAt(sampleTargets[n], sampleFrames[n].Origin, samples[n]);
                    bounds[n] = bound;
                    var a = Math.Min(n / (degree + 3), worst.Length - 1);
                    worst[a] = Math.Max(worst[a], bound);
                    largest = Math.Max(largest, bound);
                }
                // Within at the samples: every local largest above rounding's level refined by Brent's method between its
                // neighbors (decision 98702), so the figure is measured, not only sampled; a peak refined past the tolerance
                // fails its span as a sample would
                if (largest <= tolerance)
                    for (int n = 0; n < samples.Count; n++)
                    {
                        var (left, right) = (n > 0 ? bounds[n - 1] : double.NegativeInfinity, n + 1 < samples.Count ? bounds[n + 1] : double.NegativeInfinity);
                        if (bounds[n] < left || bounds[n] < right || (bounds[n] == left && bounds[n] == right) || !(bounds[n] >= Figure.RoundingAllowance(0, path.Scale)))
                            continue;
                        Cancellation.ThrowIfRequested();
                        var a = Math.Min(n / (degree + 3), worst.Length - 1);
                        double lo = n > 0 ? samples[n - 1] : distinct[a], hi = n + 1 < samples.Count ? samples[n + 1] : distinct[a + 1];
                        double Bound(double x) => BoundAt(Targets(path, band, rows, local, [x], [0])[0], FramesAt(band, [band.LambdaAt(x)])[0].Origin, x);
                        // Its figure includes what it could still rise in Brent's last bracket at the samples' slope beside it
                        double slope = Math.Max(n > 0 ? DenseMeasure.Slope(samples[n], bounds[n], samples[n - 1], bounds[n - 1], hi - lo) : 0,
                                                n + 1 < samples.Count ? DenseMeasure.Slope(samples[n], bounds[n], samples[n + 1], bounds[n + 1], hi - lo) : 0);
                        var (peak, at) = DenseMeasure.RefinePeak(Bound, lo, hi, samples[n], bounds[n], slope, 0, 60);
                        var span = Math.Clamp(Array.FindLastIndex(distinct, k => k <= at), 0, worst.Length - 1);
                        worst[span] = Math.Max(worst[span], peak);
                        largest = Math.Max(largest, peak);
                    }
                if (largest <= tolerance)
                {
                    deviation = Math.Max(deviation, largest);
                    bandPoles.Add(poles);
                    bandKnots.Add(inner);
                    break;
                }
                var next = exact ? inner : HalvedSpans(inner, band, degree, worst.Select(x => x > tolerance).ToArray());
                // The next round's work past the limit is refused now, as a span count past the most is: its evaluations
                // reckoned as this round's, by its sites and samples (each sample's frame is sought twice)
                var (nextSites, nextSamples) = (next.Count + degree + 1, (next.Count + 1.0) * (degree + 3));
                var over = !exact && work + weight * spent * (nextSites + 2 * nextSamples) / (sites.Length + 2.0 * samples.Count)
                    + (double)nextSites * nextSites * (rows.Count + 1) > MostFitWork;
                if (exact || inner.Count > MostFitSpans || over)
                {
                    var q = band.Piece.At(band.TOf(0.5));
                    throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                        $"The loft couldn't be carried along its centerline within {tolerance:G3} mm near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}): it strays {largest:G3} mm from it{(exact ? "" : $" with {inner.Count + degree + 1} poles along that stretch")}{(over ? ", and fitting it closer would take more work than the fit is allowed" : "")}."),
                        [("largest", largest), ("tolerance", tolerance)], path.Given);
                }
                inner = next;
            }
        }
        path.Deviation = deviation;
        path.Fitted = fitted;

        // The bands joined: each band's first poles its predecessor's last, so the faces either side share them to the bit
        var knots = new List<double>(Enumerable.Repeat(0.0, degree + 1));
        for (int b = 0; b < path.Bands.Count; b++)
        {
            knots.AddRange(bandKnots[b]);
            knots.AddRange(Enumerable.Repeat(path.Bands[b].V1, b == path.Bands.Count - 1 ? degree + 1 : degree));
        }
        var total = knots.Count - degree - 1;
        var result = new H4[grids.Count][,];
        var rowAt = 0;
        for (int g = 0; g < grids.Count; g++)
        {
            var across = grids[g].GetLength(0);
            result[g] = new H4[across, total];
            for (int i = 0; i < across; i++, rowAt++)
            {
                var m = 0;
                for (int b = 0; b < bandPoles.Count; b++)
                {
                    var poles = bandPoles[b][rowAt];
                    for (int j = b == 0 ? 0 : 1; j < poles.Length; j++)
                        result[g][i, m++] = poles[j];
                }
            }
        }
        return (new LoftBasis(degree, [.. knots]), result);
    }

    // A fitted band's knots with each span marked (every span, where none is) halved
    private static List<double> HalvedSpans(List<double> inner, CenterBand band, int degree, bool[]? marked)
    {
        var distinct = new List<double> { band.V0 };
        distinct.AddRange(inner.Distinct());
        distinct.Add(band.V1);
        var result = new List<double>(inner);
        for (int a = 0; a + 1 < distinct.Count; a++)
            if (marked is null || (a < marked.Length && marked[a]))
                result.Add((distinct[a] + distinct[a + 1]) / 2);
        result.Sort();
        return result;
    }

    // Each row's target at each site, ω·F.Out(L): a value, or (on a fitted band) its derivative along v
    private static H4[][] Targets(CenterlinePath path, CenterBand band, List<H4[]> rows, LoftBasis local, double[] sites, int[] orders)
    {
        var lambdas = sites.Select(band.LambdaAt).ToArray();
        var frames = FramesAt(band, lambdas);
        var result = new H4[sites.Length][];
        for (int i = 0; i < sites.Length; i++)
        {
            var frame = frames[i];
            var omega = band.Omega(lambdas[i]);
            result[i] = new H4[rows.Count];
            if (orders[i] == 0)
            {
                for (int r = 0; r < rows.Count; r++)
                    result[i][r] = omega * frame.Out(local.Evaluate(rows[r], sites[i]));
                continue;
            }
            // d/dv F.Out(L) = F.Out(L_v) + (x E1′ + y E2′ + z T′ + w C′, 0), on a band whose ω is 1
            var (sigma, k1, k2) = Motion(band, lambdas[i], frame);
            for (int r = 0; r < rows.Count; r++)
            {
                var h = local.Evaluate(rows[r], sites[i]);
                var hv = local.Evaluate(rows[r], sites[i], 1);
                var moved = sigma * ((h.W - k1 * h.X - k2 * h.Y) * frame.E3 + h.Z * (k1 * frame.E1 + k2 * frame.E2));
                result[i][r] = frame.Out(hv) + H4.OfVector(moved);
            }
        }
        return result;
    }

    /// <summary>
    /// The largest angle between the loft as made and the planes square to its centerline (decision 3235): at eight places
    /// along each span of each band, the iso-curve there at eight points of each of its spans: half the spread of their
    /// distances from the plane (either side) over the furthest reach from the centerline. Review 2, N13: each point's own
    /// distance over its own reach, the fit's miss over a reach that can be nothing where a section passes over the
    /// centerline, overstated a small section's tilt tenfold and more; and a slip of the whole iso-curve along the
    /// tangent (the fit's error along v) is no tilt. With a tilted section (decision 3241), a place on a span beside it
    /// counts towards <see cref="CenterlinePath.BlendTilt"/> instead, so what was promised square and what was blended
    /// are never mixed.
    /// </summary>
    private static double SurfaceTilt(CenterlinePath path, IReadOnlyList<(H4[,] Grid, LoftBasis U)> grids, LoftBasis basis)
    {
        var largest = 0.0;
        var count = path.V.Length;
        bool Blended(double x) => path.Tilted && Enumerable.Range(0, count).Any(s => path.Tilts[s] > SquareTilt
            && (s == 0 || x > path.V[s - 1]) && (s == count - 1 || x < path.V[s + 1]));
        path.BlendTilt = path.Tilts.Where(x => x > SquareTilt).DefaultIfEmpty(0).Max();
        var (knots, _) = basis.Distinct();
        foreach (var band in path.Bands)
        {
            var at = new List<double>();
            for (int a = 0; a + 1 < knots.Length; a++)
                if (knots[a] >= band.V0 && knots[a + 1] <= band.V1)
                    for (int n = 0; n < 8; n++)
                        at.Add(knots[a] + (knots[a + 1] - knots[a]) * (n + 0.5) / 8);
            var frames = FramesAt(band, [.. at.Select(band.LambdaAt)]);
            for (int n = 0; n < at.Count; n++)
            {
                double high = double.MinValue, low = double.MaxValue, reach = 0;
                foreach (var (grid, u) in grids)
                {
                    var row = new H4[grid.GetLength(1)];
                    var iso = new H4[grid.GetLength(0)];
                    for (int i = 0; i < iso.Length; i++)
                    {
                        for (int m = 0; m < row.Length; m++)
                            row[m] = grid[i, m];
                        iso[i] = basis.Evaluate(row, at[n]);
                    }
                    var (us, _) = u.Distinct();
                    for (int a = 0; a + 1 < us.Length; a++)
                        for (int k = 0; k < 8; k++)
                        {
                            var d = u.Evaluate(iso, us[a] + (us[a + 1] - us[a]) * (k + 0.5) / 8).Point - frames[n].Origin;
                            var off = d.Dot(frames[n].E3);
                            (high, low) = (Math.Max(high, off), Math.Min(low, off));
                            reach = Math.Max(reach, (d - frames[n].E3 * d.Dot(frames[n].E3)).Magnitude);
                        }
                }
                if (reach > 1e-9 * Math.Max(1, path.Length))
                {
                    var tilt = Math.Atan2((high - low) / 2, reach);
                    if (Blended(at[n]))
                        path.BlendTilt = Math.Max(path.BlendTilt, tilt);
                    else
                        largest = Math.Max(largest, tilt);
                }
            }
        }
        return largest;
    }

    /// <summary>
    /// The local loft lifted onto a straight centerline of the same length (decision 3235): (x, y, z + H·v·w, w), exact at
    /// the local degree plus one, where the overshoot is measured as on any straight loft.
    /// </summary>
    private static (LoftBasis Basis, H4[,] Grid) Lifted(H4[,] grid, LoftBasis local, double height)
    {
        var p = local.Degree;
        var (values, multiplicities) = local.Distinct();
        var knots = new List<double>();
        for (int a = 0; a < values.Length; a++)
        {
            var times = a == 0 || a == values.Length - 1 ? p + 2 : Math.Min(p + 1, multiplicities[a] + 1);
            knots.AddRange(Enumerable.Repeat(values[a], times));
        }
        var basis = new LoftBasis(p + 1, [.. knots]);
        var sites = basis.Greville();
        var lu = LoftLu.Of([.. sites.Select(x => basis.Row(x, 0))]) ?? throw Refusal(ModelingDiagnostics.LoftFailed, "The loft's lift for its overshoot measure is singular.", []);
        var (across, along) = (grid.GetLength(0), grid.GetLength(1));
        var result = new H4[across, sites.Length];
        var row = new H4[along];
        var rhs = new H4[sites.Length];
        for (int i = 0; i < across; i++)
        {
            for (int m = 0; m < along; m++)
                row[m] = grid[i, m];
            for (int j = 0; j < sites.Length; j++)
            {
                var h = local.Evaluate(row, sites[j]);
                rhs[j] = h with { Z = h.Z + height * sites[j] * h.W };
            }
            var solved = lu.Solve(rhs);
            for (int j = 0; j < sites.Length; j++)
                result[i, j] = solved[j];
        }
        return (basis, result);
    }

    // The frame of the world's own axes: a local loft is shaped by its rule in its sections' frames, as they are
    private static readonly Frame Unit = new(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), new Vector3D(0, 0, 1));

    /// <summary>
    /// How far a loft along a centerline strays past its sections (decision 3235): measured as any loft's, on its local loft
    /// lifted onto a straight centerline of its length, where its sections stand square one above the other; where it is
    /// taken back along the centerline. Warned of as any loft's (no end weight is offered: the centerline sets them).
    /// </summary>
    private static LoftReport.OvershootReport CenterlineOvershoot(CenterlinePath path, Column[] columns, List<H4[,]> localGrids, LoftBasis local,
                                                                  List<Station> stations, Point3D[,] along, double[] v, double size,
                                                                  LoftInterpolation rule, List<Kerf.Geometry.Angle> twists, ModelLoftOptions options)
    {
        var height = path.Length;
        Point3D Lift(int s, Point3D p)
        {
            var (x, y, z) = path.Frames[s].Of(p);
            return new Point3D(x, y, z + height * v[s]);
        }
        var lifted = new Column[columns.Length];
        for (int c = 0; c < columns.Length; c++)
        {
            var column = columns[c];
            var (basis, grid) = Lifted(localGrids[c], local, height);
            // Beside rails, their own basis across and what their maps allow (decision 3239)
            lifted[c] = new Column
            {
                B0 = column.B0, B1 = column.B1, Piece = column.Piece, TA = column.TA, TB = column.TB, Collapsed = column.Collapsed,
                Curves = column.Curves, Grid = grid, VBasis = basis, UBasis = column.UBasis, RailAllowance = column.RailAllowance,
            };
        }
        var up = new Vector3D(0, 0, 1);
        // A tilted section stands tilted (decision 3241)
        var standing = stations.Select((x, s) => x with { Centroid = Lift(s, x.Centroid), Normal = path.Tilted ? new Vector3D(-path.TiltA[s], -path.TiltB[s], 1).Normalized() : up }).ToList();
        var points = new Point3D[along.GetLength(0), along.GetLength(1)];
        for (int s = 0; s < points.GetLength(0); s++)
            for (int j = 0; j < points.GetLength(1); j++)
                points[s, j] = Lift(s, along[s, j]);
        var frame = LoftFrame(standing[0].Centroid, standing[^1].Centroid, up, points[0, 0], size);
        var overshoot = Overshoot(standing, lifted, v, false, frame, points, size);
        overshoot = overshoot with { At = Unlifted(path, overshoot.At) };
        WarnOvershoot(overshoot, rule, twists, lifted, v, frame, options, [], standing);
        return overshoot;
    }

    /// <summary>A point of the lifted loft taken back onto the centerline: its height is its v.</summary>
    private static Point3D Unlifted(CenterlinePath path, Point3D p)
    {
        var v = Math.Clamp(p.Z / path.Length, 0, 1);
        var band = path.BandAt(v);
        var frame = FramesAt(band, [band.LambdaAt(v)])[0];
        return frame.Origin + frame.E1 * p.X + frame.E2 * p.Y + frame.E3 * (p.Z - path.Length * v);
    }

    private static LoftReport.CenterlineReport CenterlineReportOf(CenterlinePath path) => new()
    {
        Crossings = [.. path.Crossings],
        LargestTilt = Kerf.Geometry.Angle.FromRadians(Math.Max(path.SectionTilt, path.SurfaceTilt)),
        Tilts = [.. path.Tilts.Select(Kerf.Geometry.Angle.FromRadians)],
        LargestBlendTilt = Kerf.Geometry.Angle.FromRadians(path.BlendTilt),
        // Measured (decision 98702): degree + 3 points a span, every local largest refined; raised by its rounding (decision 98701)
        Deviation = Figure.Measured(path.Deviation, path.Scale),
        Fitted = path.Fitted,
        TightestRatio = path.TightestRatio,
        TightestRadius = path.TightestRatio > 0 ? path.TightestRadius : double.PositiveInfinity,
        TightestPoint = path.TightestRatio > 0 ? path.TightestPoint : path.Crossings[0],
    };
}
