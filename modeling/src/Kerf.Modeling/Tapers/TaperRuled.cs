using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A tapered wire's sides built exactly (decision 2927): each edge's side the ruled surface from the edge to its own
/// offset at the far end, where a loft only approaches it.
/// </summary>
/// <remarks>
/// <para>
/// The true side of a tapered planar edge C(u) is S(u, φ) = C(u) + φ·(D + d·N(u)), φ from 0 to 1 along the length, D the
/// extrusion, d the far end's offset and N the edge's unit normal in the plane, outward of its wire. Each point is joined
/// to its own offset, with the same u, where a loft pairs points by how far along each curve they are. For a line that is
/// a plane; for an arc a cone, or along a slanted extrusion an oblique cone, the ruled surface between two circles; for a
/// free-form curve the ruled surface between it and its offset, approximated within 1e-7 keeping its parameter.
/// </para>
/// <para>
/// Where two edges meet smoothly, their sides meet along the ruling from the shared vertex. At a sharp corner the sides'
/// sections, the two offsets at each height, cross somewhere other than the vertex, and each side is trimmed there: no
/// surface is intersected with another, as the corner's curve is the crossing of two curves in the plane at each height.
/// Lines and arcs cross in closed form, and a line's crossing with a line moves straight; a free-form curve's crossing is
/// solved by Newton's method. Each curved trim is fitted through crossings solved at heights spaced where it needs them,
/// and checked between them. A side is carried on past its end where a corner needs it along its end's osculating circle
/// (decision 2936, rule C): a line along itself, an arc round its circle, a free-form curve round its circle of curvature.
/// </para>
/// <para>
/// The faces share their edges as built: one edge at each corner, carrying its curve on both sides it bounds, and the
/// caps made of the sides' own near and far edges, so the shell needs no sewing.
/// </para>
/// </remarks>
internal sealed partial class TaperOutline
{
    /// <summary>Why a wire's sides couldn't be ruled exactly, in words that follow "its sides couldn't be ruled exactly, as".</summary>
    internal sealed class RuledFailure(string why) : Exception(why);

    /// <summary>
    /// What a ruled wire's solid was made from, for its record: the faces, edges and vertices each of the profile's edges
    /// and vertices became or made, in global coordinates, and the caps.
    /// </summary>
    internal sealed record RuledPieces(Solid Solid, Dictionary<Shape, List<Shape>> Modified, Dictionary<Shape, List<Shape>> Generated,
                                       Shape NearCap, Shape FarCap);

    private enum SideKind { Line, Arc, Free }

    // How closely a free-form side's far curve is approximated, keeping its parameter, and how closely each curved
    // corner's trim is fitted to its crossings
    private const double FarCurveFit = 1e-7;
    private const double TrimFit = 1e-8;
    // The most heights a trim may be solved at before its corner is given up
    private const int MostTrimHeights = 1025;
    // The edges' tolerance: Kerf's confusion, which every curve on a surface is checked to
    private const double EdgeTolerance = 1e-7;

    private readonly record struct Flat(double X, double Y)
    {
        public static Flat operator +(Flat a, Flat b) => new(a.X + b.X, a.Y + b.Y);
        public static Flat operator -(Flat a, Flat b) => new(a.X - b.X, a.Y - b.Y);
        public static Flat operator *(double s, Flat a) => new(s * a.X, s * a.Y);
        public double Dot(Flat b) => X * b.X + Y * b.Y;
        public double Cross(Flat b) => X * b.Y - Y * b.X;
        public double Length => Math.Sqrt(X * X + Y * Y);
    }

    // One edge of the wire, as the wire runs, its curve in the profile's plane (local coordinates, z = 0)
    private sealed class Side
    {
        public required int Index;
        public required Edge Edge;
        public required EdgeCurve Curve;
        public required SideKind Kind;
        public required double T0, T1;
        public required int Sense;              // +1 where the wire runs along the curve's parameter
        public Flat Start, Along;               // a line's point at T0 and unit direction
        public Circle3D Circle;                 // an arc's circle
        public Flat Centre, X, Y;               // the circle's centre and axes in the plane
        public double Radius;
        public int Away;                        // an arc's outward normal is away from its centre (+1) or towards it
        public bool EndsInside;                 // its end, as the wire runs, is inside its edge (a closed edge split in two)
        public double Normal;                   // the sign giving the outward normal from the parameter's direction
        public Curve3D? Basis;                  // a free-form side's curve
        // The surface and how its parameters follow (u, φ); whether its second parameter grows with φ
        public Surface? Surface;
        public Func<double, double, (double S, double T)>? Param;
        public bool Up = true;
        // The edges at its two ends of the length, and its face
        public Edge Near, Far;
        public Shape Face;
        // A rounded corner's arc (decision 2923): an arc of no radius about the profile's vertex, its angle from 0 to its
        // turn, its radius the distance moved (Away·s), so its side is a cone from the vertex; it has no edge of the
        // profile, but the vertex it is made about, and its frame (the vertex, the cone's axis, the angle's zero)
        public bool IsRound;
        public Shape RoundOf;
        public Frame3D RoundFrame;

        public double StartParameter => Sense > 0 ? T0 : T1;
        public double EndParameter => Sense > 0 ? T1 : T0;

        // The point, first and second derivatives at u; a line and an arc are carried on past their ends as themselves, a
        // free-form side past its edge's ends round its end's circle of curvature (decision 2936, rule C)
        public (Flat P, Flat D1, Flat D2) At(double u)
        {
            switch (Kind)
            {
                case SideKind.Line:
                    return (Start + (u - T0) * Along, Along, new(0, 0));
                case SideKind.Arc:
                {
                    var (cu, su) = (Math.Cos(u), Math.Sin(u));
                    var radial = cu * X + su * Y;
                    return (Centre + Radius * radial, Radius * (cu * Y - su * X), -Radius * radial);
                }
                default:
                {
                    // The edge's own range: a half of a closed edge runs on as the curve itself, which it is. Right from the
                    // end, with no slack: a point held at the end for a little way past it would make the crossing of two
                    // sides meeting within a millionth of a radian, which lies that little way past, a flat for Newton's
                    // method (the K3e sweep: a line meeting a Bézier at 1e-6 rad, widening, read as its corner lost)
                    var (first, last) = (Curve.Range.Minimum, Curve.Range.Maximum);
                    if (u < first || u > last)
                        return RunOn(u < first ? first : last, u);
                    var d = Curve.Derivatives(u, 2);
                    return (new(d.Point.X, d.Point.Y), new(d.FirstDerivative.X, d.FirstDerivative.Y), new(d.SecondDerivative.X, d.SecondDerivative.Y));
                }
            }
        }

        // Past a free-form edge's end at u, its run-on (decision 2936, rule C): along its end's osculating circle, the
        // circle of curvature there, at the end's own speed, so a curve that is a circle stored another way (a rational
        // Bézier) runs on as that circle, and one that ends straight runs on along its tangent. The point is
        // P + t·sin(kσ)/k + n·(1 − cos(kσ))/k, σ the arc length past the end, t the unit tangent, n its left normal and k
        // the signed curvature, each term written so it stays exact as k falls to nothing
        private (Flat P, Flat D1, Flat D2) RunOn(double end, double u)
        {
            var e = Curve.Derivatives(end, 2);
            var (d1, d2) = (new Flat(e.FirstDerivative.X, e.FirstDerivative.Y), new Flat(e.SecondDerivative.X, e.SecondDerivative.Y));
            var speed = d1.Length;
            var t = (1 / speed) * d1;
            var n = new Flat(-t.Y, t.X);
            var k = d1.Cross(d2) / (speed * speed * speed);
            var sigma = speed * (u - end);
            var x = k * sigma;
            // sin(x)/k and (1 − cos x)/k as σ·sinc(x) and σ·sin(x/2)·sinc(x/2)
            static double Sinc(double v) => Math.Abs(v) < 1e-4 ? 1 - v * v / 6 : Math.Sin(v) / v;
            var along = sigma * Sinc(x);
            var across = sigma * Math.Sin(x / 2) * Sinc(x / 2);
            var (c, sn) = (Math.Cos(x), Math.Sin(x));
            var point = new Flat(e.Point.X, e.Point.Y) + along * t + across * n;
            var first = speed * (c * t + sn * n);
            var second = (speed * speed * k) * (c * n - sn * t);
            return (point, first, second);
        }

        // A round's unit vectors at its angle u: out from the vertex, and along it as the wire runs
        private (Flat Radial, Flat Along) RoundAt(double u)
        {
            var (cu, su) = (Math.Cos(u), Math.Sin(u));
            return (cu * X + su * Y, cu * Y - su * X);
        }

        // The unit normal outward of the wire at u
        public Flat NormalAt(double u)
        {
            // A round has no speed at the profile, where its radius is nothing: its normal is along its radius
            if (IsRound)
                return Away * RoundAt(u).Radial;
            var (_, d1, _) = At(u);
            var speed = d1.Length;
            return new(Normal * d1.Y / speed, -Normal * d1.X / speed);
        }

        // The offset by s at u, outward of the wire, and its derivative in u
        public (Flat O, Flat DO) Offset(double u, double s)
        {
            if (IsRound)
            {
                // The arc about the vertex at the radius the distance moved
                var (radial, round) = RoundAt(u);
                var r = Away * s;
                return (Centre + r * radial, r * round);
            }
            var (p, d1, d2) = At(u);
            var speed = d1.Length;
            var (tx, ty) = (d1.X / speed, d1.Y / speed);
            var along = tx * d2.X + ty * d2.Y;
            var (dtx, dty) = ((d2.X - tx * along) / speed, (d2.Y - ty * along) / speed);
            return (new(p.X + s * Normal * ty, p.Y - s * Normal * tx), new(d1.X + s * Normal * dty, d1.Y - s * Normal * dtx));
        }

        // The unit tangent as the wire runs, at u
        public Flat Tangent(double u)
        {
            if (IsRound)
                return RoundAt(u).Along;
            var (_, d1, _) = At(u);
            return (Sense / d1.Length) * d1;
        }
    }

    // Where side A (ending there as the wire runs) meets side B (starting there): smooth, or trimmed where their offsets
    // cross at each height, the crossings' parameters on each solved at heights along the length
    private sealed class Corner
    {
        public required Side A, B;
        public bool Smooth;
        public List<double> Heights = [];
        public List<double> U = [], W = [];
        public Edge Edge;
        public Vertex NearVertex, FarVertex;
        // The corner's curve on A's and B's surfaces, in their parameters, over the edge's range
        public Curve2D? OnA, OnB;
    }

    /// <summary>
    /// Wire <paramref name="i"/>'s taper with its sides ruled exactly, in global coordinates, and what each of its edges
    /// and vertices became or made (in the local wire's terms); throws <see cref="RuledFailure"/> where it can't be built so.
    /// </summary>
    public RuledPieces Ruled(int i)
    {
        try
        {
            return RuledCore(i);
        }
        // A step of the build the kernel refused: the loft is tried instead, and its words give the kernel's code
        catch (ModelingException e)
        {
            throw new RuledFailure($"a step of building them failed ({e.Error.Code}: {e.Error.Message})");
        }
        catch (Exception e) when (Failures.IsFailure(e))
        {
            throw new RuledFailure($"a step of building them failed ({e.Message})");
        }
    }

    private RuledPieces RuledCore(int i)
    {
        var wire = _wires[i];
        var far = _far[i];
        var (dx, dy, dz) = (Dot(_direction, _plane.XDirection), Dot(_direction, _plane.YDirection), Dot(_direction, _plane.ZDirection));
        var lift = new Vector3D(dx, dy, dz);
        var alongNormal = Math.Abs(dx) <= 1e-12 * Math.Abs(dz) && Math.Abs(dy) <= 1e-12 * Math.Abs(dz);

        var sides = SidesFor(i);
        var corners = new List<Corner>();
        for (int k = 0; k < sides.Count; k++)
            corners.Add(new Corner { A = sides[k], B = sides[(k + 1) % sides.Count] });
        foreach (var corner in corners)
            SolveCorner(corner, far);
        // Each side keeps its length as the wire runs: trims past each other are the outline changing shape
        foreach (var side in sides)
        {
            var (start, end) = (corners[(side.Index + sides.Count - 1) % sides.Count], corners[side.Index]);
            foreach (var fraction in start.Heights.Concat(end.Heights))
                if (side.Sense * (TrimOf(end, true, fraction) - TrimOf(start, false, fraction)) <= 0)
                    throw new RuledFailure("a side's trims cross, so it shrinks away");
        }

        foreach (var side in sides)
            BuildSurface(side, corners, far, lift, alongNormal, i);
        // (a round's two corners share the vertex at the profile, its apex)
        for (int k = 0; k < corners.Count; k++)
            BuildCorner(corners[k], far, lift, corners[k].A.IsRound ? corners[(k + corners.Count - 1) % corners.Count].NearVertex : null);
        foreach (var side in sides)
            BuildSide(side, corners, far, lift);

        // The near cap on the profile's plane, the far one where the sides end, each bounded by the sides' own edges as the
        // wire runs, its region on the left as seen from +z; a round is a point at the profile, so no edge of the near cap
        var turning = Turning(sides);
        Shape Cap(double height, Func<Side, Edge> edge, bool outwardUp, bool atProfile)
        {
            var loop = sides.Where(s => !(s.IsRound && atProfile)).Select(s => s.Sense > 0 ? edge(s) : edge(s).Reversed()).ToList();
            if (turning < 0)
                loop = [.. Enumerable.Reverse(loop).Select(e => e.Reversed())];
            var boundary = Failures.Get(Wire.FromEdges(loop), () => "cap's wire");
            var plane = new PlaneSurface(new Point3D(0, 0, height), Direction3D.UnitZ);
            var face = Failures.Get(Face.FromSurface(plane, boundary: boundary, checkResult: false), () => "cap");
            return outwardUp ? face : face.Reversed();
        }
        var nearCap = Cap(0, s => s.Near, lift.Z < 0, true);
        var farCap = Cap(lift.Z, s => s.Far, lift.Z > 0, false);

        var shell = Shell.Create([.. sides.Select(s => (Face)s.Face), (Face)nearCap, (Face)farCap]);
        var made = Solid.FromShells([shell], checkResult: true);
        if (!made.TryKeep(out var solid))
            throw new RuledFailure($"its faces don't close into a valid solid ({made.Error?.Message})");
        if (!(solid.Volume > 0))
            throw new RuledFailure("its faces bound no volume the right way out");

        // The far end must be the taper's: its area against the outline's there. Each area is measured to a relative 1e-6
        var farArea = FarArea(i);
        var capArea = ((Face)farCap).Area;
        if (!(Math.Abs(capArea - farArea) <= 3 * TopoUtil.Measured.Tolerance * Math.Max(1, farArea)))
            throw new RuledFailure(string.Create(CultureInfo.InvariantCulture, $"its far end's area, {capArea:R}, isn't the outline's there, {farArea:R}"));

        // In global coordinates: the solid placed by the profile's plane, every piece of it with it
        var placement = LocalFrame.PlacedAt(Placement.FromFrame(_plane));
        Shape Placed(Shape s) => s.Moved(placement);
        var modified = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        var generated = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        void Add(Dictionary<Shape, List<Shape>> map, Shape from, Shape to)
        {
            if (!map.TryGetValue(from, out var list))
                map[from] = list = [];
            list.Add(Placed(to));
        }
        foreach (var side in sides)
        {
            // A round is the taper's, made from the vertex it rounds: its face, its arc at the far end and its apex's edge
            if (side.IsRound)
            {
                Add(generated, side.RoundOf, side.Face);
                Add(generated, side.RoundOf, side.Far);
                Add(generated, side.RoundOf, side.Near);
                continue;
            }
            Add(modified, side.Edge, side.Near);
            Add(generated, side.Edge, side.Face);
            Add(generated, side.Edge, side.Far);
        }
        foreach (var corner in corners)
        {
            // Where a closed edge was split, the ruling and its vertices are the edge's own making; elsewhere the vertex's
            if (corner.A.EndsInside)
            {
                Add(generated, corner.A.Edge, corner.NearVertex);
                Add(generated, corner.A.Edge, corner.Edge);
                Add(generated, corner.A.Edge, corner.FarVertex);
                continue;
            }
            // (a round's second corner shares its first's vertex at the profile, which that one names)
            var vertex = corner.A.IsRound ? corner.A.RoundOf : SharedVertex(corner.A);
            if (!corner.A.IsRound)
                Add(modified, vertex, corner.NearVertex);
            Add(generated, vertex, corner.Edge);
            Add(generated, vertex, corner.FarVertex);
        }
        return new RuledPieces((Solid)Placed(solid), modified, generated, Placed(nearCap), Placed(farCap));
    }

    // The vertex where a side ends as the wire runs, and the next begins: the one of its edge's at that end of its curve
    private static Shape SharedVertex(Side side)
    {
        var end = side.At(side.EndParameter).P;
        return side.Edge.Vertices().MinBy(v => Sq(v.Point.X - end.X, v.Point.Y - end.Y));
    }

    // The wire's sides as it runs, each knowing which way is out
    private static List<Side> SidesOf(Wire wire)
    {
        var sides = new List<Side>();
        foreach (var edge in wire.OrderedEdges().ValueOrFailure())
        {
            if (edge.IsDegenerate)
                continue;
            var curve = edge.ToCurve();
            var (t0, t1) = (curve.Range.Minimum, curve.Range.Maximum);
            var sense = edge.Orientation == Orientation.Reversed ? -1 : 1;
            var side = curve.TryGetLine(out _) ? SideKind.Line : curve.TryGetCircle(out _) ? SideKind.Arc : SideKind.Free;
            var made = new Side { Index = sides.Count, Edge = edge, Curve = curve, Kind = side, T0 = t0, T1 = t1, Sense = sense };
            if (side == SideKind.Line)
            {
                var d = curve.Derivatives(t0, 1);
                var speed = Math.Sqrt(d.FirstDerivative.X * d.FirstDerivative.X + d.FirstDerivative.Y * d.FirstDerivative.Y);
                (made.Start, made.Along) = (new(d.Point.X, d.Point.Y), new(d.FirstDerivative.X / speed, d.FirstDerivative.Y / speed));
                // A line's parameter must be its length, as its plane's is
                if (Math.Abs(speed - 1) > 1e-12)
                    made.Kind = SideKind.Free;
            }
            else if (side == SideKind.Arc)
            {
                curve.TryGetCircle(out var circle);
                made.Circle = circle;
                (made.Centre, made.Radius) = (new(circle.Origin.X, circle.Origin.Y), circle.Radius);
                (made.X, made.Y) = (new(circle.XAxis.Direction.X, circle.XAxis.Direction.Y), new(circle.YAxis.Direction.X, circle.YAxis.Direction.Y));
                // The arc's parameter must be its circle's angle, which a cone's is
                var middle = made.At((t0 + t1) / 2).P;
                var actual = curve.Evaluate((t0 + t1) / 2);
                if (Math.Abs(middle.X - actual.X) + Math.Abs(middle.Y - actual.Y) > 1e-9 * Math.Max(1, circle.Radius))
                    made.Kind = SideKind.Free;
            }
            if (made.Kind == SideKind.Free)
            {
                if (!edge.TryGetCurve(out var basis, out _) || basis is null)
                    throw new RuledFailure("a free-form edge has no curve");
                made.Basis = basis;
            }
            sides.Add(made);
        }
        if (sides.Count == 0)
            throw new RuledFailure("the wire has no edges");
        // A wire of one closed edge is ruled in two halves, meeting smoothly along the ruling in its middle: one face closed
        // round on itself has a seam on a surface that isn't periodic, which the kernel's offset with rounded joins
        // can't shell (the K3d review: the spline loop, the blob, the stretched spline and the bumped circle shelled as
        // lofts, whose faces the kernel's offset of the outline had split, and failed as one ruled face each)
        if (sides.Count == 1)
        {
            var whole = sides[0];
            var middle = (whole.T0 + whole.T1) / 2;
            Side Half(int index, double t0, double t1) => new()
            {
                Index = index, Edge = whole.Edge, Curve = whole.Curve, Kind = whole.Kind, T0 = t0, T1 = t1, Sense = whole.Sense,
                Start = whole.Start, Along = whole.Along, Circle = whole.Circle, Centre = whole.Centre, X = whole.X, Y = whole.Y,
                Radius = whole.Radius, Basis = whole.Basis,
            };
            // As the wire runs: forward, the lower half first, ending at the middle; reversed, the upper half first
            var forward = whole.Sense > 0;
            var first = forward ? Half(0, whole.T0, middle) : Half(0, middle, whole.T1);
            var second = forward ? Half(1, middle, whole.T1) : Half(1, whole.T0, middle);
            first.EndsInside = true;
            sides[0] = first;
            sides.Add(second);
        }
        var turning = Turning(sides);
        foreach (var side in sides)
        {
            side.Normal = turning * side.Sense;
            if (side.Kind == SideKind.Arc)
            {
                var middle = (side.T0 + side.T1) / 2;
                var radial = Math.Cos(middle) * side.X + Math.Sin(middle) * side.Y;
                side.Away = side.NormalAt(middle).Dot(radial) > 0 ? 1 : -1;
            }
        }
        return sides;
    }

    // +1 if the wire runs anticlockwise round its region, −1 if clockwise: by its signed area, 16 chords to each side
    private static int Turning(List<Side> sides)
    {
        double twiceArea = 0;
        // (a round has no extent at the profile, so adds nothing)
        foreach (var side in sides.Where(s => !s.IsRound))
            for (int k = 0; k < 16; k++)
            {
                var (a, b) = (side.T0 + (side.T1 - side.T0) * k / 16, side.T0 + (side.T1 - side.T0) * (k + 1) / 16);
                var (p, q) = (side.Curve.Evaluate(a), side.Curve.Evaluate(b));
                twiceArea += side.Sense * (p.X * q.Y - q.X * p.Y);
            }
        return twiceArea > 0 ? 1 : -1;
    }

    // A side's trim at this corner a fraction along, the side ending there (A) or starting there (B): its parameter there,
    // interpolated between the heights solved
    private static double TrimOf(Corner corner, bool ending, double fraction)
    {
        var values = ending ? corner.U : corner.W;
        var j = corner.Heights.BinarySearch(fraction);
        if (j >= 0)
            return values[j];
        j = ~j;
        if (j == 0)
            return values[0];
        if (j >= corner.Heights.Count)
            return values[^1];
        var (h0, h1) = (corner.Heights[j - 1], corner.Heights[j]);
        return values[j - 1] + (values[j] - values[j - 1]) * (fraction - h0) / (h1 - h0);
    }

    // ---- The corners ----

    // The corner's trims: smooth where the sides' far ends meet within the fit (the ruling from the vertex is then both
    // sides' edge), else where the offsets cross, at heights spaced as the trim's curve needs
    private static void SolveCorner(Corner corner, double far)
    {
        var (a, b) = (corner.A, corner.B);
        var (ta, tb) = (a.Tangent(a.EndParameter), b.Tangent(b.StartParameter));
        var (u0, w0) = (a.EndParameter, b.StartParameter);
        // How far apart the two sides' far ends are, carried straight from the vertex
        var apart = (a.NormalAt(u0) - b.NormalAt(w0)).Length * Math.Abs(far);
        // (a round meets each of its sides tangent, along the ruling from the vertex, by its making)
        corner.Smooth = a.IsRound || b.IsRound || (ta.Dot(tb) > 0 && apart <= TrimFit);
        if (corner.Smooth)
        {
            (corner.Heights, corner.U, corner.W) = ([0, 1], [u0, u0], [w0, w0]);
            return;
        }
        if (a.Kind == SideKind.Line && b.Kind == SideKind.Line)
        {
            // Two lines' offsets cross along a straight line: two heights hold it exactly
            var (u1, w1) = CrossLines(a, b, far);
            (corner.Heights, corner.U, corner.W) = ([0, 1], [u0, u1], [w0, w1]);
            return;
        }
        // Heights from 0 to 1 in eighths, then more wherever a trim fitted through them strays from a crossing solved
        // between them; each crossing solved from the one below it
        corner.Heights = [0];
        corner.U = [u0];
        corner.W = [w0];
        for (int k = 1; k <= 8; k++)
            Insert(corner, k / 8.0, far);
        while (true)
        {
            var (onA, onB, path) = TrimCurves(corner, far, 1);
            var wrong = new List<int>();
            for (int j = 0; j + 1 < corner.Heights.Count; j++)
            {
                var (h0, h1) = (corner.Heights[j], corner.Heights[j + 1]);
                foreach (var q in (ReadOnlySpan<double>)[0.25, 0.5, 0.75])
                {
                    var fraction = h0 + (h1 - h0) * q;
                    var (u, w) = Cross(corner, corner.U[j], corner.W[j], fraction * far, h0 * far);
                    var truth = TruePoint(a, u, fraction, far);
                    var pa = onA.Evaluate(fraction);
                    var pb = onB.Evaluate(fraction);
                    var miss = Math.Max(Math.Abs(pa.X - u) * a.At(u).D1.Length, Math.Abs(pb.X - w) * b.At(w).D1.Length);
                    var point = path.Evaluate(fraction);
                    miss = Math.Max(miss, Math.Sqrt(Sq(point.X - truth.X, point.Y - truth.Y)));
                    if (miss > TrimFit)
                    {
                        wrong.Add(j);
                        break;
                    }
                }
            }
            if (wrong.Count == 0)
                return;
            if (corner.Heights.Count + wrong.Count > MostTrimHeights)
                throw new RuledFailure(string.Create(CultureInfo.InvariantCulture,
                    $"a corner's trim couldn't be fitted within {TrimFit:G1} mm at {MostTrimHeights} heights"));
            // From the top down, so each index still names its interval
            for (int n = wrong.Count - 1; n >= 0; n--)
            {
                var j = wrong[n];
                Insert(corner, (corner.Heights[j] + corner.Heights[j + 1]) / 2, far);
            }
        }
    }

    // A crossing solved at a fraction along, inserted among the corner's heights, from the one below it
    private static void Insert(Corner corner, double fraction, double far)
    {
        var j = corner.Heights.BinarySearch(fraction);
        if (j >= 0)
            return;
        j = ~j;
        var (u, w) = Cross(corner, corner.U[j - 1], corner.W[j - 1], fraction * far, corner.Heights[j - 1] * far);
        corner.Heights.Insert(j, fraction);
        corner.U.Insert(j, u);
        corner.W.Insert(j, w);
    }

    // Two lines' offsets by `far` crossing: the parameters on each, exactly
    private static (double U, double W) CrossLines(Side a, Side b, double s)
    {
        // Start_a + (u − T0a)·A_a + s·N_a = Start_b + (w − T0b)·A_b + s·N_b
        var right = b.Start + s * b.NormalAt(b.T0) - a.Start - s * a.NormalAt(a.T0);
        var det = a.Along.Cross(b.Along);
        if (det == 0)
            throw new RuledFailure("two lines meeting at a corner are parallel");
        var x = right.Cross(b.Along) / det;
        var y = right.Cross(a.Along) / det;
        return (a.T0 + x, b.T0 + y);
    }

    // Where a's offset by s crosses b's, continued from (u, w) where they crossed at the offset `before`: in closed form
    // for lines and arcs (the root nearest the one before), else by Newton's method in steps halved where a step doesn't
    // settle (near a corner whose sides are nearly tangent the crossing runs away from the vertex as the root of the offset)
    private static (double U, double W) Cross(Corner corner, double u, double w, double s, double before, int depth = 0)
    {
        var (a, b) = (corner.A, corner.B);
        if (a.Kind != SideKind.Free && b.Kind != SideKind.Free)
            return a.Kind == SideKind.Line && b.Kind == SideKind.Line ? CrossLines(a, b, s) : CrossInClosedForm(a, b, u, w, s);
        if (Newton(a, b, u, w, s) is { } direct)
            return direct;
        if (depth >= 30)
            throw new RuledFailure("a corner's crossing didn't converge");
        var middle = (s + before) / 2;
        var (mu, mw) = Cross(corner, u, w, middle, before, depth + 1);
        return Cross(corner, mu, mw, s, middle, depth + 1);
    }

    // A line's or an arc's offset crossing an arc's: the circle meets the line or the other circle at two points at most,
    // and the one kept is nearest where they crossed before, (u, w)
    private static (double U, double W) CrossInClosedForm(Side a, Side b, double u, double w, double s)
    {
        var before = a.At(u).P;
        Flat? best = null;
        foreach (var point in Crossings(a, b, s))
            if (best is not { } kept || (point - before).Length < (kept - before).Length)
                best = point;
        if (best is not { } found)
            throw new RuledFailure("the offsets of two sides meeting at a corner stop meeting along the length");
        return (ParameterOf(a, found, u, s), ParameterOf(b, found, w, s));
    }

    // Where two sides' offsets by s (lines and circles) cross
    private static IEnumerable<Flat> Crossings(Side a, Side b, double s)
    {
        if (a.Kind == SideKind.Arc && b.Kind == SideKind.Arc)
        {
            var (c0, r0, c1, r1) = (a.Centre, a.Radius + a.Away * s, b.Centre, b.Radius + b.Away * s);
            var between = c1 - c0;
            var gap = between.Length;
            if (gap == 0 || gap > r0 + r1 || gap < Math.Abs(r0 - r1))
                yield break;
            var along = (r0 * r0 - r1 * r1 + gap * gap) / (2 * gap);
            var across = Math.Sqrt(Math.Max(0, r0 * r0 - along * along));
            var (ex, ey) = ((1 / gap) * between, new Flat(-between.Y / gap, between.X / gap));
            yield return c0 + along * ex + across * ey;
            yield return c0 + along * ex - across * ey;
            yield break;
        }
        var (line, arc) = a.Kind == SideKind.Line ? (a, b) : (b, a);
        var origin = line.Start + s * line.NormalAt(line.T0);
        var (centre, radius) = (arc.Centre, arc.Radius + arc.Away * s);
        var p = origin - centre;
        var half = p.Dot(line.Along);
        var rest = p.Dot(p) - radius * radius;
        var discriminant = half * half - rest;
        if (discriminant < 0)
            yield break;
        var root = Math.Sqrt(discriminant);
        yield return origin + (-half + root) * line.Along;
        yield return origin + (-half - root) * line.Along;
    }

    // The parameter at which a line's or an arc's offset by s passes through the point, an arc's angle nearest `near`
    private static double ParameterOf(Side side, Flat point, double near, double s)
    {
        if (side.Kind == SideKind.Line)
            return side.T0 + (point - (side.Start + s * side.NormalAt(side.T0))).Dot(side.Along);
        var radial = point - side.Centre;
        var angle = Math.Atan2(radial.Dot(side.Y), radial.Dot(side.X));
        return angle + 2 * Math.PI * Math.Round((near - angle) / (2 * Math.PI));
    }

    // Newton's method for the crossing at offset s from (u, w): null if it doesn't settle to within 1e-11 mm (a step that
    // doesn't is retried shorter)
    private static (double U, double W)? Newton(Side a, Side b, double u, double w, double s)
    {
        for (int n = 0; n < 40; n++)
        {
            var (oa, ob) = (a.Offset(u, s), b.Offset(w, s));
            var r = oa.O - ob.O;
            var miss = r.Length;
            // J = [da, −db]; J·(du, dw) = −r
            var det = -oa.DO.Cross(ob.DO);
            if (det == 0 || !double.IsFinite(det))
                return null;
            var du = ((-r.X) * (-ob.DO.Y) - (-ob.DO.X) * (-r.Y)) / det;
            var dw = (oa.DO.X * (-r.Y) - (-r.X) * oa.DO.Y) / det;
            if (miss <= 1e-11 && Math.Abs(du) + Math.Abs(dw) <= 1e-9 * (Math.Abs(u) + Math.Abs(w) + 1))
                return (u + du, w + dw);
            // Two offsets crossing within a millionth of a radian of tangent: the crossing's place along them is uncertain by
            // the rounding over the angle, so its steps never settle though the two meet within 1e-11 mm, which is the
            // crossing to well within the tolerance (the K3e trace: a line meeting a Bézier at 1e-7 rad, widening)
            if (miss <= 1e-11 && n >= 20)
                return (u, w);
            // a step further than a tenth of either side's length means the solve has lost the crossing
            if (Math.Abs(du) > (a.T1 - a.T0) / 10 + 1 || Math.Abs(dw) > (b.T1 - b.T0) / 10 + 1)
                return null;
            (u, w) = (u + du, w + dw);
        }
        return null;
    }

    // The true point of side a's taper at u, a fraction along, in the plane (the lift left out)
    private static Flat TruePoint(Side side, double u, double fraction, double far) => side.Offset(u, fraction * far).O;

    // The corner's trims as curves of the fraction along: on A's surface, on B's, and in space (the lift left out, so in
    // the plane), interpolated through the heights solved; `scale` stretches their parameter to the edge's range
    private static (Curve2D OnA, Curve2D OnB, Curve2D Path) TrimCurves(Corner corner, double far, double scale)
    {
        var heights = corner.Heights;
        var pointsA = heights.Select((h, j) => new Point2D(corner.U[j], h)).ToList();
        var pointsB = heights.Select((h, j) => new Point2D(corner.W[j], h)).ToList();
        var path = heights.Select((h, j) => { var p = TruePoint(corner.A, corner.U[j], h, far); return new Point2D(p.X, p.Y); }).ToList();
        return (Interpolated(pointsA, heights, scale), Interpolated(pointsB, heights, scale), Interpolated(path, heights, scale));
    }

    // A 2D curve through the points at the given parameters (times `scale`): a line for two, else a cubic B-spline
    private static Curve2D Interpolated(List<Point2D> points, List<double> parameters, double scale)
    {
        if (points.Count == 2)
            return new BSplineCurve2D([points[0], points[1]], [scale * parameters[0], scale * parameters[1]], [2, 2], 1);
        var made = GeometryOperations.Interpolate([.. points.Select(p => new Point3D(p.X, p.Y, 0))],
                                                  new InterpolationOptions { Parameters = [.. parameters.Select(h => scale * h)], Tolerance = 1e-13 });
        if (!made.TryKeep(out var spline))
            throw new RuledFailure("a corner's trim couldn't be interpolated");
        return new BSplineCurve2D([.. spline.ControlPoints.Select(p => new Point2D(p.X, p.Y))], [.. spline.Knots], [.. spline.Multiplicities], spline.Degree);
    }

    // ---- The surfaces ----

    // Side's surface, reaching as far as its trims need, and how its parameters follow (u, φ); each checked densely against
    // the taper's side at its ends and halfway
    private void BuildSurface(Side side, List<Corner> corners, double far, Vector3D lift, bool alongNormal, int index)
    {
        var (start, end) = (corners[(side.Index + corners.Count - 1) % corners.Count], corners[side.Index]);
        var reach = start.W.Concat(end.U).ToList();
        var (lo, hi) = (Math.Min(side.T0, reach.Min()), Math.Max(side.T1, reach.Max()));
        // How closely the surface must follow the taper: the near end is the profile's own curve, a free-form side's far
        // end its approximated offset
        double nearFit = 1e-9 * Math.Max(1, Math.Abs(far)), farFit = 1e-9 * Math.Max(1, Math.Abs(far));
        switch (side.Kind)
        {
            case SideKind.Line:
            {
                // A plane through the line, the rulings' direction R = D + d·N in it: (u − T0 + φ·R·X, φ·R·Y) in its own axes
                var n = side.NormalAt(side.T0);
                var ruling = new Vector3D(lift.X + far * n.X, lift.Y + far * n.Y, lift.Z);
                var x = new Vector3D(side.Along.X, side.Along.Y, 0);
                var normal = x.Cross(ruling).Normalized();
                var y = normal.Cross(x);
                var (rx, ry) = (ruling.Dot(x), ruling.Dot(y));
                side.Surface = new PlaneSurface(new CoordinateSystem(new Point3D(side.Start.X, side.Start.Y, 0), normal.ToDirection(), x.ToDirection()));
                var t0 = side.T0;
                side.Param = (u, fraction) => (u - t0 + fraction * rx, fraction * ry);
                break;
            }
            case SideKind.Arc when side.IsRound && alongNormal:
            {
                // A round's cone, its apex the profile's vertex: its angle is the round's, from its frame's x axis, and
                // its second parameter runs along the generatrix from the apex, 0 to ±its length (decision 2923)
                var frame = side.RoundFrame;
                var length = Math.Sqrt(lift.Z * lift.Z + far * far);
                var up = Math.Sign(lift.Z * frame.ZDirection.Z);
                var angle = Math.Atan2(side.Away * far * up, Math.Abs(lift.Z));
                side.Surface = new ConicalSurface(new CoordinateSystem(frame.Origin, frame.ZDirection, frame.XDirection), Angle.FromRadians(angle), 0);
                var v1 = up * length;
                side.Up = v1 > 0;
                side.Param = (u, fraction) => (u, fraction * v1);
                break;
            }
            case SideKind.Arc when side.IsRound:
            {
                // Along a slanted extrusion, an oblique cone from the vertex: the ruled surface between the apex and the far
                // arc, its rows the same rational B-spline of the angle (the apex's row all at the vertex), so each ruling
                // joins the apex to the far arc's point at its angle, exactly
                var frame = side.RoundFrame;
                var unit = new TrimmedCurve3D(new CircleCurve3D(new Circle3D(frame, 1)), side.T0, side.T1);
                var arc = Failures.Get(unit.ToBSpline(new ConversionOptions { Parametrization = ConicParametrization.QuasiAngular }), () => "a round's arc as a B-spline");
                if (arc.Multiplicities.Skip(1).SkipLast(1).Any(m => m >= arc.Degree))
                    throw new RuledFailure("a round's oblique cone would only be C0 as a B-spline");
                var c = frame.Origin;
                var count = arc.ControlPoints.Count;
                var poles = new Point3D[2 * count];
                var weights = new double[2 * count];
                for (int k = 0; k < count; k++)
                {
                    var p = arc.ControlPoints[k];
                    poles[2 * k] = c;
                    poles[2 * k + 1] = new Point3D(c.X + lift.X + (p.X - c.X) * side.Away * far, c.Y + lift.Y + (p.Y - c.Y) * side.Away * far, lift.Z);
                    weights[2 * k] = weights[2 * k + 1] = arc.Weights[k];
                }
                side.Surface = new BSplineSurface(new Grid<Point3D>(poles, count, 2), [.. arc.Knots], [0, 1], [.. arc.Multiplicities], [2, 2], arc.Degree, 1,
                                                  weights: new Grid<double>(weights, count, 2));
                side.Basis = arc;
                // The angle's parameter on the B-spline, found by Newton's method on the arc's angle
                var (ta, tb) = (arc.Range.Minimum, arc.Range.Maximum);
                double T(double u)
                {
                    var t = ta + (u - side.T0) / (side.T1 - side.T0) * (tb - ta);
                    for (int step = 0; step < 50; step++)
                    {
                        var d = arc.Derivatives(t, 1);
                        var radial = new Flat(d.Point.X - c.X, d.Point.Y - c.Y);
                        var at = Math.Atan2(radial.Dot(side.Y), radial.Dot(side.X));
                        var miss = u - (at + 2 * Math.PI * Math.Round((u - at) / (2 * Math.PI)));
                        var rate = (radial.X * d.FirstDerivative.Y - radial.Y * d.FirstDerivative.X) / radial.Dot(radial) * Math.Sign(side.X.Cross(side.Y));
                        if (Math.Abs(miss) <= 1e-15 || rate == 0)
                            break;
                        t = Math.Clamp(t + miss / rate, ta, tb);
                    }
                    return t;
                }
                side.Param = (u, fraction) => (T(u), fraction);
                break;
            }
            case SideKind.Arc when alongNormal:
            {
                // A cone on the arc's circle: its angle is the circle's, so its first parameter is the arc's, and its second
                // runs along the generatrix, from 0 to ±its length
                var circle = side.Circle;
                var axis = circle.Axis.Direction;
                var length = Math.Sqrt(lift.Z * lift.Z + far * far);
                var up = Math.Sign(lift.Z * axis.Z);
                var angle = Math.Atan2(side.Away * far * up, Math.Abs(lift.Z));
                side.Surface = new ConicalSurface(new CoordinateSystem(circle.Origin, axis, circle.XAxis.Direction), Angle.FromRadians(angle), circle.Radius);
                var v1 = up * length;
                side.Up = v1 > 0;
                side.Param = (u, fraction) => (u, fraction * v1);
                break;
            }
            case SideKind.Arc:
            {
                // Along a slanted extrusion, an oblique cone: the ruled surface between the arc and its far circle, each the
                // same rational B-spline of the angle (exactly), so the rulings join points at the same angle
                // A little past the trims, short of a whole turn, which a trimmed circle would wrap
                var margin = Math.Max(0, Math.Min(1e-3 * (hi - lo), (2 * Math.PI - (hi - lo)) / 3));
                var (a, b) = (lo - margin, hi + margin);
                // Exactly, in one span of degree 6 whose parameter is near the angle (OCCT's quasi-angular form): the
                // usual form's quadratic spans meet at knots of full multiplicity, a surface the kernel's offset refuses
                // as only C0 (the K3d review: the slanted disc and half disc didn't shell)
                var arc = new TrimmedCurve3D(new CircleCurve3D(side.Circle), a, b);
                var near = Failures.Get(arc.ToBSpline(new ConversionOptions { Parametrization = ConicParametrization.QuasiAngular }), () => "an arc as a B-spline");
                if (near.Multiplicities.Skip(1).SkipLast(1).Any(m => m >= near.Degree))
                    throw new RuledFailure("an arc's oblique cone would only be C0 as a B-spline");
                var scale = (side.Radius + side.Away * far) / side.Radius;
                var c = side.Circle.Origin;
                var farPoles = near.ControlPoints.Select(p => new Point3D(c.X + lift.X + (p.X - c.X) * scale, c.Y + lift.Y + (p.Y - c.Y) * scale, lift.Z)).ToArray();
                var farCurve = new BSplineCurve3D(farPoles, [.. near.Knots], [.. near.Multiplicities], near.Degree, weights: [.. near.Weights]);
                side.Surface = RuledBetween(near, farCurve);
                side.Basis = near;
                // The angle's parameter on the B-spline, found by Newton's method on the circle's angle
                var (ta, tb) = (near.Range.Minimum, near.Range.Maximum);
                double T(double u)
                {
                    var t = ta + (u - a) / (b - a) * (tb - ta);
                    for (int step = 0; step < 50; step++)
                    {
                        var d = near.Derivatives(t, 1);
                        var radial = new Flat(d.Point.X - c.X, d.Point.Y - c.Y);
                        var at = Math.Atan2(radial.Dot(side.Y), radial.Dot(side.X));
                        var miss = u - (at + 2 * Math.PI * Math.Round((u - at) / (2 * Math.PI)));
                        var rate = (radial.X * d.FirstDerivative.Y - radial.Y * d.FirstDerivative.X) / radial.Dot(radial) * Math.Sign(side.X.Cross(side.Y));
                        if (Math.Abs(miss) <= 1e-15 || rate == 0)
                            break;
                        t = Math.Clamp(t + miss / rate, ta, tb);
                    }
                    return t;
                }
                side.Param = (u, fraction) => (T(u), fraction);
                break;
            }
            default:
            {
                // The ruled surface between the curve and its offset, the offset approximated within FarCurveFit as a function
                // of the curve's parameter (the kernel's approximation, checked densely, and made span by span where the
                // whole won't come within it). A B-spline or a Bézier is its own near curve; any other (an ellipse) is
                // approximated too, as the ruled surface would make it a B-spline with another parameter
                // Its offset mustn't fold where its face is. Where the outline was followed exactly and keeps its shape
                // (decision 2937), no offset folds between the trims at any height, though one may fold past a trim, off
                // the face, where the surface runs on: its far curve is still smooth in its parameter, cusped only as a
                // point set, and fitted so (a side's end curving more tightly than the taper moves it, cut off by its
                // corner's trim before it would fold). Otherwise the whole edge mustn't fold
                if (!KeepsItsShapeTraced(index))
                    CheckNoFold(side, far);
                var trimmed = new TrimmedCurve3D(side.Basis!, side.T0, side.T1);
                var options = new ConversionOptions { Tolerance = FarCurveFit, Continuity = Continuity.C2, MaxSegments = 100, MaxDegree = 9, ForceApproximation = true };
                Curve3D near = trimmed;
                // A rational one is approximated too. Ruled against its offset, which isn't rational, the surface's rows
                // would be blended in homogeneous coordinates, so a ruling's middle would lie off the straight line
                // between its ends by as much as the weights differ (the quarter disc stored as a rational Bézier, drawn
                // in 20° over 4: 0.0994 mm off halfway, caught by the dense check and lofted, 0.19% short); and carried
                // on, its run-on, a circle in its own parameter, isn't a rational span of its weights (decision 2936)
                var rational = side.Basis switch
                {
                    BSplineCurve3D given => given.IsRational && given.Weights.Any(w => w != given.Weights[0]),
                    BezierCurve3D given => given.IsRational && given.Weights.Any(w => w != given.Weights[0]),
                    _ => false,
                };
                if (side.Basis is not (BSplineCurve3D or BezierCurve3D) || rational)
                {
                    near = Failures.Get(trimmed.ToBSpline(options), () => "a free-form side's curve, approximated");
                    nearFit = 2 * FarCurveFit;
                }
                var offset = new OffsetCurve3D(trimmed, side.Normal * far, Direction3D.UnitZ);
                var farSpline = Failures.Get(offset.ToBSpline(options), () => "a free-form side's offset, approximated");
                farFit = 2 * FarCurveFit;
                var nearSpline = near as BSplineCurve3D ?? Failures.Get(near.ToBSpline(), () => "a free-form side's curve as a B-spline");
                // Where a corner's trim reaches past an end, both curves carried on along the side's run-on there (decision
                // 2936, rule C: its end's circle of curvature), the near curve along the run-on itself and the far along
                // its exact offset, each fitted as Bézier spans in the side's own parameter joined C1, so the surface's
                // rulings past the end are the taper's, point for point, as they are along the edge
                var (t0, t1) = (side.T0, side.T1);
                var before = lo < t0 ? 1.01 * (t0 - lo) + 1e-9 : 0;
                var after = hi > t1 ? 1.01 * (hi - t1) + 1e-9 : 0;
                if (before > 0 || after > 0)
                {
                    // The far curve's end and its derivative there made the exact offset's, so its run-on joins it C1
                    farSpline = Pinned(farSpline, before > 0 ? side.Offset(t0, far) : null, after > 0 ? side.Offset(t1, far) : null);
                    nearSpline = Carried(nearSpline, before, after, u => side.At(u).P, nearFit / 4);
                    farSpline = Carried(farSpline, before, after, u => side.Offset(u, far).O, FarCurveFit / 2);
                }
                side.Surface = RuledBetween(nearSpline, (BSplineCurve3D)farSpline.Translated(lift));
                side.Param = (u, fraction) => (u, fraction);
                break;
            }
        }
        // The surface must be the side's, at the near end, halfway and at the far end, densely: at 64 steps along, and,
        // where the surface is a B-spline, at four points of each of its spans
        var along = Enumerable.Range(0, 65).Select(k => side.T0 + (side.T1 - side.T0) * k / 64.0).ToList();
        // and along what it's carried on past its ends (decision 2936)
        if (lo < side.T0)
            along.AddRange(Enumerable.Range(0, 9).Select(k => lo + (side.T0 - lo) * k / 9.0));
        if (hi > side.T1)
            along.AddRange(Enumerable.Range(1, 9).Select(k => side.T1 + (hi - side.T1) * k / 9.0));
        if (side.Kind == SideKind.Free && side.Surface is BSplineSurface spline)
        {
            var knots = spline.UKnots.Where(k => k >= side.T0 && k <= side.T1).ToList();
            for (int k = 0; k + 1 < knots.Count; k++)
                for (int q = 1; q <= 4; q++)
                    along.Add(knots[k] + (knots[k + 1] - knots[k]) * q / 5);
        }
        foreach (var u in along)
            foreach (var (fraction, fit) in (ReadOnlySpan<(double, double)>)[(0, nearFit), (0.5, Math.Max(nearFit, farFit)), (1, farFit)])
            {
                var (s, t) = side.Param!(u, fraction);
                var truth = TruePoint(side, u, fraction, far);
                var miss = side.Surface!.Evaluate(s, t).DistanceTo(new Point3D(truth.X + fraction * lift.X, truth.Y + fraction * lift.Y, fraction * lift.Z));
                if (!(miss <= fit))
                    throw new RuledFailure(string.Create(CultureInfo.InvariantCulture,
                        $"a {side.Kind.ToString().ToLowerInvariant()} side's surface strays {miss:G3} mm from the taper's {fraction:G2} of the way along"));
            }
    }

    // A B-spline carried on past each end, `before` and `after` further in its parameter, along `truth` (the side's run-on,
    // or its offset; decision 2936): in Bézier spans of the curve's degree (5 at least), each turning through a quarter
    // of a radian at most, its first two poles fixed by the end it continues (its point and derivative there) and the rest
    // fitted to the run-on by least squares, joined with the knot one less than the degree deep. The join is C1 exactly,
    // as the span shares the end's first derivative, so the pole the full-depth knot would add is the one removed: the
    // surface ruled on it stays C1, which the kernel's offset needs (a C0 surface is refused). A run-on is a circle, which
    // no polynomial span is, so each is fitted within `within` of it, measured between the fit's samples too, the spans
    // halved until it is (64 at most; past that the surface's dense check, which covers the run-on, refuses it)
    private static BSplineCurve3D Carried(BSplineCurve3D curve, double before, double after, Func<double, Flat> truth, double within)
    {
        if (curve.IsRational && curve.Weights.Any(w => w != curve.Weights[0]))
            throw new RuledFailure("a rational free-form side can't be carried on past its end exactly");
        if (curve.IsPeriodic)
            curve = curve.WithNonPeriodic();
        if (curve.Degree < 5)
            curve = curve.WithDegree(5);
        var p = curve.Degree;
        var (poles, knots, depths) = (curve.ControlPoints.ToList(), curve.Knots.ToList(), curve.Multiplicities.ToList());
        if (depths[0] != p + 1 || depths[^1] != p + 1)
            throw new RuledFailure("a free-form side's B-spline isn't clamped at its ends, so it can't be carried on past them");
        var z = poles[0].Z;
        // The run-on's turning over a length of parameter, from its points, for how many spans it needs
        int SpansOver(double from, double to)
        {
            var (a, m, b) = (truth(from), truth((from + to) / 2), truth(to));
            var chord = (b - a).Length;
            var sag = chord > 0 ? Math.Abs((b - a).Cross(m - a)) / chord : 0;
            var turn = chord > 0 ? 8 * sag / chord : 0;
            return Math.Clamp((int)Math.Ceiling(turn / 0.25), 1, 64);
        }
        double[] Basis(double t)
        {
            var basis = new double[p + 1];
            for (int i = 0; i <= p; i++)
                basis[i] = Binomial(p, i) * Math.Pow(t, i) * Math.Pow(1 - t, p - i);
            return basis;
        }
        // Poles 2 to p of a span from `from` to `to` (t = 0 to 1), given its first two, fitted to the run-on, and how far
        // the span strays from it, at the samples and halfway between them
        (Point3D[] Poles, double Strays) Fit(Point3D p0, Point3D p1, double from, double to)
        {
            const int samples = 24;
            var unknown = p - 1;
            var normal = new double[unknown, unknown];
            var (rx, ry) = (new double[unknown], new double[unknown]);
            for (int j = 1; j <= samples; j++)
            {
                var t = j / (double)samples;
                var basis = Basis(t);
                var target = truth(from + (to - from) * t);
                var (tx, ty) = (target.X - basis[0] * p0.X - basis[1] * p1.X, target.Y - basis[0] * p0.Y - basis[1] * p1.Y);
                for (int a = 0; a < unknown; a++)
                {
                    for (int b = 0; b < unknown; b++)
                        normal[a, b] += basis[a + 2] * basis[b + 2];
                    rx[a] += basis[a + 2] * tx;
                    ry[a] += basis[a + 2] * ty;
                }
            }
            var (xs, ys) = (Solve(normal, rx), Solve(normal, ry));
            Point3D[] span = [p0, p1, .. Enumerable.Range(0, unknown).Select(a => new Point3D(xs[a], ys[a], z))];
            double strays = 0;
            for (int j = 1; j <= 2 * samples; j++)
            {
                var t = j / (2.0 * samples);
                var basis = Basis(t);
                var (x, y) = (0.0, 0.0);
                for (int i = 0; i <= p; i++)
                    (x, y) = (x + basis[i] * span[i].X, y + basis[i] * span[i].Y);
                var target = truth(from + (to - from) * t);
                strays = Math.Max(strays, Math.Sqrt((x - target.X) * (x - target.X) + (y - target.Y) * (y - target.Y)));
            }
            return (span, strays);
        }
        if (after > 0)
        {
            var last = knots[^1];
            for (var spans = SpansOver(last, last + after); ; spans *= 2)
            {
                var (carried, at, deep) = (new List<Point3D>(poles), new List<double>(knots), new List<int>(depths));
                var step = after / spans;
                deep[^1] = p - 1;
                double strays = 0;
                for (int n = 0; n < spans; n++)
                {
                    var from = last + n * step;
                    // The end continued: its point, and its derivative there (the curve's own, then the span before's)
                    var end = carried[^1];
                    var d = n == 0 ? curve.Derivatives(from, 1).FirstDerivative : (p / step) * (carried[^1] - carried[^2]);
                    var (span, off) = Fit(end, end + (step / p) * d, from, from + step);
                    strays = Math.Max(strays, off);
                    // (the end pole the span starts from is the one the C1 join removes, as its knot is one less deep)
                    carried.RemoveAt(carried.Count - 1);
                    carried.AddRange(span.Skip(1));
                    at.Add(from + step);
                    deep.Add(n == spans - 1 ? p + 1 : p - 1);
                }
                if (strays <= within || spans >= 64)
                {
                    (poles, knots, depths) = (carried, at, deep);
                    break;
                }
            }
        }
        if (before > 0)
        {
            var first = knots[0];
            for (var spans = SpansOver(first - before, first); ; spans *= 2)
            {
                var (carried, at, deep) = (new List<Point3D>(poles), new List<double>(knots), new List<int>(depths));
                var step = before / spans;
                deep[0] = p - 1;
                double strays = 0;
                for (int n = 0; n < spans; n++)
                {
                    // Spans fitted backwards from the start: in reversed parameter, then put in order
                    var to = first - n * step;
                    var start = carried[0];
                    var d = n == 0 ? curve.Derivatives(to, 1).FirstDerivative : (p / step) * (carried[1] - carried[0]);
                    var (reversed, off) = Fit(start, start + (-step / p) * d, to, to - step);
                    strays = Math.Max(strays, off);
                    carried.RemoveAt(0);
                    carried.InsertRange(0, Enumerable.Reverse(reversed.Skip(1)));
                    at.Insert(0, to - step);
                    deep.Insert(0, n == spans - 1 ? p + 1 : p - 1);
                }
                if (strays <= within || spans >= 64)
                {
                    (poles, knots, depths) = (carried, at, deep);
                    break;
                }
            }
        }
        return new BSplineCurve3D([.. poles], [.. knots], [.. depths], p);
    }

    private static double Binomial(int n, int k)
    {
        double value = 1;
        for (int i = 1; i <= k; i++)
            value = value * (n - k + i) / i;
        return value;
    }

    // Gaussian elimination with partial pivoting, for the small normal equations of a run-on's fit
    private static double[] Solve(double[,] matrix, double[] right)
    {
        var n = right.Length;
        var (a, b) = ((double[,])matrix.Clone(), (double[])right.Clone());
        for (int c = 0; c < n; c++)
        {
            var pivot = c;
            for (int r = c + 1; r < n; r++)
                if (Math.Abs(a[r, c]) > Math.Abs(a[pivot, c]))
                    pivot = r;
            if (a[pivot, c] == 0)
                throw new RuledFailure("a free-form side's run-on couldn't be fitted");
            if (pivot != c)
            {
                for (int k = 0; k < n; k++)
                    (a[c, k], a[pivot, k]) = (a[pivot, k], a[c, k]);
                (b[c], b[pivot]) = (b[pivot], b[c]);
            }
            for (int r = c + 1; r < n; r++)
            {
                var f = a[r, c] / a[c, c];
                for (int k = c; k < n; k++)
                    a[r, k] -= f * a[c, k];
                b[r] -= f * b[c];
            }
        }
        var x = new double[n];
        for (int r = n - 1; r >= 0; r--)
        {
            var sum = b[r];
            for (int k = r + 1; k < n; k++)
                sum -= a[r, k] * x[k];
            x[r] = sum / a[r, r];
        }
        return x;
    }

    // A B-spline's ends and first derivatives there pinned to those given (the exact offset's, where the fit only comes
    // within its tolerance of them), by its end poles and the poles beside them: a clamped B-spline's end is its end pole,
    // and its derivative there p / (t − t′) times the difference of the two end poles, t′ the knot before the end's
    private static BSplineCurve3D Pinned(BSplineCurve3D curve, (Flat O, Flat DO)? start, (Flat O, Flat DO)? end)
    {
        if (curve.IsRational && curve.Weights.Any(w => w != curve.Weights[0]))
            throw new RuledFailure("a rational free-form side can't be carried on past its end exactly");
        // Four poles at least, so pinning both ends moves different poles
        while (curve.ControlPoints.Count < 4)
            curve = curve.WithDegree(curve.Degree + 1);
        var p = curve.Degree;
        var poles = curve.ControlPoints.ToList();
        var knots = curve.KnotSequence;
        var z = poles[0].Z;
        if (start is { } s)
        {
            poles[0] = new Point3D(s.O.X, s.O.Y, z);
            var step = (knots[p + 1] - knots[1]) / p;
            poles[1] = new Point3D(s.O.X + step * s.DO.X, s.O.Y + step * s.DO.Y, z);
        }
        if (end is { } e)
        {
            var n = poles.Count - 1;
            poles[n] = new Point3D(e.O.X, e.O.Y, z);
            var step = (knots[n + p] - knots[n]) / p;
            poles[n - 1] = new Point3D(e.O.X - step * e.DO.X, e.O.Y - step * e.DO.Y, z);
        }
        return new BSplineCurve3D([.. poles], [.. curve.Knots], [.. curve.Multiplicities], p);
    }

    // The ruled surface between two curves of the same parameter (GeomFill's, which unifies their knots without
    // reparametrising them)
    private static Surface RuledBetween(BSplineCurve3D near, BSplineCurve3D far)
    {
        var nearEdge = Failures.Get(Edge.FromCurve(near), () => "side's near curve");
        var farEdge = Failures.Get(Edge.FromCurve(far), () => "side's far curve");
        var ruled = Failures.Get(Sweeps.Ruled(nearEdge, farEdge), () => "ruled side").Shape;
        if (!ruled.TryGetSurface(out var surface) || surface is null)
            throw new RuledFailure("a ruled side has no surface");
        return surface;
    }

    // A free-form side moved by d stays a curve with no cusp only while 1 + κ·d > 0 everywhere along it, κ its curvature
    // signed positive where it is convex (where it turns about its region): past that its offset folds back, and its ruled
    // side with it
    private static void CheckNoFold(Side side, double far)
    {
        const int steps = 512;
        for (int k = 0; k <= steps; k++)
        {
            var u = side.T0 + (side.T1 - side.T0) * k / steps;
            if (!(1 + Convexity(side, u) * far > 1e-6))
                throw new RuledFailure("a free-form side's offset folds back on itself, as it curves more tightly than the taper moves it");
        }
    }

    // A side's curvature at u, signed positive where it is convex: its offset by s outward then runs 1 + κ·s times as fast
    // as the side (Offset's derivative is the side's times that), so moved in by more than its radius it folds, and moved
    // out it never does. (K3d's sign was the other way round, so the fold guard refused convex sides moved out, which never
    // fold, and passed convex sides moved in past their radius: the blob widening 15°, slanted, was lofted for a fold it
    // hasn't; the K3e sweep, decision 2938)
    private static double Convexity(Side side, double u)
    {
        var (_, d1, d2) = side.At(u);
        var speed = d1.Length;
        return side.Normal * d1.Cross(d2) / (speed * speed * speed);
    }

    // ---- The edges and faces ----

    // The corner's edge, one for both sides it bounds: the ruling from the vertex where it's smooth, a straight trim between
    // two lines, else the trim fitted through its crossings; and its near and far vertices
    private static void BuildCorner(Corner corner, double far, Vector3D lift, Vertex? sharedNear)
    {
        var (a, b) = (corner.A, corner.B);
        Point3D Lifted(Flat p, double fraction) => new(p.X + fraction * lift.X, p.Y + fraction * lift.Y, fraction * lift.Z);
        var bottom = Lifted(a.At(corner.U[0]).P, 0);
        var topA = Lifted(TruePoint(a, corner.U[^1], 1, far), 1);
        var topB = Lifted(TruePoint(b, corner.W[^1], 1, far), 1);
        var top = new Point3D((topA.X + topB.X) / 2, (topA.Y + topB.Y) / 2, (topA.Z + topB.Z) / 2);
        corner.NearVertex = sharedNear ?? Vertex.VertexAt(bottom);
        corner.FarVertex = Vertex.VertexAt(top);
        Curve3D curve;
        Interval range;
        double scale;
        if (corner.Heights.Count == 2)
        {
            // Straight: a line, its parameter its length
            var length = bottom.DistanceTo(top);
            curve = new LineCurve3D(bottom, (top - bottom).Normalized().ToDirection());
            (range, scale) = (new Interval(0, length), length);
        }
        else
        {
            var points = corner.Heights.Select((h, j) => Lifted(TruePoint(a, corner.U[j], h, far), h)).ToArray();
            var made = GeometryOperations.Interpolate(points, new InterpolationOptions { Parameters = [.. corner.Heights], Tolerance = 1e-13 });
            curve = made.TryKeep(out var spline) ? spline : throw new RuledFailure("a corner's trim couldn't be interpolated");
            (range, scale) = (new Interval(0, 1), 1);
        }
        // Its curve on each side's surface, in that surface's parameters: (u, φ) mapped as the surface takes them
        Curve2D On(Side side, List<double> values)
        {
            var points = corner.Heights.Select((h, j) => { var (s, t) = side.Param!(values[j], h); return new Point2D(s, t); }).ToList();
            return Interpolated(points, corner.Heights, scale);
        }
        (corner.OnA, corner.OnB) = (On(a, corner.U), On(b, corner.W));
        var onSurfaces = new List<(Curve2D, Surface)>();
        if (ReferenceEquals(a, b))
        {
            // One side meets itself (a wire of one edge): a seam, the curve as the edge runs forward on the face first
            var (high, low) = a.Sense > 0 ? (corner.OnA, corner.OnB) : (corner.OnB, corner.OnA);
            var (first, second) = a.Up ? (high, low) : (low, high);
            onSurfaces.Add((first, a.Surface!));
            onSurfaces.Add((second, a.Surface!));
        }
        else
        {
            onSurfaces.Add((corner.OnA, a.Surface!));
            onSurfaces.Add((corner.OnB, b.Surface!));
        }
        corner.Edge = Failures.Get(Edge.FromCurves(curve, range, corner.NearVertex, corner.FarVertex, onSurfaces, EdgeTolerance), () => "corner's edge");
    }

    // Side's face: its near and far edges, between its trims, and the corners' edges, bounded anticlockwise in its
    // parameters, then turned to face out of the wire's region
    private static void BuildSide(Side side, List<Corner> corners, double far, Vector3D lift)
    {
        var (start, end) = (corners[(side.Index + corners.Count - 1) % corners.Count], corners[side.Index]);
        // The trims at the smaller and larger parameter: the side starts at one corner (its B) and ends at the other (A)
        var (low, high) = side.Sense > 0 ? (start, end) : (end, start);
        var (lows, highs) = side.Sense > 0 ? (start.W, end.U) : (end.U, start.W);
        if (side.IsRound)
        {
            // A round is its apex at the profile, an edge only in the cone's parameters, and its arc at the far end
            var (s0, t0) = side.Param!(lows[0], 0);
            var (s1, _) = side.Param!(highs[0], 0);
            var apex = new LineCurve2D(new Point2D(0, t0), new Direction2D(1, 0));
            side.Near = Failures.Get(Edge.Degenerate(low.NearVertex, apex, side.Surface!, new Interval(s0, s1), EdgeTolerance), () => "a round's apex");
            var frame = side.RoundFrame;
            Curve3D arc = side.Surface is ConicalSurface
                ? new CircleCurve3D(new Frame3D(new Point3D(frame.Origin.X + lift.X, frame.Origin.Y + lift.Y, lift.Z), frame.ZDirection, frame.XDirection), side.Away * far)
                : ((BSplineSurface)side.Surface!).VIsoCurve(1);
            try
            {
                side.Far = MakeAlong(side, arc, 1, lows[^1], highs[^1], low.FarVertex, high.FarVertex);
            }
            // An arc of a radius near the edges' tolerance can't be an edge (a spike's tip turning 177° rounded at 4.1e-8
            // mm wasn't; at 5.5e-8 it was): said so, as its corner kept sharp would lie past the tolerance from it
            catch (ModelingException e)
            {
                throw new RuledFailure(string.Create(CultureInfo.InvariantCulture,
                    $"a corner turning {(side.T1 - side.T0) * 180 / Math.PI:G4}° would be rounded at the far end by an arc of radius only {Math.Abs(far):G3} mm, too small to be an edge ({e.Error.Code}), and kept sharp it would lie {Math.Abs(far) * (1 / Math.Cos((side.T1 - side.T0) / 2) - 1):G3} mm from the true offset"));
            }
        }
        else
        {
            var (nearCurve, farCurve) = EndCurves(side, far, lift);
            side.Near = MakeAlong(side, nearCurve, 0, lows[0], highs[0], low.NearVertex, high.NearVertex);
            side.Far = MakeAlong(side, farCurve, 1, lows[^1], highs[^1], low.FarVertex, high.FarVertex);
        }

        // The boundary: near (low to high), the high trim up, far back, the low trim down; reversed where the surface's
        // second parameter falls along the length
        var loop = new List<Edge> { side.Near, high.Edge, side.Far.Reversed(), low.Edge.Reversed() };
        if (!side.Up)
            loop = [.. Enumerable.Reverse(loop).Select(e => e.Reversed())];
        var boundary = Failures.Get(Wire.FromEdges(loop), () => "side's wire");
        var face = Failures.Get(Face.FromSurface(side.Surface!, boundary: boundary, checkResult: false), () => "side's face");
        // Out of the wire's region: the surface's normal at the middle against the side's outward normal there
        var middle = (side.T0 + side.T1) / 2;
        var (sm, tm) = side.Param!(middle, 0.5);
        var d = side.Surface!.Derivatives(sm, tm, 1);
        var normal = d.DerivativeU.Cross(d.DerivativeV);
        var outward = side.NormalAt(middle);
        side.Face = normal.X * outward.X + normal.Y * outward.Y > 0 ? face : face.Reversed();
    }

    // The side's curves at the near and far ends, each with the side's parameter u as its own (an oblique cone's, the
    // B-spline's parameter)
    private static (Curve3D Near, Curve3D Far) EndCurves(Side side, double far, Vector3D lift)
    {
        switch (side.Kind)
        {
            case SideKind.Line:
            {
                var n = side.NormalAt(side.T0);
                var origin = side.Start - side.T0 * side.Along;
                var direction = new Direction3D(side.Along.X, side.Along.Y, 0);
                return (new LineCurve3D(new Point3D(origin.X, origin.Y, 0), direction),
                        new LineCurve3D(new Point3D(origin.X + far * n.X + lift.X, origin.Y + far * n.Y + lift.Y, lift.Z), direction));
            }
            case SideKind.Arc when side.Surface is ConicalSurface:
            {
                var circle = side.Circle;
                var top = new Point3D(circle.Origin.X + lift.X, circle.Origin.Y + lift.Y, lift.Z);
                var frame = new Frame3D(top, circle.Axis.Direction, circle.XAxis.Direction);
                return (new CircleCurve3D(circle), new CircleCurve3D(frame, side.Radius + side.Away * far));
            }
            default:
            {
                // The surface's own ends: its first parameter is u (a free-form side's) or the B-spline's (an oblique cone's)
                var surface = (BSplineSurface)side.Surface!;
                return (surface.VIsoCurve(0), surface.VIsoCurve(1));
            }
        }
    }

    // An edge of the side at one end of the length, between its trims there (parameters `from` and `to` of the side's),
    // on its curve there, carrying its curve on the side's surface (the caps are planes, on which a curve needs none)
    private static Edge MakeAlong(Side side, Curve3D curve, double fraction, double from, double to, Vertex first, Vertex last)
    {
        // At a fixed height each surface's first parameter runs with u: the plane's as u − T0 plus a constant, the cone's as
        // u itself, a free-form side's as u between its ends, and an oblique cone's as its B-spline's parameter, which is
        // its curves' too
        var (s0, t0) = side.Param!(from, fraction);
        var (s1, _) = side.Param!(to, fraction);
        // (a free-form side's B-spline iso-curve runs with s, which is u but past its ends, where it is carried on)
        var bySurface = side.Kind == SideKind.Free || (side.Kind == SideKind.Arc && side.Surface is BSplineSurface);
        var origin = side.Kind == SideKind.Line ? side.Param!(0, fraction).S : 0;
        Curve2D on = new LineCurve2D(new Point2D(origin, t0), new Direction2D(1, 0));
        var (a, b) = bySurface ? (s0, s1) : (from, to);
        return Failures.Get(Edge.FromCurves(curve, new Interval(a, b), first, last, [(on, side.Surface!)], EdgeTolerance), () => "side's edge");
    }

    // The outline's area at the far end: a wire of lines and arcs worked out by hand, one with no corner by Steiner's
    // formula (decision 2929), any other followed exactly (decision 2937), or, where it can't be, by the kernel's offset
    private double FarArea(int i)
    {
        var far = _far[i];
        if (_mitred[i] is { } mitred)
            return mitred.At(far).Area;
        if (_corners[i] == 0)
            return _areas[i] + _perimeters[i] * far + Math.PI * far * far;
        if (TraceOf(i) is not null)
        {
            try
            {
                return TracedFarArea(i);
            }
            catch (TraceLost lost)
            {
                throw new RuledFailure($"its outline couldn't be followed to the far end, as {lost.Message}");
            }
        }
        return At(i, MostPieces) is { Outcome: Outcome.Same } sample ? sample.Area : double.NaN;
    }
}
