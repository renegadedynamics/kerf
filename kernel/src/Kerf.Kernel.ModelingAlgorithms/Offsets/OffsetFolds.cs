// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether an offset still holds a part that folded over itself: a face moved further than the radius of a bend that is hollow on
/// the side it moves to (decision 87501). The moved surface turns back on itself there, in a swallow's tail whose points are
/// nearer the face than the distance, and the engine's offset kept it, valid, without a word.
/// </summary>
/// <remarks>
/// <para><b>What is proved.</b> At a point p of a face whose normal curvature towards the side it moves to is k, the point moved
/// by d &gt; 1 / k along the normal is nearer than d to the face: p isn't the face's nearest point to it, not even among those
/// round it. So the moved point has no place on the result's boundary. It is measured, not assumed: its distance to a
/// point of the face, and to the moved face as the result holds it. Only where the first is short of the distance by more than
/// the tolerance and the second is nothing is the result called wrong, so a failure is a proof. A bend the trimmed face doesn't
/// reach is never looked at, and one whose moved part the faces beside it cut away isn't found on the result.</para>
/// <para><b>Where the bends are</b> is bounded, not sampled (<see cref="OffsetBends"/>): every span of a face's surface is shown
/// not to bend tighter than the distance, or its bend is found, or the check says it couldn't tell (<see cref="Known.Unsure"/>). Samples
/// round those places, and a climb to the tightest, only say how tight. The round joins along the edges between two faces are asked
/// too, as an edge can bend tighter than either face, at points close enough that the edge turns little between them.</para>
/// </remarks>
internal static class OffsetFolds
{
    // Points a side of a span between knots
    private const int PerSpan = 4;

    // Points a side of a face, past which a span has two
    private const int Side = 160;

    // Moved points tried of one face, spread through those folded
    private const int Tried = 16;

    // Steps a side of the points an unsure face's offset is looked for at
    private const int Steps = 8;

    // Directions tried across a round join
    private const int Fan = 5;

    // The most a piece of a round join past its own middle may hold and the result still be made, with a warning, as a part of the distance cubed:
    // so it means the same at any size, and on a small block and a large plate alike. Of the round feet swept, those whose volume came right to 0.001
    // hold 3.6e-6 or less, and the least of the wrong ones 9.9e-6. 0 refuses every one
    private const double MostHeld = 5e-6;

    /// <summary>A place where a face, or the round join of an edge, bends towards the side it is moved to: its radius of
    /// curvature there, the point, the way it moves, and the point's parameters on a face.</summary>
    internal readonly record struct Bend(double Radius, Point3D At, Vector3D Way, Point2D? Uv = null);

    /// <summary>A fold the result holds: the face or edge whose offset it is and its tightest bend, the face of the result that
    /// holds it, the bend moved to the point nearest the input, that point, how far from the input it is, and other points as
    /// folded.</summary>
    internal readonly record struct Fold(Shape Source, Bend Tightest, Face Holds, Bend Bend, Point3D At, double Away, Point3D[] Others);

    /// <summary>The bends of one input tighter than the distance, found once however often a result is asked about, and the
    /// distances to its faces.</summary>
    internal sealed class Known(Shape input, double distance, IReadOnlyCollection<Face> openings, CancellationToken cancellationToken)
    {
        private readonly Dictionary<Shape, OffsetNearest[]> _near = new(ShapeComparer.Same);
        private List<(Shape Source, List<Bend> Bends)>? _folded;
        private readonly List<(Shape Source, List<(Point3D At, Vector3D Way)> Points)> _unsure = [];
        private FaceDistances? _moving;
        private readonly Dictionary<Shape, List<(Bend Bend, Point3D At, double Away)>> _moved = new(ShapeComparer.Same);

        /// <summary>Of the last result asked of (<see cref="Find"/>), the pieces of round joins past their middle that it holds and that are too
        /// small to refuse it for: the edge, its tightest bend, the piece's point nearest the input, how near, and what the piece holds, never
        /// put too low where it is sure.</summary>
        public List<(Shape Source, Bend Tightest, Point3D At, double Away, double Volume, bool Sure)> Small { get; } = [];

        public Shape Input => input;

        public double Distance => distance;

        public CancellationToken Cancel => cancellationToken;

        /// <summary>Each face and edge that bends tighter than the distance on the side it moves to, with where, the tightest first.</summary>
        public List<(Shape Source, List<Bend> Bends)> Folded => _folded ??= [.. OffsetFolds.Folded(input, distance, openings, _unsure, cancellationToken)];

        /// <summary>How far points are from the faces that are moved.</summary>
        public FaceDistances Moving => _moving ??= new FaceDistances(input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f))));

        /// <summary>The faces and edges it couldn't be told of whether they do, with points spread over each and the ways they move.</summary>
        public List<(Shape Source, List<(Point3D At, Vector3D Way)> Points)> Unsure
        {
            get
            {
                _ = Folded;
                return _unsure;
            }
        }

        /// <summary>The points of a source's bends spread through them, moved, and how near each is to it, the nearest first.</summary>
        public List<(Bend Bend, Point3D At, double Away)> Moved(Shape source, List<Bend> bends)
        {
            if (!_moved.TryGetValue(source, out List<(Bend Bend, Point3D At, double Away)>? moved))
            {
                double asked = Math.Abs(distance);
                OffsetNearest[] near = Near(source);
                _moved[source] = moved = [.. Spread(bends, asked).Select(b => (Bend: b, At: b.At.Translated(b.Way * asked)))
                                                                 .Select(b => (b.Bend, b.At, Away: near.Min(f => f.To(b.At)))).OrderBy(static b => b.Away)];
            }
            return moved;
        }

        public OffsetNearest[] Near(Shape source)
        {
            if (!_near.TryGetValue(source, out OffsetNearest[]? near))
            {
                _near[source] = near = [.. NearestFaces(input, source).Select(static f => new OffsetNearest(f))];
            }
            return near;
        }
    }

    /// <summary>
    /// The error naming the face (or edge) of the input whose moved surface folds over itself in
    /// <paramref name="result"/>, or null. <paramref name="images"/> says what became of a face or an edge; without it (a
    /// repair keeps none) every face of the result is asked. A fold no deeper than the engine's own fit is a warning, not an error,
    /// and so is a face whose bends couldn't be told (<c>offset.unverified</c>).
    /// </summary>
    internal static Diagnostic? Check(Known known, double tolerance, Shape result, Func<Shape, IEnumerable<Shape>>? images, string what) =>
        Find(known, tolerance, result, images) is not { } fold ? Untold(known, tolerance, result, images, what)
        : Slight(fold, known.Distance) ? Folding(fold, known.Distance, what)
        : Said(fold, known.Distance, what);

    /// <summary>The warning that some faces couldn't be told of, or null. One whose offset has no place in the result has nothing there that
    /// could fold, and isn't said (<see cref="NoPlace"/>); without <paramref name="images"/> that isn't known.</summary>
    internal static Diagnostic? Untold(Known known, double tolerance, Shape result, Func<Shape, IEnumerable<Shape>>? images, string what)
    {
        if (known.Unsure.Count == 0)
        {
            return null;
        }
        Shape[] told = [.. known.Unsure.Where(s => images is null || !NoPlace(known, s.Source, s.Points, tolerance, result, images)).Select(static s => s.Source)];
        return told.Length == 0 ? null
            : Diagnostic.Warning(OffsetDiagnostics.Unverified, $"{what} wasn't checked for folds everywhere: how tightly {(told[0].Type == ShapeKind.Face ? OffsetReach.Describe(told[0]) : "an edge")} bends couldn't be bounded, so its offset by {Number(Math.Abs(known.Distance))} may fold over itself.")
                .WithShapes(told);
    }

    /// <summary>The warning of the small pieces the last result asked of holds (<see cref="Known.Small"/>), with their total, or null. It is said beside
    /// whatever couldn't be checked, not instead.</summary>
    internal static Diagnostic? Pieces(Known known, string what)
    {
        if (known.Small.Count == 0)
        {
            return null;
        }
        var worst = known.Small.MaxBy(static p => p.Volume);
        double asked = Math.Abs(known.Distance), total = known.Small.Sum(static p => p.Volume);
        // Only the piece is spoken of: the result can be off elsewhere for another reason
        string much = !double.IsFinite(total) ? "of a volume that isn't known" : $"of {(known.Small.All(static p => p.Sure) ? "up to" : "about")} {total.ToString("G2", CultureInfo.CurrentCulture)} in volume";
        string pieces = known.Small.Count == 1 ? "a piece" : string.Create(CultureInfo.CurrentCulture, $"{known.Small.Count} pieces");
        Diagnostic warning = Diagnostic.Warning(OffsetDiagnostics.TooLarge,
                $"{what} still holds {pieces} of a round join, {much}{(known.Small.Count == 1 ? "" : " together")}, that should have been taken away{(known.Small.Count == 1 ? ":" : ", the largest")} at {Place(worst.At)}, only {Number(worst.Away)} from the surface, not {Number(asked)}. The join along an edge was moved past the middle of a hollow bend of radius {Number(worst.Tightest.Radius)}. A distance under {worst.Tightest.Radius.ToString("G12", CultureInfo.CurrentCulture)}, that radius, avoids it.")
            .WithShapes([.. known.Small.Select(static p => p.Source)])
            .WithValue("radius", worst.Tightest.Radius).WithValue("distance", asked).WithValue("nearest", worst.Away)
            .WithValue("pieces", known.Small.Count);
        return double.IsFinite(total) ? warning.WithValue("volume", total) : warning;
    }

    // Whether a face or an edge has no offset in the result, and rightly: a rounding moved in past its radius. That nothing is recorded as its
    // image isn't enough, as the engine can lose a face, or the record of one. Each of its moved points must be nearer than the distance to
    // the faces moved, which no point of a right offset is, or on what is recorded as the image of another face or edge, as where the
    // rounding is moved by its radius itself. One neither is a place its own offset should be
    private static bool NoPlace(Known known, Shape source, List<(Point3D At, Vector3D Way)> points, double tolerance, Shape result, Func<Shape, IEnumerable<Shape>> images)
    {
        if (points.Count == 0 || Made(source, images).Length > 0)
        {
            return false;
        }
        double asked = Math.Abs(known.Distance);
        double near = Math.Max(Math.Max(Tolerances.Linear, Math.Min(tolerance, 1e-3 * asked)), NearestFaces(known.Input, source).Max(static f => Tool.Tolerance(f)));
        FaceDistances? others = null;
        foreach (var (at, way) in points)
        {
            Cancellation.ThrowIfRequested(known.Cancel);
            Point3D moved = at.Translated(way * asked);
            if (known.Moving.To(moved) < asked - near)
            {
                continue;
            }
            if (others is null)
            {
                var held = new HashSet<Shape>(result.AllFaces().Select(static f => (Shape)f), ShapeComparer.Same);
                var of = new HashSet<Shape>(ShapeComparer.Same);
                foreach (Shape other in known.Input.AllFaces().Select(static f => (Shape)f).Concat(known.Input.AllEdges().Select(static e => (Shape)e)))
                {
                    if (!other.IsSame(source))
                    {
                        of.UnionWith(Made(other, images).Select(static f => (Shape)f).Where(held.Contains));
                    }
                }
                others = new FaceDistances(of.Select(static f => (Face)f));
            }
            if (!(others.To(moved) <= 4 * near))
            {
                return false;
            }
        }
        return true;
    }

    // The faces recorded as the images of a face or an edge
    private static Face[] Made(Shape source, Func<Shape, IEnumerable<Shape>> images) =>
        [.. images(source).SelectMany(static s => s.Type == ShapeKind.Face ? [(Face)s] : s.AllFaces()).Where(f => !f.IsSame(source))];

    // Whether a fold is no deeper than the engine's own fit of an offset (1e-5, as the pipes round its edges are fitted)
    private static bool Slight(in Fold fold, double distance)
    {
        double asked = Math.Abs(distance);
        return asked - fold.Away <= Math.Min(1e-3 * asked, Math.Max(1e-5, 1e-5 * asked));
    }

    // A slight fold as a warning
    private static Diagnostic Folding(in Fold fold, double distance, string what)
    {
        double asked = Math.Abs(distance);
        return Diagnostic.Warning(OffsetDiagnostics.TooLarge,
                $"{what} folds over itself slightly: {Which(fold)} was moved {Number(asked)} into a hollow bend of radius {Number(fold.Tightest.Radius)}, at {Place(fold.Tightest.At)}. At {Place(fold.At)} it is {(asked - fold.Away).ToString("G2", CultureInfo.CurrentCulture)} too near. Up to {Radius(fold)}, that radius, it doesn't fold.")
            .WithShapes([fold.Source])
            .WithValue("radius", fold.Tightest.Radius).WithValue("distance", asked).WithValue("nearest", fold.Away);
    }

    private static string Which(in Fold fold) => fold.Source.Type == ShapeKind.Face ? OffsetReach.Describe(fold.Source) : "the round join along an edge";

    private static string Radius(in Fold fold) => fold.Tightest.Radius.ToString("G12", CultureInfo.CurrentCulture);

    /// <summary>A fold as the error <c>offset.too-large</c>.</summary>
    internal static Diagnostic Said(in Fold fold, double distance, string what)
    {
        double asked = Math.Abs(distance);
        return Diagnostic.Error(OffsetDiagnostics.TooLarge,
                $"{what} is wrong: {Which(fold)} was moved {Number(asked)} into a hollow bend of radius {Number(fold.Tightest.Radius)}, at {Place(fold.Tightest.At)}, so its offset folds over itself there: at {Place(fold.At)} it is only {Number(fold.Away)} from the face. Up to {Radius(fold)}, that radius, it doesn't fold.")
            .WithShapes([fold.Source])
            .WithValue("radius", fold.Tightest.Radius).WithValue("distance", asked).WithValue("nearest", fold.Away);
    }

    /// <summary>Whether a diagnostic is this check's, not a face's past its centre, which has the same code.</summary>
    internal static bool Said(Diagnostic diagnostic) => diagnostic.Code == OffsetDiagnostics.TooLarge && diagnostic.TryGetValue("nearest", out _);

    /// <summary>A fold the result holds, or null, as <see cref="Check"/>. One no deeper than the engine's fit (<see cref="Slight"/>) is given only where
    /// there is none deeper, so that it hides neither a fold nor a small piece (<see cref="Known.Small"/>).</summary>
    internal static Fold? Find(Known known, double tolerance, Shape result, Func<Shape, IEnumerable<Shape>>? images)
    {
        double asked = Math.Abs(known.Distance);
        known.Small.Clear();
        Fold? slight = null;
        foreach (var (source, bends) in known.Folded)
        {
            Face[] made = images is null
                ? [.. result.AllFaces()]
                : Made(source, images);
            if (made.Length == 0)
            {
                continue;
            }
            double on = Math.Max(Tolerances.Linear, made.Max(static f => Tool.Tolerance(f)));
            // A moved point this near the face or nearer is the result's to its tolerance
            double least = asked - on - Math.Max(Tolerances.Linear, Math.Min(tolerance, 1e-3 * asked));
            // The nearest first: the first the result holds is the worst
            var folded = known.Moved(source, bends).Where(b => b.Away < least && b.Away > 2 * on).ToList();
            var held = Array.ConvertAll(made, static f => new Held(f));
            // A point δ too near is δ or more from every point of a right result, so one within a part of that is on this one: the
            // face's tolerance alone can be less than what the distance to it is found to
            double Near(double away) => Math.Max(on, Math.Min(0.25 * (asked - away), 1e-5 * asked));
            Fold? found = null;
            foreach (var (bend, moved, away) in folded)
            {
                Cancellation.ThrowIfRequested(known.Cancel);
                foreach (Held face in held)
                {
                    if (face.Holds(bend, moved, Near(away)))
                    {
                        found = new Fold(source, bends[0], face.Face, bend, moved, away, [.. folded.Where(b => b.At != moved && face.Holds(b.Bend, b.At, Near(b.Away))).Select(static b => b.At)]);
                        break;
                    }
                }
                if (found is not null)
                {
                    break;
                }
            }
            if (found is { } deep && !Slight(deep, known.Distance))
            {
                return deep;
            }
            slight ??= found;
            // The ways tried across a round join can all miss what is left of its fold, a band as narrow as the faces beside it leave: the
            // join's own faces in the result are asked too. A piece found only so can be next to nothing, and is then said, not refused
            if (source.Type == ShapeKind.Edge && images is not null && Left(known, source, made, on, least) is { } left)
            {
                var at = new Fold(source, bends[0], left.Holds, bends[0], left.At, left.Away, left.Others);
                bool barely = Slight(at, known.Distance);
                if (barely && found is not null)
                {
                    // The same slight fold, found both ways
                    continue;
                }
                var (volume, sure) = Holding(known, (Edge)source, made, least);
                if (!(volume > MostHeld * asked * asked * asked))
                {
                    known.Small.Add((source, bends[0], left.At, left.Away, volume, sure));
                    continue;
                }
                if (!barely)
                {
                    return at;
                }
                slight ??= at;
            }
        }
        return slight;
    }

    // Of points of the faces a round join left in the result the one nearest the edge's loop, if that is nearer than the least it may be, with the
    // same face's others as near; or null. The loop is of the edge's faces, so nearer it than the distance is too near them, and past the join's middle
    // it is what is nearest; measured to the faces, nine bosses on one top took 2.6 times as long. A fold is deepest where it is cut, on an edge of the face, so a band of any
    // width has its deepest points among those of its edges
    private static (Face Holds, Point3D At, double Away, Point3D[] Others)? Left(Known known, Shape source, Face[] made, double on, double least)
    {
        Func<Point3D, double> away = AwayFrom(known.Input, source);
        (Face Holds, Point3D At, double Away, Point3D[] Others)? worst = null;
        foreach (Face face in made)
        {
            Cancellation.ThrowIfRequested(known.Cancel);
            var tooNear = Points(face).Select(at => (At: at, Away: away(at))).Where(p => p.Away < least && p.Away > 2 * on).OrderBy(static p => p.Away).ToList();
            if (tooNear.Count > 0 && (worst is not { } before || tooNear[0].Away < before.Away))
            {
                worst = (face, tooNear[0].At, tooNear[0].Away, [.. tooNear.Skip(1).Take(Tried).Select(static p => p.At)]);
            }
        }
        return worst;
    }

    // The distance from a point to the loops of its two faces that an edge is in, no less than it is: a boss's foot can be of several edges, and what is
    // left of one's join lie nearest another. To the nearest of points along each, and from there to the nearest between its neighbours
    private static Func<Point3D, double> AwayFrom(Shape input, Shape edge)
    {
        var loops = new HashSet<Shape>(ShapeComparer.Same) { edge };
        foreach (Wire wire in NearestFaces(input, edge).SelectMany(static f => f.AllWires()).Where(w => w.AllEdges().Any(e => e.IsSame(edge))))
        {
            loops.UnionWith(wire.AllEdges().Where(static e => !e.IsDegenerate).Select(static e => (Shape)e));
        }
        var curves = new List<(EdgeCurveAdaptor Curve, double[] At, Point3D[] Points)>();
        foreach (Shape loop in loops)
        {
            var curve = new EdgeCurveAdaptor((Edge)loop);
            double[] ts = Samples(curve, curve.FirstParameter(), curve.LastParameter());
            double[] at = [.. ts.Zip(ts.Skip(1), static (a, b) => Enumerable.Range(0, 4).Select(k => a + (b - a) * k / 4)).SelectMany(static t => t), ts[^1]];
            curves.Add((curve, at, [.. at.Select(curve.Value)]));
        }
        return point => Math.Sqrt(curves.Min(c => Squared(c.Curve, c.At, c.Points, point)));

        static double Squared(EdgeCurveAdaptor curve, double[] at, Point3D[] points, Point3D point)
        {
            int best = 0;
            double least = double.PositiveInfinity;
            for (int i = 0; i < points.Length; i++)
            {
                double away = points[i].DistanceSquaredTo(point);
                if (away < least)
                {
                    (best, least) = (i, away);
                }
            }
            // Then by thirds
            double from = at[Math.Max(0, best - 1)], to = at[Math.Min(at.Length - 1, best + 1)];
            for (int k = 0; k < 40; k++)
            {
                double a = from + (to - from) / 3, b = to - (to - from) / 3, onA = curve.Value(a).DistanceSquaredTo(point), onB = curve.Value(b).DistanceSquaredTo(point);
                least = Math.Min(least, Math.Min(onA, onB));
                (from, to) = onA < onB ? (from, b) : (a, to);
            }
            return least;
        }
    }

    // Points of a face: along its edges, midway between those, and over its parameters
    private static List<Point3D> Points(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        var within = new FClass2d(face, Math.Max(Tolerances.Linear, Tool.Tolerance(face)));
        List<Point2D> at = AlongEdges(face, Steps);
        int along = at.Count;
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        IEnumerable<Point2D> inside = Enumerable.Range(0, along).Select(k => new Point2D((at[k].X + at[(k + along / 2) % along].X) / 2, (at[k].Y + at[(k + along / 2) % along].Y) / 2))
            .Concat(Enumerable.Range(0, Steps * Steps).Select(k => new Point2D(u0 + (u1 - u0) * (k / Steps + 0.5) / Steps, v0 + (v1 - v0) * (k % Steps + 0.5) / Steps)));
        at.AddRange(inside.Where(p => within.Perform(p) == Containment.In).ToList());
        return at.ConvertAll(p => surface.Value(p.X, p.Y));
    }

    // The parameters of points along a face's edges, steps of each
    private static List<Point2D> AlongEdges(Face face, int steps)
    {
        var at = new List<Point2D>();
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve && double.IsFinite(first) && double.IsFinite(last))
            {
                at.AddRange(Enumerable.Range(0, steps + 1).Select(k => curve.Value(first + (last - first) * k / steps)));
            }
        }
        return at;
    }

    // What the part of a round join's faces past its middle holds, and whether it is surely no less
    private static (double Volume, bool Sure) Holding(Known known, Edge edge, Face[] made, double least)
    {
        double asked = Math.Abs(known.Distance);
        Func<Point3D, double> away = AwayFrom(known.Input, edge);
        double Short(Point3D at) => asked - away(at);
        var curve = new EdgeCurveAdaptor(edge);
        // Round a whole circle of radius R the join is a ring of tube t, and its part past the axis a spindle: at a height s from the circle's plane it is
        // √(t² − s²) − R wide, and it comes to a point at √(t² − R²). What it holds is the spindle from there to the least height the
        // result's faces keep of it, whatever shape cuts it
        if (curve.GetType() == CurveKind.Circle && Math.Abs(Math.Abs(curve.LastParameter() - curve.FirstParameter()) - 2 * Math.PI) < 1e-9)
        {
            curve.D2(curve.FirstParameter(), out Point3D p, out Vector3D d1, out Vector3D d2);
            Point3D centre = p.Translated(d2);
            double radius = d2.Magnitude, point = Math.Sqrt(Math.Max(0, asked * asked - radius * radius)), lowest = point;
            Vector3D axis = d1.Cross(d2) * (1 / (radius * radius));
            foreach (Face face in made)
            {
                var surface = new FaceSurfaceAdaptor(face, false);
                foreach (Point2D uv in AlongEdges(face, 64))
                {
                    Vector3D from = surface.Value(uv.X, uv.Y) - centre;
                    double height = Math.Abs(from.Dot(axis)), wide = (from - axis * from.Dot(axis)).Magnitude;
                    if (height < lowest && Math.Abs(wide - (Math.Sqrt(asked * asked - height * height) - radius)) < 1e-4 * asked)
                    {
                        lowest = height;
                    }
                }
            }
            if (lowest < point)
            {
                // A hundredth more, as the least height is of points of the edges
                lowest = Math.Max(0, lowest - 0.01 * (point - lowest));
                double sum = 0;
                const int n = 256;
                for (int k = 0; k < n; k++)
                {
                    double s = lowest + (point - lowest) * (k + 0.5) / n, wide = Math.Sqrt(asked * asked - s * s) - radius;
                    sum += Math.PI * wide * wide * (point - lowest) / n;
                }
                return (sum, true);
            }
        }
        // Else each bit of the part that is too near, by how much it is: a point of the piece lies on the way back from a bit of it by no more than that,
        // and mostly on two such ways, one from each side, so half the sum. Round a whole circle that is twice what the piece holds. It is an estimate, not
        // a bound: the bits are of a grid, and near where faces cut the piece a point can lie on one way alone
        double held = 0;
        foreach (Face face in made)
        {
            held += Bits(face) / 2;
        }
        return (held > 0 ? held : double.NaN, false);

        double Bits(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face, false);
            var within = new FClass2d(face, Math.Max(Tolerances.Linear, Tool.Tolerance(face)));
            List<Point2D> tooNear = AlongEdges(face, 32).FindAll(p => Short(surface.Value(p.X, p.Y)) > asked - least);
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            (double u2, double u3, double v2, double v3) = (u0, u1, v0, v1);
            double sum = 0;
            // The grid closes in on the part, which can be a sliver of the face
            const int side = 24;
            for (int pass = 0; pass < 8; pass++)
            {
                Cancellation.ThrowIfRequested(known.Cancel);
                double du = (u3 - u2) / side, dv = (v3 - v2) / side;
                var found = new List<Point2D>(tooNear);
                sum = 0;
                int hits = 0;
                for (int k = 0; k < side * side; k++)
                {
                    var uv = new Point2D(u2 + du * (k / side + 0.5), v2 + dv * (k % side + 0.5));
                    if (within.Perform(uv) != Containment.In)
                    {
                        continue;
                    }
                    surface.D1(uv.X, uv.Y, out Point3D at, out Vector3D su, out Vector3D sv);
                    double less = Short(at);
                    if (less > asked - least)
                    {
                        found.Add(uv);
                        sum += less * su.Cross(sv).Magnitude * du * dv;
                        hits++;
                    }
                }
                if (hits >= side * side / 8 || found.Count == 0)
                {
                    break;
                }
                u2 = Math.Max(u0, found.Min(static p => p.X) - du);
                u3 = Math.Min(u1, found.Max(static p => p.X) + du);
                v2 = Math.Max(v0, found.Min(static p => p.Y) - dv);
                v3 = Math.Min(v1, found.Max(static p => p.Y) + dv);
            }
            return sum;
        }
    }

    /// <summary>The face itself, or an edge's two faces.</summary>
    internal static Face[] NearestFaces(Shape input, Shape source) =>
        source.Type == ShapeKind.Face ? [(Face)source] : [.. input.AllFaces().Where(f => f.AllEdges().Any(e => e.IsSame(source)))];

    /// <summary>A note for an offset that couldn't be built where a face bends tighter than the distance on the side it is moved to, the
    /// likely reason, or null: the face, where, the bend's radius.</summary>
    internal static Diagnostic? Note(Known known, string what)
    {
        (Shape Source, Bend Bend)? tightest = null;
        foreach (var (source, bends) in known.Folded)
        {
            if (tightest is not { } before || bends[0].Radius < before.Bend.Radius)
            {
                tightest = (source, bends[0]);
            }
        }
        return tightest is not { } found
            ? null
            : Diagnostic.Info(OffsetDiagnostics.TooLarge,
                    $"{what} moves {(found.Source.Type == ShapeKind.Face ? OffsetReach.Describe(found.Source) : "the round join along an edge")} {Number(Math.Abs(known.Distance))} into a hollow bend of radius {Number(found.Bend.Radius)}, at {Place(found.Bend.At)}, where its offset folds over itself, which is likely why. Up to that radius it doesn't.")
                .WithShapes([found.Source]).WithValue("radius", found.Bend.Radius);
    }

    // Each face and edge of the input that bends tighter than the distance on the side it moves to, with where, the tightest first;
    // those it couldn't be told of are added to unsure
    private static IEnumerable<(Shape Source, List<Bend> Bends)> Folded(Shape input, double distance, IReadOnlyCollection<Face> openings, List<(Shape, List<(Point3D, Vector3D)>)> unsure, CancellationToken cancellationToken)
    {
        double asked = Math.Abs(distance);
        var done = new HashSet<Shape>(ShapeComparer.Same);
        var ways = new Dictionary<Shape, List<(Face Face, Edge Edge)>>(ShapeComparer.Same);
        foreach (Face face in input.AllFaces())
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed) || !done.Add(face) || openings.Any(o => o.IsSame(face)))
            {
                continue;
            }
            foreach (Edge edge in face.AllEdges())
            {
                if (!edge.IsDegenerate && !Tool.IsClosed(edge, face))
                {
                    if (!ways.TryGetValue(edge, out var of))
                    {
                        ways[edge] = of = [];
                    }
                    of.Add((face, edge));
                }
            }
            if (OfFace(face, distance, unsure, cancellationToken) is { Count: > 0 } bends)
            {
                yield return (face, bends);
            }
        }
        foreach (var (edge, of) in ways)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            if (of.Count == 2 && OfJoin((Edge)edge, of[0].Face, of[1].Face, distance, unsure, cancellationToken) is { Count: > 0 } bends)
            {
                yield return (edge, bends);
            }
        }
    }

    // The points of a face that fold, the tightest first, or null
    private static List<Bend>? OfFace(Face face, double distance, List<(Shape, List<(Point3D, Vector3D)>)> unsure, CancellationToken cancellationToken)
    {
        var surface = new FaceSurfaceAdaptor(face);
        SurfaceKind kind = surface.GetType();
        double asked = Math.Abs(distance);
        // An elementary surface's own geometry says when nothing of it folds
        if (kind == SurfaceKind.Plane
            || kind is SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus
               && (OffsetLimits.Of(face, distance, sample: false) is not { } limit || asked <= limit.Radius))
        {
            return null;
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (!(double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1)) || !(u1 > u0) || !(v1 > v0))
        {
            return null;
        }
        double way = Math.Sign(distance) * (face.Orientation == Orientation.Reversed ? -1 : 1);
        bool alikeU = kind == SurfaceKind.SurfaceOfRevolution, alikeV = kind == SurfaceKind.SurfaceOfExtrusion;
        double tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(face));
        FClass2d? within = null;
        bool In(double u, double v) => (within ??= new FClass2d(face, tolerance)).Perform(new Point2D(u, v)) != Containment.Out;
        if (Tool.Surface(face) is not { } whole)
        {
            return null;
        }
        // The normal as it is moved, by the distance
        var (places, all) = OffsetBends.Of(whole, u0, u1, v0, v1, way * asked, In, (u, v) =>
        {
            Curvature(surface, u, v, way, out Point3D point, out Vector3D normal);
            return normal.Magnitude > 0 ? (point, normal * asked) : null;
        }, cancellationToken);
        // Nothing of it bends so tightly
        if (places.Count == 0 && all)
        {
            return null;
        }
        double[] us = Samples(surface, true, u0, u1, alikeU);
        double[] vs = Samples(surface, false, v0, v1, alikeV);
        var values = new double[us.Length, vs.Length];
        for (int i = 0; i < us.Length; i++)
        {
            for (int j = 0; j < vs.Length; j++)
            {
                values[i, j] = Curvature(surface, us[i], vs[j], way, out _, out _);
            }
        }
        // An elementary face is moved past its own centre here, which is asked for whatever its bends say (decision 2582)
        if (!all && kind is not (SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus))
        {
            unsure.Add((face, Spots()));
        }
        var found = new List<(double Bend, double U, double V)>();
        var climbs = new List<(double Bend, double U, double V)>();
        for (int i = 0; i < us.Length; i++)
        {
            for (int j = 0; j < vs.Length; j++)
            {
                double value = values[i, j];
                if (value * asked < 1.0 / 3)
                {
                    continue;
                }
                bool peak = true;
                for (int a = Math.Max(0, i - 1); peak && a <= Math.Min(us.Length - 1, i + 1); a++)
                {
                    for (int b = Math.Max(0, j - 1); peak && b <= Math.Min(vs.Length - 1, j + 1); b++)
                    {
                        peak = values[a, b] <= value;
                    }
                }
                bool folds = value * asked > 1;
                if ((folds || peak) && In(us[i], vs[j]))
                {
                    if (folds)
                    {
                        found.Add((value, us[i], vs[j]));
                    }
                    if (peak)
                    {
                        climbs.Add((value, us[i], vs[j]));
                    }
                }
            }
        }
        // The face's own edges, whose points a grid of its parameters can miss where it is trimmed
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve || !double.IsFinite(first) || !double.IsFinite(last))
            {
                continue;
            }
            for (int k = 0; k <= 4 * PerSpan; k++)
            {
                Point2D at = curve.Value(first + (last - first) * k / (4 * PerSpan));
                double value = Curvature(surface, at.X, at.Y, way, out _, out _);
                if (value * asked > 1)
                {
                    found.Add((value, at.X, at.Y));
                }
                if (value * asked > 1.0 / 3)
                {
                    climbs.Add((value, at.X, at.Y));
                }
            }
        }
        // The places found by the bound, which the samples can miss: one along the profile of an extruded or a turned face is tried at
        // points across it
        var tight = new List<(double Bend, double U, double V, double StepU, double StepV)>();
        foreach (var place in places)
        {
            int across = place.HalfU > 0 && place.HalfV > 0 ? 0 : 16;
            for (int k = 0; k <= across; k++)
            {
                double u = place.HalfU > 0 ? place.U : u0 + (u1 - u0) * k / across, v = place.HalfV > 0 ? place.V : v0 + (v1 - v0) * k / across;
                double value = Curvature(surface, u, v, way, out _, out _);
                if (In(u, v))
                {
                    if (value * asked > 1)
                    {
                        found.Add((value, u, v));
                    }
                    if (tight.Count < 4 * Tried || k == 0)
                    {
                        tight.Add((value, u, v, place.HalfU > 0 ? place.HalfU : (u1 - u0) / 16, place.HalfV > 0 ? place.HalfV : (v1 - v0) / 16));
                    }
                }
            }
        }
        climbs.Sort(static (a, b) => b.Bend.CompareTo(a.Bend));
        double du = (u1 - u0) / Math.Max(1, us.Length - 1), dv = (v1 - v0) / Math.Max(1, vs.Length - 1);
        // One start for each bend, not many for the tightest: another in the face folds too, by less
        var starts = new List<(double Bend, double U, double V)>();
        foreach (var climb in climbs)
        {
            if (starts.Count < Tried && !starts.Any(s => (alikeU || Math.Abs(s.U - climb.U) < 1.5 * du) && (alikeV || Math.Abs(s.V - climb.V) < 1.5 * dv)))
            {
                starts.Add(climb);
            }
        }
        var steps = starts.ConvertAll(s => (s.Bend, s.U, s.V, StepU: du, StepV: dv));
        tight.Sort(static (a, b) => b.Bend.CompareTo(a.Bend));
        int apart = 0;
        foreach (var climb in tight)
        {
            if (apart < Tried && !steps.Any(s => s.StepU <= 4 * climb.StepU && s.StepV <= 4 * climb.StepV
                                                 && (alikeU || Math.Abs(s.U - climb.U) < 3 * climb.StepU) && (alikeV || Math.Abs(s.V - climb.V) < 3 * climb.StepV)))
            {
                steps.Add(climb);
                apart++;
            }
        }
        foreach (var start in steps)
        {
            var top = Climb((start.Bend, start.U, start.V), start.StepU, start.StepV);
            if (top.Bend * asked > 1)
            {
                found.Add(top);
            }
        }
        if (found.Count == 0)
        {
            return null;
        }
        found.Sort(static (a, b) => b.Bend.CompareTo(a.Bend));
        return [.. found.Select(f =>
        {
            Curvature(surface, f.U, f.V, way, out Point3D point, out Vector3D normal);
            return new Bend(1 / f.Bend, point, normal, new Point2D(f.U, f.V));
        })];

        // Points spread over the face and its edges, with the ways they move
        List<(Point3D, Vector3D)> Spots()
        {
            var at = new List<Point2D>();
            for (int i = 0; i <= Steps; i++)
            {
                for (int j = 0; j <= Steps; j++)
                {
                    double u = u0 + (u1 - u0) * i / Steps, v = v0 + (v1 - v0) * j / Steps;
                    if (In(u, v))
                    {
                        at.Add(new Point2D(u, v));
                    }
                }
            }
            foreach (Edge edge in face.AllEdges())
            {
                if (Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve && double.IsFinite(first) && double.IsFinite(last))
                {
                    at.AddRange(Enumerable.Range(0, Steps + 1).Select(k => curve.Value(first + (last - first) * k / Steps)));
                }
            }
            var spots = new List<(Point3D, Vector3D)>();
            foreach (Point2D uv in at)
            {
                Curvature(surface, uv.X, uv.Y, way, out Point3D point, out Vector3D normal);
                if (normal.Magnitude > 0)
                {
                    spots.Add((point, normal));
                }
            }
            return spots;
        }

        // The tightest bend near a point, inside the face: the best of the eight points round it, the steps halved where none is
        (double Bend, double U, double V) Climb((double Bend, double U, double V) best, double stepU, double stepV)
        {
            for (int k = 0; k < 60; k++)
            {
                var from = best;
                for (int a = -1; a <= 1; a++)
                {
                    for (int b = -1; b <= 1; b++)
                    {
                        double u = Math.Clamp(from.U + a * stepU, u0, u1), v = Math.Clamp(from.V + b * stepV, v0, v1);
                        double value = Curvature(surface, u, v, way, out _, out _);
                        if (value > best.Bend * (1 + 1e-12) && In(u, v))
                        {
                            best = (value, u, v);
                        }
                    }
                }
                if (best == from)
                {
                    (stepU, stepV) = (stepU / 2, stepV / 2);
                    if (stepU <= 1e-9 * (u1 - u0) && stepV <= 1e-9 * (v1 - v0))
                    {
                        break;
                    }
                }
            }
            return best;
        }
    }

    // The points of an edge's round join that fold, the tightest first, or null: across the join, from one face's normal to the
    // other's, the edge's own curvature towards each direction
    private static List<Bend>? OfJoin(Edge edge, Face one, Face other, double distance, List<(Shape, List<(Point3D, Vector3D)>)> unsure, CancellationToken cancellationToken)
    {
        var curve = new EdgeCurveAdaptor(edge);
        if (curve.GetType() == CurveKind.Line)
        {
            return null;
        }
        double asked = Math.Abs(distance);
        if (Tool.CurveOnSurface(edge, one, out double first, out double last) is not { } onOne
            || Tool.CurveOnSurface(edge, other, out double first2, out double last2) is not { } onOther
            || !double.IsFinite(first) || !double.IsFinite(last) || Math.Abs(first2 - first) + Math.Abs(last2 - last) > 1e-9 * (Math.Abs(last - first) + 1))
        {
            return null;
        }
        FaceSurfaceAdaptor surfaceOne = new(one), surfaceOther = new(other);
        double wayOne = Math.Sign(distance) * (one.Orientation == Orientation.Reversed ? -1 : 1), wayOther = Math.Sign(distance) * (other.Orientation == Orientation.Reversed ? -1 : 1);
        var found = new List<Bend>();
        double[] at = Samples(curve, first, last);
        double sharpest = 0, sharp = first;
        // Where it bends tighter than the distance any way, points as close as it turns there
        List<double>? along = Tool.Curve(edge, out double from3, out double to3) is { } solid ? OffsetBends.Along(solid, from3, to3, asked, cancellationToken) : null;
        if (along is not null)
        {
            at = [.. at.Concat(along.Select(t => Math.Clamp(t, first, last))).Order()];
        }
        foreach (double t in at)
        {
            At(t, found);
        }
        if (sharpest * asked > 1.0 / 3)
        {
            // The tightest between the samples
            double step = (last - first) / at.Length;
            for (int k = 0; k < 40; k++, step /= 2)
            {
                double from = sharp;
                At(Math.Max(first, from - step), found);
                At(Math.Min(last, from + step), found);
            }
        }
        if (found.Count == 0)
        {
            if (along is null && at.Any(Joined))
            {
                unsure.Add((edge, [.. Enumerable.Range(0, Steps + 1).SelectMany(k => Fanned(first + (last - first) * k / Steps))]));
            }
            return null;
        }
        found.Sort(static (a, b) => a.Radius.CompareTo(b.Radius));
        return found;

        // Whether the faces meet at an angle there: those that meet smoothly have no join, and those that turn right back have no way
        // across it
        bool Joined(double t) => Normals(t) is var (n1, n2) && n1.Dot(n2) <= 1 - 1e-9 && n1.Dot(n2) >= -1 + 1e-6;

        // The ways across the join at a point of the edge
        IEnumerable<(Point3D, Vector3D)> Fanned(double t)
        {
            if (!Joined(t))
            {
                return [];
            }
            var (n1, n2) = Normals(t);
            return Enumerable.Range(0, Fan).Select(k => (curve.Value(t), Across(n1, n2, (double)k / (Fan - 1))));
        }

        static Vector3D Across(Vector3D n1, Vector3D n2, double part)
        {
            double angle = Math.Acos(Math.Clamp(n1.Dot(n2), -1, 1));
            return (n1 * Math.Sin((1 - part) * angle) + n2 * Math.Sin(part * angle)) * (1 / Math.Sin(angle));
        }

        (Vector3D One, Vector3D Other) Normals(double t)
        {
            Point2D uv1 = onOne.Value(t), uv2 = onOther.Value(t);
            Curvature(surfaceOne, uv1.X, uv1.Y, wayOne, out _, out Vector3D n1);
            Curvature(surfaceOther, uv2.X, uv2.Y, wayOther, out _, out Vector3D n2);
            return (n1, n2);
        }

        void At(double t, List<Bend> bends)
        {
            curve.D2(t, out Point3D p, out Vector3D d1, out Vector3D d2);
            double speed = d1.MagnitudeSquared;
            if (!(speed > 1e-300))
            {
                return;
            }
            Vector3D bend = (d2 - d1 * (d2.Dot(d1) / speed)) * (1 / speed);
            if (!(bend.Magnitude * asked > 1.0 / 3))
            {
                return;
            }
            var (n1, n2) = Normals(t);
            if (n1.Dot(n2) > 1 - 1e-9 || n1.Dot(n2) < -1 + 1e-6)
            {
                return;
            }
            for (int k = 0; k < Fan; k++)
            {
                Vector3D way = Across(n1, n2, (double)k / (Fan - 1));
                double value = bend.Dot(way);
                if (value > sharpest)
                {
                    (sharpest, sharp) = (value, t);
                }
                if (value * asked > 1)
                {
                    bends.Add(new Bend(1 / value, p, way));
                }
            }
        }
    }

    // The greatest normal curvature of the surface towards the side moved to, with the point and the unit normal that way; nought where the
    // surface bends away or has no normal
    private static double Curvature(FaceSurfaceAdaptor surface, double u, double v, double way, out Point3D point, out Vector3D normal)
    {
        surface.D2(u, v, out point, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
        Vector3D across = du.Cross(dv);
        double e = du.Dot(du), f = du.Dot(dv), g = dv.Dot(dv), area = across.Magnitude;
        if (!(area > 1e-9 * Math.Sqrt(e * g)) || !(area > 1e-300))
        {
            normal = default;
            return 0;
        }
        normal = across * (way / area);
        double l = duu.Dot(normal), m = duv.Dot(normal), n = dvv.Dot(normal), whole = area * area;
        double mean = (e * n - 2 * f * m + g * l) / (2 * whole), gauss = (l * n - m * m) / whole;
        return Math.Max(0, mean + Math.Sqrt(Math.Max(0, mean * mean - gauss)));
    }

    // Parameters a face is sampled at across one way of it: between its knots, or its ends where it doesn't bend that way or
    // bends all alike
    private static double[] Samples(FaceSurfaceAdaptor surface, bool inU, double from, double to, bool alike)
    {
        if (alike)
        {
            return [from, (from + to) / 2, to];
        }
        int spans = inU ? surface.NbUIntervals(Continuity.CN) : surface.NbVIntervals(Continuity.CN);
        var knots = new NCollection_Array1<double>(1, spans + 1);
        if (inU)
        {
            surface.UIntervals(knots, Continuity.CN);
        }
        else
        {
            surface.VIntervals(knots, Continuity.CN);
        }
        return Between(knots, spans, from, to);
    }

    private static double[] Samples(EdgeCurveAdaptor curve, double from, double to)
    {
        int spans = curve.NbIntervals(Continuity.CN);
        var knots = new NCollection_Array1<double>(1, spans + 1);
        curve.Intervals(knots, Continuity.CN);
        return Between(knots, spans, from, to);
    }

    private static double[] Between(NCollection_Array1<double> knots, int spans, double from, double to)
    {
        int each = Math.Clamp(Side / spans, 2, spans == 1 ? 4 * PerSpan : PerSpan);
        var at = new List<double>(spans * each + 1);
        for (int k = 1; k <= spans; k++)
        {
            double a = Math.Clamp(knots.Value(k), from, to), b = Math.Clamp(knots.Value(k + 1), from, to);
            if (!(b > a))
            {
                continue;
            }
            // A hair inside the span, as the curvature can jump at a knot
            for (int i = 0; i <= each; i++)
            {
                at.Add(a + (b - a) * (i == 0 ? 1e-6 : i == each ? 1 - 1e-6 : (double)i / each));
            }
        }
        return at.Count == 0 ? [from, (from + to) / 2, to] : [from, .. at, to];
    }

    // The tightest bend of each place, as a face can have several, and others spread through them all
    private static List<Bend> Spread(List<Bend> bends, double asked)
    {
        if (bends.Count <= Tried)
        {
            return bends;
        }
        var tried = new List<Bend>();
        foreach (Bend bend in bends)
        {
            if (tried.Count < 3 * Tried && !tried.Any(t => t.At.DistanceTo(bend.At) < 0.5 * asked))
            {
                tried.Add(bend);
            }
        }
        tried.AddRange(Enumerable.Range(0, Tried).Select(i => bends[(int)((long)i * (bends.Count - 1) / (Tried - 1))]));
        return tried;
    }

    // A face asked whether it holds moved points: its surface, its trimming and its box made once for them all
    private sealed class Held(Face face)
    {
        private FaceSurfaceAdaptor? _surface;
        private FClass2d? _within;
        private BoundingBox? _box;
        private OffsetBends.Through? _spans;
        private FaceDistances.One? _near;
        private bool _asked;
        private readonly bool _offset = Tool.Surface(face) is OffsetSurface;

        public Face Face => face;

        // An offset surface has its source's parameters, so where the point is known to be on it, its trimming answers at once; a spline
        // is asked by its spans, and the distance to any other
        public bool Holds(in Bend bend, Point3D moved, double tolerance)
        {
            bool In(double u, double v) => (_within ??= new FClass2d(face, Math.Max(Tolerances.Linear, Tool.Tolerance(face)))).Perform(new Point2D(u, v)) != Containment.Out;
            if (bend.Uv is { } uv && _offset && (_surface ??= new FaceSurfaceAdaptor(face, false)).Value(uv.X, uv.Y).DistanceTo(moved) <= tolerance)
            {
                return In(uv.X, uv.Y);
            }
            BoundingBox box = _box ??= face.BoundsOrThrow(optimal: false);
            if (box.IsEmpty || !box.Enlarged(tolerance).Contains(moved))
            {
                return false;
            }
            if (!_asked)
            {
                _asked = true;
                BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
                _spans = Tool.Surface(face) is { } surface ? OffsetBends.Through.Of(surface, u0, u1, v0, v1) : null;
            }
            // A round join is a spline, whose spans say at once where they can pass through the point
            return _spans?.Passes(moved, tolerance, In) ?? (_near ??= new FaceDistances.One(face)).To(moved, 2 * tolerance) <= tolerance;
        }
    }

    private static string Place(Point3D p)
    {
        // A coordinate that is only rounding error is nought
        double least = 1e-12 * (Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
        return LocalFrame.Said(p, x => Number(Math.Abs(x) <= least ? 0 : x));
    }

    private static string Number(double value) => OffsetLimits.Number(value);
}
