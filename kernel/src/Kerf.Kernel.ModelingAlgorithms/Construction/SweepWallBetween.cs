// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Construction.Filling;
using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>What a sweep carries along its spine, kept with its measure so that two carried alike can be compared.</summary>
/// <param name="Surface">The surface through the sections in the frame, by the length along the spine.</param>
/// <param name="Places">Where the sections stand along the spine.</param>
/// <param name="Given">Each one's place among the sections given, or -1.</param>
/// <param name="Location">The frames.</param>
/// <param name="Square">Whether the frames keep square to the spine.</param>
/// <param name="Length">The spine's length.</param>
internal sealed record SweepCarried(BSplineSurface Surface, IReadOnlyList<double> Places, int[] Given, LocationLaw Location, bool Square, double Length)
{
    /// <summary>The parameters its outlines are read at.</summary>
    internal double[]? Across { get; set; }

    /// <summary>Its outlines read so far, by the place along the spine.</summary>
    internal Dictionary<double, SweepWallBetween.Outline> Outlines { get; } = [];
}

/// <summary>
/// Kerf (decision 83205): the wall between what two sweeps along one spine in one frame carry, an outline and a hole in it, or
/// two holes. At one place along the spine both outlines lie in one plane of the frame, and a sweep proved not to fold holds
/// each of that plane's points once, so sweeps whose outlines keep apart in every such plane keep apart in space.
/// </summary>
internal static class SweepWallBetween
{
    private const int Along = 8;
    private const int GoldenSteps = 20;

    // A wall thinner than both its sections' by less than this share isn't refined
    private const double Worth = 2e-3;

    /// <summary>The walls between two, or a failure where they can't be compared or the spine can't be measured.</summary>
    public static Result<SweepWalls> Between(SweepCarried? a, SweepCarried? b)
    {
        try
        {
            return a is not null && b is not null && Walls(a, b) is { } walls
                ? Result<SweepWalls>.Success(walls)
                : Result<SweepWalls>.Failure(Diagnostic.Error(ConstructionDiagnostics.SweepFailed,
                    "The two sweeps can't be compared: their sections are open, or stand at different places along the spine."));
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return Result<SweepWalls>.Failure(FailureDiagnostics.ToDiagnostic(e));
        }
    }

    private static SweepWalls? Walls(SweepCarried a, SweepCarried b)
    {
        if (a.Places.Count != b.Places.Count || Math.Abs(a.Length - b.Length) > 1e-6 * a.Length
            || a.Places.Zip(b.Places).Any(p => Math.Abs(p.First - p.Second) > 1e-6 * a.Length))
        {
            return null;
        }

        double length = a.Length;
        // The laws keep what they last evaluated, and the outlines at the places every wall is sampled at are kept for the next
        lock (a.Location)
        {
            double[] acrossA = a.Across ??= SweepBetween.Samples(a.Surface), acrossB = b.Across ??= SweepBetween.Samples(b.Surface);
            double offPlane = 0;
            Relation? relation = null;
            double Gap(double v, bool keep)
            {
                Vector3D along = a.Square ? new Vector3D(0, 0, 1) : SweepBetween.LocalTangent(a.Location, v);
                var (first, second) = (At(a, acrossA), At(b, acrossB));
                offPlane = Math.Max(offPlane, first.OffPlane(second));
                relation ??= first.Holds(second) ? Relation.Holds : second.Holds(first) ? Relation.Held : Relation.Apart;
                return first.Gap(second, relation.Value);

                Outline At(SweepCarried swept, double[] across)
                {
                    lock (swept.Outlines)
                    {
                        if (swept.Outlines.TryGetValue(v, out Outline? made))
                        {
                            return made;
                        }

                        made = new Outline(swept.Surface, across, v, along);
                        if (keep)
                        {
                            swept.Outlines[v] = made;
                        }

                        return made;
                    }
                }
            }

            double least = double.PositiveInfinity, leastAt = 0;
            double[] knots = [.. a.Surface.VKnots.Concat(b.Surface.VKnots).Order()];
            // The least gap from one place to another, and where, with the gaps at the two
            (double Least, double At, double First, double Last) Between(double from, double to)
            {
                var at = new List<double>();
                double start = from;
                foreach (double k in knots.Where(k => k > from && k < to).Append(to))
                {
                    if (k - start > 1e-9 * length)
                    {
                        for (int i = 0; i < Along; i++)
                        {
                            at.Add(start + (k - start) * i / Along);
                        }

                        start = k;
                    }
                }

                at.Add(to);
                double[] gaps = [.. at.Select(v => Gap(v, true))];
                double ends = Math.Min(gaps[0], gaps[^1]);
                var (found, where) = gaps[0] <= gaps[^1] ? (gaps[0], from) : (gaps[^1], to);
                for (int i = 1; i + 1 < gaps.Length; i++)
                {
                    if (gaps[i] < found)
                    {
                        (found, where) = (gaps[i], at[i]);
                    }

                    if (gaps[i] <= gaps[i - 1] && gaps[i] <= gaps[i + 1] && gaps[i] < ends * (1 - Worth))
                    {
                        var (value, place) = SweepBetween.Golden(v => -Gap(v, false), at[i - 1], at[i + 1], GoldenSteps);
                        if (-value < found)
                        {
                            (found, where) = (-value, place);
                        }
                    }
                }

                if (found < least)
                {
                    (least, leastAt) = (found, where);
                }

                return (found, where, gaps[0], gaps[^1]);
            }

            var spans = ImmutableArray.CreateBuilder<SweepWall>(a.Places.Count - 1);
            for (int k = 0; k + 1 < a.Places.Count; k++)
            {
                var (found, at, first, last) = Between(a.Places[k], a.Places[k + 1]);
                double thinner = Math.Min(first, last);
                double share = thinner > 0 ? Math.Max(0, 1 - found / thinner) : 0;
                spans.Add(new SweepWall(a.Given[k], a.Given[k + 1], share, found, first, last, at, SweepBetween.Origin(a.Location, at)));
            }

            // Where the sweep runs on past its sections
            if (a.Places[0] > 1e-9 * length)
            {
                Between(0, a.Places[0]);
            }

            if (length - a.Places[^1] > 1e-9 * length)
            {
                Between(a.Places[^1], length);
            }

            return new SweepWalls(least, leastAt, SweepBetween.Origin(a.Location, leastAt), offPlane, spans.MoveToImmutable());
        }
    }

    internal enum Relation
    {
        Holds,
        Held,
        Apart,
    }

    // One sweep's outline at a place along the spine
    internal sealed class Outline
    {
        private const int Block = 8;
        private readonly BSplineCurve3D _curve;
        private readonly double[] _across;
        private readonly double _end;
        private readonly Point3D[] _points;
        private readonly (double X, double Y)[] _flat;
        private readonly (double Left, double Right, double Low, double High)[] _boxes;
        private readonly Vector3D _x, _y, _normal;

        public Outline(BSplineSurface surface, double[] across, double v, Vector3D along)
        {
            _x = Math.Abs(along.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            _x = (_x - along * _x.Dot(along)).Normalized();
            _y = along.Cross(_x);
            _curve = (BSplineCurve3D)surface.VIsoCurve(v);
            _across = across;
            _points = [.. across.Select(u => _curve.Value(u))];
            _flat = [.. _points.Select(Flat)];
            _boxes = Boxes();
            for (int i = 1; i + 1 < _points.Length; i++)
            {
                _normal += new Vector3D(_points[0], _points[i]).Cross(new Vector3D(_points[0], _points[i + 1]));
            }

            // How far the curve bulges past the chords: across each sample inside one span, an eighth of the second difference
            // over the double step, taken twice over
            double[] knots = [.. _curve.Knots];
            _end = knots[^1];
            for (int i = 1; i + 1 < across.Length; i++)
            {
                if (Array.BinarySearch(knots, across[i]) < 0)
                {
                    Vector3D bend = new Vector3D(_points[i], _points[i - 1]) + new Vector3D(_points[i], _points[i + 1]);
                    Bulge = Math.Max(Bulge, bend.Magnitude / 4);
                }
            }
        }

        public double Bulge { get; }

        // The furthest either outline's points lie off one plane, this one's
        public double OffPlane(Outline other)
        {
            if (!(_normal.Magnitude > 0))
            {
                return double.PositiveInfinity;
            }

            Vector3D n = _normal.Normalized();
            return _points.Concat(other._points).Max(p => Math.Abs(new Vector3D(_points[0], p).Dot(n)));
        }

        public bool Holds(Outline other) => Away(other.Furthest(this)).Inside;

        /// <summary>The gap between the two, as they stood where they were first met: less than 0, by how far one goes past
        /// the other, where they cross.</summary>
        public double Gap(Outline other, Relation relation)
        {
            double least = double.PositiveInfinity;
            double u = 0, w = 0;
            One(this, other, relation == Relation.Held, false);
            One(other, this, relation == Relation.Holds, true);
            double chords = Bulge + other.Bulge;
            if (least < -chords)
            {
                return least;
            }

            if (chords < 1e-3 * least)
            {
                return least;
            }

            // The nearest two points themselves; a gap within the chords' own error takes its side from the curves there
            double gap = Nearest(other, ref u, ref w, out bool right);
            return least > chords || right ? gap : -gap;

            void One(Outline from, Outline to, bool inside, bool swap)
            {
                for (int i = 0; i < from._points.Length; i++)
                {
                    var (away, at, within) = to.Away(from._flat[i]);
                    double signed = within == inside ? away : -away;
                    if (signed < least)
                    {
                        least = signed;
                        (u, w) = swap ? (at, from._across[i]) : (from._across[i], at);
                    }
                }
            }

            bool Right(Point3D p, Point3D q, double at)
            {
                // Which side of the other's direction there: its inside lies left where it runs counter-clockwise
                Vector3D along = other._curve.EvalD1(at).D1;
                var (dx, dy) = other.Flatten(along);
                var ((px, py), (qx, qy)) = (other.Flat(p), other.Flat(q));
                bool inside = (dx * (py - qy) - dy * (px - qx)) * other.Turning > 0;
                return inside == (relation == Relation.Held);
            }

            double Nearest(Outline to, ref double s, ref double t, out bool side)
            {
                const int rounds = 12;
                Point3D p = _curve.Value(s), q = to._curve.Value(t);
                for (int i = 0; i < rounds; i++)
                {
                    t = to.Foot(p, t);
                    q = to._curve.Value(t);
                    double before = s;
                    s = Foot(q, s);
                    p = _curve.Value(s);
                    if (Math.Abs(s - before) <= 1e-12 * (_across[^1] - _across[0]))
                    {
                        break;
                    }
                }

                side = Right(p, q, t);
                return p.DistanceTo(q);
            }
        }

        // Twice the area, signed by which way the outline runs
        private double Turning
        {
            get
            {
                double sum = 0;
                for (int i = 0; i < _flat.Length; i++)
                {
                    var (a, b) = (_flat[i], _flat[(i + 1) % _flat.Length]);
                    sum += a.X * b.Y - a.Y * b.X;
                }

                return sum;
            }
        }

        private (double X, double Y) Flat(Point3D p) => Flatten(new Vector3D(Point3D.Origin, p));

        private (double X, double Y) Flatten(Vector3D p) => (p.Dot(_x), p.Dot(_y));

        // The point of this outline furthest from the other's chords
        private (double X, double Y) Furthest(Outline other) => _flat.MaxBy(p => other.Away(p).Distance);

        // The curve's nearest point near a parameter, by Newton's steps kept within a sample either side and never further
        private double Foot(Point3D p, double u)
        {
            double step = Math.Max(1e-12, (_across[^1] - _across[0]) / _across.Length);
            double first = _across[0], period = _end - first, best = u, distance = p.DistanceTo(_curve.Value(u));
            for (int i = 0; i < 8; i++)
            {
                var here = _curve.EvalD2(best);
                var (at, d1, d2) = (here.Point, here.D1, here.D2);
                Vector3D off = new(p, at);
                double slope = off.Dot(d1), bend = d1.Dot(d1) + off.Dot(d2);
                double move = Math.Clamp(-slope / (bend > 0 ? bend : d1.Dot(d1)), -step, step);
                bool nearer = false;
                for (int half = 0; half < 6 && !nearer; half++, move /= 2)
                {
                    double next = first + (best + move - first) % period;
                    next = next < first ? next + period : next;
                    double there = p.DistanceTo(_curve.Value(next));
                    if (there < distance)
                    {
                        nearer = distance - there > 1e-14 * distance;
                        (best, distance) = (next, there);
                    }
                }

                if (!nearer)
                {
                    break;
                }
            }

            return best;
        }

        // The distance to the nearest chord, the parameter there, and whether the point is inside. The chords go in blocks,
        // each in its box: one further off than the nearest found is passed over, and one to the side of the point is
        // crossed by the ray from it as the line between its ends is
        private (double Distance, double At, bool Inside) Away((double X, double Y) p)
        {
            double least = double.PositiveInfinity, at = 0;
            bool inside = false;
            int n = _flat.Length;
            for (int k = 0; k < _boxes.Length; k++)
            {
                var (left, right, low, high) = _boxes[k];
                int first = k * Block, last = Math.Min(n, first + Block);
                double dx = Math.Max(0, Math.Max(left - p.X, p.X - right)), dy = Math.Max(0, Math.Max(low - p.Y, p.Y - high));
                bool near = dx * dx + dy * dy < least, beside = p.Y >= low && p.Y <= high && p.X <= right;
                if (beside && p.X < left)
                {
                    inside ^= _flat[first].Y > p.Y != _flat[last == n ? 0 : last].Y > p.Y;
                    beside = false;
                }

                if (!near && !beside)
                {
                    continue;
                }

                for (int i = first; i < last; i++)
                {
                    var a = _flat[i];
                    var b = _flat[i + 1 == n ? 0 : i + 1];
                    double x = b.X - a.X, y = b.Y - a.Y, px = p.X - a.X, py = p.Y - a.Y;
                    if (beside && a.Y > p.Y != b.Y > p.Y && px < x * py / y)
                    {
                        inside = !inside;
                    }

                    if (near)
                    {
                        double square = x * x + y * y, t = square > 0 ? Math.Clamp((px * x + py * y) / square, 0, 1) : 0;
                        double ox = px - t * x, oy = py - t * y, d = ox * ox + oy * oy;
                        if (d < least)
                        {
                            (least, at) = (d, _across[i] + t * ((i + 1 == n ? _end : _across[i + 1]) - _across[i]));
                        }
                    }
                }
            }

            return (Math.Sqrt(least), at, inside);
        }

        private (double Left, double Right, double Low, double High)[] Boxes()
        {
            int n = _flat.Length;
            var boxes = new (double Left, double Right, double Low, double High)[(n + Block - 1) / Block];
            for (int k = 0; k < boxes.Length; k++)
            {
                var (left, right, low, high) = (double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity);
                for (int i = k * Block; i <= Math.Min(n, (k + 1) * Block); i++)
                {
                    var (x, y) = _flat[i == n ? 0 : i];
                    (left, right, low, high) = (Math.Min(left, x), Math.Max(right, x), Math.Min(low, y), Math.Max(high, y));
                }

                boxes[k] = (left, right, low, high);
            }

            return boxes;
        }
    }
}
