using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// A cut of something swept along a straight way, asked for by lines along that way (decision 87205): each line must lie in what was left just where it lies in the body
/// and in none of the tools, or as far as it goes before it is first stopped. It shares nothing with the kernel's Booleans, so it can speak for a result, or against it, where
/// no other Boolean of the same shapes can be made. The volume is asked for so too, place by place: what a line finds too long or too short is where the volume is wrong.
/// </summary>
internal sealed class Rays
{
    // Lines through the start, and through each face that isn't along the way, where nothing else vouches for a result
    private const int Closely = 600, PerFace = 24, MostLines = 6000;

    private readonly Shape _start;
    private readonly Vector3D _way, _across, _up;
    private readonly Point3D _from;
    private readonly double _skin;

    internal Rays(Shape start, Vector3D way)
    {
        (_start, _way) = (start, way.Normalized());
        var frame = Frame3D.At(new Point3D(0, 0, 0), zDirection: _way);
        (_across, _up) = (frame.XDirection.ToVector(), frame.YDirection.ToVector());
        var box = start.BoxWithWarnings(optimal: false);
        _from = box.Center;
        _skin = 1e-6 + 1e-8 * box.Diagonal;
    }

    /// <summary>Whether what is left of a body is all of it that is outside the tools.</summary>
    internal bool Outside(IReadOnlyList<Solid> left, Solid body, IReadOnlyList<Shape> tools) => Agree(left, [(Shape)body, .. tools], line =>
    {
        if (Stretches(body, line) is not { } want)
            return null;
        foreach (var tool in tools)
        {
            if (Stretches(tool, line) is not { } gone)
                return null;
            want = Without(want, gone);
        }
        return want;
    });

    /// <summary>Whether what is left of a piece is what of it the way reaches from the start before it leaves the piece, or meets a sheet.</summary>
    internal bool Reached(IReadOnlyList<Solid> left, Solid piece, IReadOnlyList<Shape> sheets) => Agree(left, [(Shape)piece, .. sheets], line =>
    {
        if (Hits(_start, line) is not { } starts || starts.Count > 1 || Stretches(piece, line) is not { } within)
            return null;
        if (starts.Count == 0)
            return [];
        var at = starts[0].At;
        var first = within.FindIndex(s => s.From.At <= at + s.From.Slack + _skin && s.To.At > at + s.To.Slack + _skin);
        if (first < 0)
            return [];
        var one = within[first];
        foreach (var sheet in sheets)
        {
            if (Hits(sheet, line) is not { } met)
                return null;
            foreach (var hit in met)
                if (hit.At > at + hit.Slack + _skin && hit.At < one.To.At)
                    one = (one.From, hit);
        }
        return [one];
    });

    /// <summary>Whether lines through a tool's faces find it gone from what is left of a body: a few only, to tell one the kernel took no notice of.</summary>
    internal bool Gone(IReadOnlyList<Solid> left, Shape tool)
    {
        using var measuring = WarningLog.Trying();
        foreach (var p in Through(tool, 2))
        {
            var line = LineAt(p);
            if (Hits(_start, line) is not { Count: 1 } start || Stretches(tool, line) is not { } within)
                continue;
            var inside = within.Where(s => s.To.At - s.From.At > 4 * (s.To.Slack + s.From.Slack) && s.From.At > start[0].At).ToList();
            foreach (var solid in left)
                if (inside.Count > 0 && Stretches(solid, line) is { } kept
                    && inside.Any(s => kept.Any(k => Math.Min(k.To.At, s.To.At) - Math.Max(k.From.At, s.From.At) > 4 * (s.To.Slack + s.From.Slack + k.To.Slack + k.From.Slack))))
                    return false;
        }
        return true;
    }

    // Where a line crosses a face, whether it enters (-1) or leaves (1) there, and how far along it the crossing can be from where it is said to be
    private readonly record struct Crossing(double At, int Side, double Slack);

    private bool Agree(IReadOnlyList<Solid> left, IReadOnlyList<Shape> asked, Func<Line3D, List<(Crossing From, Crossing To)>?> wanted)
    {
        if (left.Count == 0 || !left.All(p => p.IsValid))
            return false;
        using var measuring = WarningLog.Trying();
        // Beside an edge the result lies as closely as its edges do
        var loose = left.SelectMany(p => p.Edges()).Max(e => e.Tolerance);
        var step = 20 * _skin + 4 * loose;
        if (step > 1e-3 * _start.BoxWithWarnings(optimal: false).Diagonal)
            return false;
        var made = left.Select(p => (Shape)p).ToList();
        var lines = 0;
        foreach (var p in Asked())
        {
            Cancellation.ThrowIfRequested();
            if (++lines > MostLines)
                return false;
            if (One(LineAt(p)) is var here && here.Same == true)
                continue;
            // A line along a face or through an edge says nothing: one a little to its side does
            var found = false;
            for (int i = 0; i < 8 && !found; i++)
            {
                var (sin, cos) = Math.SinCos(0.3 + i * Math.PI / 4);
                var near = One(LineAt(p + _across * (step * cos) + _up * (step * sin)));
                found = near.Same == true && (near.Starts || !here.Starts);
            }
            if (!found)
                return false;
        }
        return lines > 0;

        (bool? Same, bool Starts) One(Line3D line)
        {
            var starts = Hits(_start, line) is not { Count: 0 };
            if (wanted(line) is not { } want)
                return (null, starts);
            var have = new List<(Crossing From, Crossing To)>();
            foreach (var solid in made)
            {
                if (Stretches(solid, line) is not { } of)
                    return (null, starts);
                have.AddRange(of);
            }
            (want, have) = (Tidy(want), Tidy(have));
            return (want.Count == have.Count && want.Zip(have).All(s => Near(s.First.From, s.Second.From) && Near(s.First.To, s.Second.To)), starts);
        }

        IEnumerable<Point3D> Asked()
        {
            foreach (var face in _start.Faces())
                for (int i = 1; i <= Closely / _start.Faces().Count; i++)
                    yield return face.PositionAt(Spread(i, 2), Spread(i, 3));
            foreach (var shape in asked.Concat(made))
                foreach (var p in Through(shape, PerFace))
                    yield return p;
            // Either side of each edge of the result, where a sliver would lie
            foreach (var edge in left.SelectMany(p => p.Edges()).Where(e => !e.IsDegenerate))
                foreach (var t in new[] { 0.21, 0.5, 0.83 })
                {
                    var side = _way.Cross(edge.TangentAt(t));
                    if (side.Magnitude < 1e-3)
                        continue;
                    yield return edge.PositionAt(t) + side.Normalized() * (2 * step);
                    yield return edge.PositionAt(t) - side.Normalized() * (2 * step);
                }
        }
    }

    private bool Near(Crossing a, Crossing b) => Math.Abs(a.At - b.At) <= 4 * (a.Slack + b.Slack);

    // Points on each face of a shape that isn't along the way
    private IEnumerable<Point3D> Through(Shape shape, int each)
    {
        foreach (var face in shape.Faces())
        {
            if (face.TryGetPlane(out _) && Math.Abs(face.NormalAt().Dot(_way)) < 1e-9)
                continue;
            for (int i = 1; i <= each; i++)
                yield return face.PositionAt(Spread(i, 2), Spread(i, 3));
        }
    }

    // Halton's sequence: the digits of i turned about the point
    private static double Spread(int i, int numeral)
    {
        double at = 0, part = 1;
        for (; i > 0; i /= numeral)
        {
            part /= numeral;
            at += part * (i % numeral);
        }
        return at;
    }

    // Measured from the start's middle, so that places along it are small numbers
    private Line3D LineAt(Point3D p) => new(p - _way * (p - _from).Dot(_way), new Direction3D(_way.X, _way.Y, _way.Z));

    // The crossings of a shape's faces, in order, one for each place; null where one only grazes a face
    private List<Crossing>? Hits(Shape shape, Line3D line)
    {
        var hits = new List<Crossing>();
        foreach (var hit in shape.Intersect(in line, Constants.Tolerance).ValueOrFailure())
        {
            var normal = TopoUtil.FaceNormalVector(hit.Face, hit.U, hit.V);
            var along = normal.Magnitude > 1e-300 ? normal.Normalized().Dot(_way) : 0;
            if (Math.Abs(along) < 1e-5)
                return null;
            var one = new Crossing(hit.LineParameter, Math.Sign(along), _skin / Math.Abs(along));
            if (hits.Count > 0 && hits[^1].Side == one.Side && one.At - hits[^1].At <= one.Slack + hits[^1].Slack)
                continue;   // on the edge of two faces
            hits.Add(one);
        }
        return hits;
    }

    // Where a line lies inside a solid; null where it isn't plain
    private List<(Crossing From, Crossing To)>? Stretches(Shape solid, Line3D line)
    {
        var all = new List<(Crossing From, Crossing To)>();
        foreach (var one in solid.Solids())
        {
            if (Hits(one, line) is not { } hits || hits.Count % 2 != 0)
                return null;
            for (int i = 0; i < hits.Count; i += 2)
            {
                if (hits[i].Side != -1 || hits[i + 1].Side != 1)
                    return null;
                all.Add((hits[i], hits[i + 1]));
            }
        }
        return [.. all.OrderBy(s => s.From.At)];
    }

    private static List<(Crossing From, Crossing To)> Without(List<(Crossing From, Crossing To)> all, List<(Crossing From, Crossing To)> gone)
    {
        foreach (var (from, to) in gone)
            all = [.. all.SelectMany(s => to.At <= s.From.At || from.At >= s.To.At ? [s]
                                         : new[] { (s.From, To: from), (From: to, s.To) }.Where(p => p.To.At > p.From.At))];
        return all;
    }

    // Without stretches, and with no gaps between them, too short to tell
    private static List<(Crossing From, Crossing To)> Tidy(List<(Crossing From, Crossing To)> all)
    {
        var tidy = new List<(Crossing From, Crossing To)>();
        foreach (var s in all.OrderBy(s => s.From.At))
        {
            if (s.To.At - s.From.At <= 4 * (s.To.Slack + s.From.Slack))
                continue;
            if (tidy.Count > 0 && s.From.At - tidy[^1].To.At <= 4 * (s.From.Slack + tidy[^1].To.Slack))
                tidy[^1] = (tidy[^1].From, s.To);
            else
                tidy.Add(s);
        }
        return tidy;
    }
}
