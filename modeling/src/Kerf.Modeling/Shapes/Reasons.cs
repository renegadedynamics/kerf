// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling;

/// <summary>
/// Why a shape that was refused can't be made, where the arguments alone say it better than the kernel's account does
/// (decision 87610). Looked for only once the making has failed, so a shape that can be made costs nothing more; the
/// kernel's own diagnostics stay on the failure.
/// </summary>
internal static class Reasons
{
    /// <summary>
    /// What <paramref name="make"/> makes, or its failure said as <paramref name="why"/> says it, if that finds a reason.
    /// </summary>
    internal static T Said<T>(DiagnosticCode code, Func<T> make, Func<string?> why)
    {
        try
        {
            return make();
        }
        catch (Exception e) when (e is ModelingException or ArgumentException or InvalidOperationException)
        {
            string? reason;
            try
            {
                reason = why();
            }
            catch (Exception other) when (other is ModelingException or ArgumentException or InvalidOperationException)
            {
                reason = null;   // The first failure stands
            }
            if (reason is null)
                throw;
            throw Failures.Expected(code, reason, e is ModelingException m ? m.Diagnostics : default, e);
        }
    }

    /// <summary>Why the points make no polygon: too few, in one line, or two sides that cross.</summary>
    internal static string? NoPolygon(IReadOnlyList<Point3D> points)
    {
        var corners = new List<Point3D>();
        foreach (var p in points)
            if (corners.Count == 0 || corners[^1].DistanceTo(p) > Constants.Tolerance)
                corners.Add(p);
        if (corners.Count > 1 && corners[0].DistanceTo(corners[^1]) <= Constants.Tolerance)
            corners.RemoveAt(corners.Count - 1);
        if (corners.Count < 3)
            return $"A polygon needs at least three points apart from each other; it was given {corners.Count}.";

        // The furthest point from the first gives a line, and the furthest from that the plane
        var far = corners.MaxBy(p => p.DistanceTo(corners[0]));
        var along = (far - corners[0]).Normalized();
        Vector3D Off(Point3D p) => (p - corners[0]) - along * (p - corners[0]).Dot(along);
        var off = Off(corners.MaxBy(p => Off(p).Magnitude));
        if (off.Magnitude <= Constants.Tolerance)
            return $"The polygon's {corners.Count} points are in one line, from {Formatting.Point(corners[0])}, so it encloses nothing.";

        var across = off.Normalized();
        (double X, double Y) Flat(Point3D p) => ((p - corners[0]).Dot(along), (p - corners[0]).Dot(across));
        var flat = corners.ConvertAll(Flat);
        int n = flat.Count;
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
            {
                bool next = j == i + 1 || (i == 0 && j == n - 1);
                if (Crossing(flat[i], flat[(i + 1) % n], flat[j], flat[(j + 1) % n], next) is not { } at)
                    continue;
                var where = corners[0] + along * at.X + across * at.Y;
                string Side(int k) => $"{Formatting.Point(corners[k])} to {Formatting.Point(corners[(k + 1) % n])}";
                return next
                    ? $"The polygon doubles back along itself at {Formatting.Point(where)}: its sides {Side(i)} and {Side(j)} lie on one another."
                    : $"The polygon's sides cross at {Formatting.Point(where)}: {Side(i)} and {Side(j)}. Give its points in order round it, or a polygon for each part.";
            }
        return null;
    }

    // Where two segments meet, if they do; neighbours, which meet at their corner anyway, only if they lie on one another
    private static (double X, double Y)? Crossing((double X, double Y) a, (double X, double Y) b, (double X, double Y) c, (double X, double Y) d, bool neighbours)
    {
        var (ux, uy, vx, vy) = (b.X - a.X, b.Y - a.Y, d.X - c.X, d.Y - c.Y);
        var cross = ux * vy - uy * vx;
        var (lu, lv) = (Math.Sqrt(ux * ux + uy * uy), Math.Sqrt(vx * vx + vy * vy));
        if (Math.Abs(cross) <= 1e-9 * lu * lv)
        {
            // Side by side: on one line, and one's ends within the other
            if (Math.Abs((c.X - a.X) * uy - (c.Y - a.Y) * ux) > Constants.Tolerance * lu)
                return null;
            double On((double X, double Y) p) => ((p.X - a.X) * ux + (p.Y - a.Y) * uy) / lu;
            var (from, to) = (Math.Max(0, Math.Min(On(c), On(d))), Math.Min(lu, Math.Max(On(c), On(d))));
            if (to - from <= Constants.Tolerance)
                return null;
            return (a.X + ux * from / lu, a.Y + uy * from / lu);
        }
        if (neighbours)
            return null;
        var s = ((c.X - a.X) * vy - (c.Y - a.Y) * vx) / cross;
        var t = ((c.X - a.X) * uy - (c.Y - a.Y) * ux) / cross;
        double es = Constants.Tolerance / lu, et = Constants.Tolerance / lv;
        return s < -es || s > 1 + es || t < -et || t > 1 + et ? null : (a.X + ux * s, a.Y + uy * s);
    }

    /// <summary>Why flat faces can't be moved into a part: as far in as that, no material is left behind one.</summary>
    internal static string? NothingUnder(Shape part, IReadOnlyList<Face> faces, double distance)
    {
        if (distance >= 0)
            return null;
        foreach (var face in faces.Where(f => f.GeometryKind == GeometryKind.Plane))
        {
            // The part's depth behind the face, in the face's own directions
            var box = Frame3D.Of(face).ToLocalCoordinates(part).BoxWithWarnings();
            var outwards = face.NormalAt().Dot(Frame3D.Of(face).ZDirection) > 0;
            var deep = outwards ? -box.Minimum.Z : box.Maximum.Z;
            if (-distance >= deep - Tolerances.Linear)
                return $"Nothing would be left behind the face at {Formatting.Point(face.Center())}: the part is only {Formatting.Number(deep)} deep there, and it was to be moved in {Formatting.Number(-distance)}.";
        }
        return null;
    }

    // The share of the work one draft may do that the search for the greatest angle may: about what it did in the two seconds it had. And
    // what one try counts for at the least, and one made with other faces, edges or corners, which takes that long and doesn't say so
    private const double MostDraftWork = 0.05, LeastTry = 0.0005, OtherwiseMade = 0.01;

    // The last guard, for tries that take far longer than such work does (4 s each was seen)
    private static readonly TimeSpan MostDraftTime = TimeSpan.FromSeconds(5);

    /// <summary>
    /// The most of an angle refused that <paramref name="can"/> be drafted, as a sentence, found by halving to a hundredth of
    /// a degree; nothing where not even one can. The work the tries may do together is bounded (kernel decision 88307), by count and
    /// not by the clock, so that the answer doesn't depend on how busy the machine is; past it, or past a last guard by the clock, the most found is given as that, with which of the two it was.
    /// </summary>
    /// <param name="degrees">The angle refused.</param>
    /// <param name="can">Whether an angle can be drafted, and the share of the work one draft may do that finding out took.</param>
    internal static string MostDraft(double degrees, Func<double, (bool Can, double Work)> can)
    {
        const double step = 0.01;
        double work = 0;
        var watch = System.Diagnostics.Stopwatch.StartNew();
        var sign = Math.Sign(degrees);
        // In steps: the most that can and the least that can't
        long made = 0, not = (long)Math.Ceiling(Math.Min(Math.Abs(degrees), 90) / step);
        while (not - made > 1)
        {
            if (work > MostDraftWork || (made > 0 && watch.Elapsed > MostDraftTime))
                return $" These faces can be drafted about this plane to {Said(made)}, and not to {Said(not)}: the most between wasn't looked for to the end, for the {(work > MostDraftWork ? "work" : "time")} it takes.";
            // The first tried is the least: refused too, the angle isn't what is wrong
            var next = made == 0 ? Math.Min(1, not - 1) : (made + not) / 2;
            var (drafted, took) = can(sign * next * step);
            work += Math.Max(LeastTry, took);
            if (drafted)
                made = next;
            else if (made == 0)
                return "";
            else
                not = next;
        }
        return made == 0 ? "" : $" The most these faces can be drafted about this plane is about {Said(made)}.";

        string Said(long steps) => $"{Formatting.Number(Math.Round(sign * steps * step, 2))}°";
    }

    /// <summary>What <see cref="MostDraft"/> is to know of a try at drafting <paramref name="solid"/>.</summary>
    internal static (bool Can, double Work) Tried(Shape solid, Result<ShapeWithHistory<Shape>> drafted) =>
        drafted.Error is { } refused ? (false, refused.TryGetValue("work", out var share) ? share : 0)
        : (true, Count(drafted.Value.Shape) == Count(solid) ? 0 : OtherwiseMade);

    private static (int, int, int) Count(Shape solid) => (solid.AllFaces().Length, solid.AllEdges().Length, solid.AllVertices().Length);

    /// <summary>Why a face can't be revolved about an axis: the axis, in the face's plane, runs through it.</summary>
    internal static string? CrossesAxis(Face profile, Axis3D axis)
    {
        var normal = profile.NormalAt();
        var way = (Vector3D)axis.Direction;
        if (Math.Abs(normal.Dot(way)) > 1e-6 || Math.Abs((profile.Center() - axis.Origin).Dot(normal)) > 1e-5)
            return null;
        var side = normal.Cross(way);
        double least = double.PositiveInfinity, most = double.NegativeInfinity;
        foreach (var edge in profile.Edges())
            for (int i = 0; i <= 32; i++)
            {
                var off = (edge.PositionAt(i / 32.0) - axis.Origin).Dot(side);
                (least, most) = (Math.Min(least, off), Math.Max(most, off));
            }
        return least < -1e-6 && most > 1e-6
            ? $"The profile crosses the axis it is revolved about: it reaches {Formatting.Number(Math.Round(-least, 6))} to one side of it and {Formatting.Number(Math.Round(most, 6))} to the other. Give the part of it on one side."
            : null;
    }
}
