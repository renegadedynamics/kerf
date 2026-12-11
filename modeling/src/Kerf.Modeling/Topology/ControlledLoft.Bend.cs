namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // A span whose sections turn less than this to each other, or whose turn is about an axis further than this many of
    // the loft's sizes away, is measured as straight: the bend frame's figures would be lost to rounding there, and the
    // straight measure is the bend measure's limit
    private const double LeastBend = 1e-9;
    private const double FurthestBendAxis = 1e6;
    // Steps of the secant search for the frame whose plane holds a point
    private const int FrameSteps = 8;

    /// <summary>
    /// A span that bends (decision 85006): its sections' normals turn about an axis. The sections' frames are carried from
    /// the loft's frame by the least turn between neighboring normals; the span's turn is about the screw axis of the
    /// motion taking its first section's frame to its second's, and <see cref="Origin"/> is the point of that axis nearest
    /// the span's middle. Each section's frame is interpolated along the loft by the loft's own rule, as three points
    /// <c>origin + size·F_k</c> (<see cref="Rows"/>), so the frame at any v is the rule's blend of the sections' frames:
    /// a loft through congruent sections round the bend, made by the same rule, keeps the same place in it at every v.
    /// The frame's axes are chosen so that one runs along the turn's axis and one towards the
    /// sections' centers, so a section in a plane through the axis moves in the frame along one sequence of numbers, as
    /// NoOvershoot's slopes need to follow it exactly.
    /// </summary>
    private sealed class BendSpan
    {
        public required Point3D Origin { get; init; }
        // The frame's three axes at each end of the span, as world vectors (orthonormal)
        public required Vector3D[] Start { get; init; }
        public required Vector3D[] End { get; init; }
        // The section's normal in the frame (the same at both ends) and two axes square to it
        public required Vector3D Normal { get; init; }
        public required Vector3D Across1 { get; init; }
        public required Vector3D Across2 { get; init; }
        // The three frame points' poles along the loft, as the rule made them
        public required H4[][] Rows { get; init; }
        public required Point3D Base { get; init; }
        public required double Scale { get; init; }
        public required BendFrame StartFrame { get; init; }
        public required BendFrame EndFrame { get; init; }
        public required double V0 { get; init; }
        public required double V1 { get; init; }
        // The frames at the measure's samples along the span (the same v for every u), made with the span
        public required BendFrame[] Samples { get; init; }

        // The rule's blend of the frames at t
        public BendFrame FrameAt(double t, LoftBasis vBasis)
        {
            var m = (int)Math.Round((t - V0) / (V1 - V0) * OvershootAlong);
            if (m > 0 && m < OvershootAlong && t == V0 + (V1 - V0) * m / OvershootAlong)
                return Samples[m];
            return Blend(Rows, Base, Scale, t, vBasis);
        }

        public static BendFrame Blend(H4[][] rows, Point3D origin, double scale, double t, LoftBasis vBasis)
        {
            Vector3D Axis(int m) => (vBasis.Evaluate(rows[m], t).Point - origin) * (1 / scale);
            return BendFrame.Of(Axis(0), Axis(1), Axis(2));
        }
    }

    /// <summary>A frame's three axes (not orthonormal between sections) and what takes a vector into its terms.</summary>
    private readonly record struct BendFrame(Vector3D W0, Vector3D W1, Vector3D W2, Vector3D C23, Vector3D C31, Vector3D C12, double Det, bool Ok)
    {
        public static BendFrame Of(Vector3D w0, Vector3D w1, Vector3D w2)
        {
            var (c23, c31, c12) = (w1.Cross(w2), w2.Cross(w0), w0.Cross(w1));
            var det = w0.Dot(c23);
            // Nearly flat: the blend has lost a direction
            var ok = Math.Abs(det) > 1e-3 * w0.Magnitude * w1.Magnitude * w2.Magnitude;
            return new BendFrame(w0, w1, w2, c23, c31, c12, det, ok);
        }

        public Vector3D In(Vector3D y) => new Vector3D(y.Dot(C23), y.Dot(C31), y.Dot(C12)) * (1 / Det);

        public Vector3D Out(Vector3D q) => W0 * q.X + W1 * q.Y + W2 * q.Z;
    }

    /// <summary>
    /// The spans that bend, each with its frame (see <see cref="BendSpan"/>); null for a span that doesn't, and null for
    /// the whole loft where none does.
    /// </summary>
    private static BendSpan?[]? Bends(List<Section> sections, Column[] columns, double[] v, bool closed, Frame loftFrame, double size,
                                      Func<Column, H4[,]> gridOf, LoftBasis vBasisOf)
    {
        var k = sections.Count;
        var spans = closed ? k : k - 1;
        // Each section's frame, carried from the loft's frame by the least turn from each normal to the next
        var frames = new Vector3D[k][];
        frames[0] = [loftFrame.E1, loftFrame.E2, loftFrame.E3];
        var any = false;
        for (int s = 1; s < k; s++)
        {
            var (a, b) = (sections[s - 1].Normal, sections[s].Normal);
            frames[s] = [.. frames[s - 1].Select(x => LeastTurn(a, b, x))];
            if (a.Cross(b).Magnitude > LeastBend)
                any = true;
        }
        if (closed && sections[k - 1].Normal.Cross(sections[0].Normal).Magnitude > LeastBend)
            any = true;
        if (!any)
            return null;

        var result = new BendSpan?[spans];
        var bases = new Vector3D[spans][];
        var origins = new Point3D[spans];
        var axes = new Vector3D[spans];
        for (int s = 0; s < spans; s++)
        {
            var e = (s + 1) % k;
            var (r0, r1) = (frames[s], frames[e]);
            // The turn Q = R1·R0ᵀ, its angle and axis
            Vector3D Q(Vector3D x) => r1[0] * x.Dot(r0[0]) + r1[1] * x.Dot(r0[1]) + r1[2] * x.Dot(r0[2]);
            var (qx, qy, qz) = (Q(new Vector3D(1, 0, 0)), Q(new Vector3D(0, 1, 0)), Q(new Vector3D(0, 0, 1)));
            var skew = new Vector3D(qy.Z - qz.Y, qz.X - qx.Z, qx.Y - qy.X);
            var cos = Math.Clamp((qx.X + qy.Y + qz.Z - 1) / 2, -1, 1);
            var sin = skew.Magnitude / 2;
            var angle = Math.Atan2(sin, cos);
            if (!(angle > LeastBend) || angle > Math.PI - 1e-3)
                continue;
            var axis = skew.Normalized();
            // The screw axis: the points x with (I − Q)x = t across it, t the motion's move of the first center
            var (c0, c1) = (sections[s].Centroid, sections[e].Centroid);
            var t = c1 - c0;
            var across = t - axis * t.Dot(axis);
            var offset = 0.5 * across + 0.5 / Math.Tan(angle / 2) * axis.Cross(across);
            var middle = 0.5 * (c1 - c0);
            offset += axis * (middle - offset).Dot(axis);
            if (!((offset - middle).Magnitude <= FurthestBendAxis * Math.Max(1, size)))
                continue;
            var origin = c0 + offset;
            // The frame's axes in the section frame's terms: along the axis, towards the center across it, and the third
            var along = new Vector3D(axis.Dot(r0[0]), axis.Dot(r0[1]), axis.Dot(r0[2]));
            var toward = c0 - origin;
            var center = new Vector3D(toward.Dot(r0[0]), toward.Dot(r0[1]), toward.Dot(r0[2]));
            var b1 = center - along * center.Dot(along);
            if (!(b1.Magnitude > 1e-12 * Math.Max(1, toward.Magnitude)))
            {
                var pick = Math.Abs(along.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
                b1 = pick - along * pick.Dot(along);
            }
            b1 = b1.Normalized();
            bases[s] = [b1, along, b1.Cross(along)];
            origins[s] = origin;
            axes[s] = axis;
        }
        if (bases.All(x => x is null))
            return null;

        // The frame points of every bending span, interpolated along the loft by the loft's rule in one column
        var count = 3 * spans;
        var scale = Math.Max(1, size);
        var basePoint = sections[0].Centroid;
        var curves = new HCurve[k];
        for (int s = 0; s < k; s++)
        {
            var poles = new H4[count];
            for (int span = 0; span < spans; span++)
                for (int m = 0; m < 3; m++)
                {
                    var axis = bases[span] is { } b ? Of(frames[s], b[m]) : frames[s][m];
                    poles[3 * span + m] = H4.Of(basePoint + scale * axis, 1);
                }
            curves[s] = new HCurve(1, [.. Enumerable.Repeat(0.0, 2), .. Enumerable.Range(1, count - 2).Select(i => (double)i / (count - 1)), .. Enumerable.Repeat(1.0, 2)], poles);
        }
        var column = new Column
        {
            B0 = 0,
            B1 = 1,
            Piece = [],
            TA = [],
            TB = [],
            Curves = curves,
            // At an end with a condition, the frame turns about its span's bend as fast as the condition carries the loft on
            Derivatives = [.. Enumerable.Range(0, columns[0].Derivatives.Length).Select(s => columns[0].Derivatives[s] is null ? null : EndTurn(s))],
            Guess = new Func<double, double>?[k],
        };
        var grid = gridOf(column);

        // The frame points' derivatives at an end with a condition: the turn about the end span's bend axis whose move of
        // the section's center best matches the loft's mean derivative there (nothing where that span doesn't bend)
        H4[] EndTurn(int s)
        {
            var turn = new H4[count];
            var span = s == 0 ? 0 : spans - 1;
            if (bases[span] is null)
                return turn;
            var sum = new Vector3D(0, 0, 0);
            var n = 0;
            foreach (var c in columns)
                for (int i = 0; i < c.Derivatives[s]!.Length; i++)
                {
                    var (d, w) = (c.Derivatives[s]![i], c.Curves[s].Poles[i].W);
                    sum += new Vector3D(d.X, d.Y, d.Z) * (1 / w);
                    n++;
                }
            var mean = sum * (1.0 / Math.Max(1, n));
            var arm = axes[span].Cross(sections[s].Centroid - origins[span]);
            if (!(arm.Magnitude > 1e-12 * scale))
                return turn;
            var rate = mean.Dot(arm) / arm.Dot(arm);
            for (int other = 0; other < spans; other++)
                for (int m = 0; m < 3; m++)
                {
                    var axis = bases[other] is { } b ? Of(frames[s], b[m]) : frames[s][m];
                    turn[3 * other + m] = H4.OfVector(scale * rate * axes[span].Cross(axis));
                }
            return turn;
        }
        for (int s = 0; s < spans; s++)
        {
            if (bases[s] is not { } b)
                continue;
            var e = (s + 1) % k;
            var rows = new H4[3][];
            for (int m = 0; m < 3; m++)
            {
                rows[m] = new H4[grid.GetLength(1)];
                for (int j = 0; j < rows[m].Length; j++)
                    rows[m][j] = grid[3 * s + m, j];
            }
            var start = new[] { Of(frames[s], b[0]), Of(frames[s], b[1]), Of(frames[s], b[2]) };
            var end = new[] { Of(frames[e], b[0]), Of(frames[e], b[1]), Of(frames[e], b[2]) };
            var n = sections[s].Normal;
            var normal = new Vector3D(n.Dot(start[0]), n.Dot(start[1]), n.Dot(start[2])).Normalized();
            var pick = Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            var across1 = (pick - normal * pick.Dot(normal)).Normalized();
            result[s] = new BendSpan
            {
                Origin = origins[s],
                Start = start,
                End = end,
                StartFrame = BendFrame.Of(start[0], start[1], start[2]),
                EndFrame = BendFrame.Of(end[0], end[1], end[2]),
                Normal = normal,
                Across1 = across1,
                Across2 = normal.Cross(across1),
                Rows = rows,
                V0 = v[s],
                V1 = v[s + 1],
                Samples = [.. Enumerable.Range(0, OvershootAlong).Select(m => BendSpan.Blend(rows, basePoint, scale, v[s] + (v[s + 1] - v[s]) * m / OvershootAlong, vBasisOf))],
                Base = basePoint,
                Scale = scale,
            };
        }
        return result;
    }

    // A frame's axis given in its terms, as a world vector
    private static Vector3D Of(Vector3D[] frame, Vector3D b) => frame[0] * b.X + frame[1] * b.Y + frame[2] * b.Z;

    /// <summary>The least turn taking unit a to unit b, applied to x.</summary>
    private static Vector3D LeastTurn(Vector3D a, Vector3D b, Vector3D x)
    {
        var w = a.Cross(b);
        var c = a.Dot(b);
        // Opposite normals: no least turn; the frame is kept (the span is then measured straight)
        if (!(c > -1 + 1e-9))
            return x;
        var wx = w.Cross(x);
        return x + wx + w.Cross(wx) * (1 / (1 + c));
    }

    /// <summary>
    /// How far a point of a bending span lies outside its two sections in the span's frame: the frame whose plane holds
    /// it is found along the span (where none does, it lies beyond an end, by its distance past that end's plane); there
    /// it is compared, across the normal, with the two sections' points at its u, coordinate by coordinate and by its
    /// distance from the centers' line, each excess turned back into a length. Null where the frame is degenerate (the
    /// rule's blend of the frames nearly flat), where the straight measure stands.
    /// </summary>
    private static double? BendExcess(BendSpan bend, double v0, double v1, Point3D p, double vAt, in BendEnds ends, LoftBasis vBasis, double size)
    {
        var tolerance = 1e-9 * Math.Max(1, size);
        var y = p - bend.Origin;
        var at = Math.Clamp(vAt, v0, v1);
        double along = 0;
        // Most points lie in the frame at their own v, or near it
        if (!PastPlane(bend, ends, v0, v1, at, y, vBasis, out var ft, out var local, out var frame))
            return null;
        if (Math.Abs(ft) > tolerance)
        {
            if (!PastPlane(bend, ends, v0, v1, v0, y, vBasis, out var f0, out local, out frame))
                return null;
            if (f0 <= 0)
                (along, at) = (-f0, v0);
            else
            {
                if (!PastPlane(bend, ends, v0, v1, v1, y, vBasis, out var f1, out local, out frame))
                    return null;
                if (f1 >= 0)
                    (along, at) = (f1, v1);
                else
                {
                    // The secant from the point's own v, kept within the bracket
                    var (lo, flo, hi, fhi) = (v0, f0, v1, f1);
                    var t = at;
                    for (int i = 0; i < FrameSteps && Math.Abs(ft) > tolerance; i++)
                    {
                        if (ft > 0)
                            (lo, flo) = (t, ft);
                        else
                            (hi, fhi) = (t, ft);
                        var next = lo - flo * (hi - lo) / (fhi - flo);
                        if (!(next > lo && next < hi))
                            next = (lo + hi) / 2;
                        t = next;
                        if (!PastPlane(bend, ends, v0, v1, t, y, vBasis, out ft, out local, out frame))
                            return null;
                    }
                    at = t;
                }
            }
        }
        var excess = along;
        var (n, a1, a2) = (bend.Normal, bend.Across1, bend.Across2);
        excess = Math.Max(excess, Past(local.Dot(a1), ends.A.Dot(a1), ends.B.Dot(a1)) * frame.Out(a1).Magnitude);
        excess = Math.Max(excess, Past(local.Dot(a2), ends.A.Dot(a2), ends.B.Dot(a2)) * frame.Out(a2).Magnitude);
        var lambda = (at - v0) / (v1 - v0);
        var off = local - (ends.CenterA + (ends.CenterB - ends.CenterA) * lambda);
        off -= n * off.Dot(n);
        var r = off.Magnitude;
        var most = Math.Max(ends.RadiusA, ends.RadiusB);
        if (r > most)
            excess = Math.Max(excess, (r - most) * frame.Out(off * (1 / r)).Magnitude);
        return excess;
    }

    // How far the point (from the bend's origin) lies past the plane interpolated between its sections', in the frame at t
    private static bool PastPlane(BendSpan bend, in BendEnds ends, double v0, double v1, double t, Vector3D y, LoftBasis vBasis,
                                  out double past, out Vector3D local, out BendFrame frame)
    {
        frame = t == v0 ? bend.StartFrame : t == v1 ? bend.EndFrame : bend.FrameAt(t, vBasis);
        if (!frame.Ok)
        {
            (past, local) = (0, default);
            return false;
        }
        local = frame.In(y);
        var lambda = (t - v0) / (v1 - v0);
        past = local.Dot(bend.Normal) - ((1 - lambda) * ends.ANormal + lambda * ends.BNormal);
        return true;
    }

    private static double Past(double x, double a, double b) => Math.Max(0, Math.Max(x - Math.Max(a, b), Math.Min(a, b) - x));

    /// <summary>A bending span's two sections at a u, in its frame: their points, their centers, and the points' distances from the centers across the normal.</summary>
    private readonly record struct BendEnds(Vector3D A, Vector3D B, Vector3D CenterA, Vector3D CenterB, double RadiusA, double RadiusB, double ANormal, double BNormal)
    {
        public static BendEnds Of(BendSpan bend, Point3D a, Point3D b, Point3D centerA, Point3D centerB)
        {
            static Vector3D In(Vector3D[] f, Vector3D d) => new(d.Dot(f[0]), d.Dot(f[1]), d.Dot(f[2]));
            var (ga, gb) = (In(bend.Start, a - bend.Origin), In(bend.End, b - bend.Origin));
            var (ca, cb) = (In(bend.Start, centerA - bend.Origin), In(bend.End, centerB - bend.Origin));
            double Across(Vector3D d) => (d - bend.Normal * d.Dot(bend.Normal)).Magnitude;
            return new BendEnds(ga, gb, ca, cb, Across(ga - ca), Across(gb - cb), ga.Dot(bend.Normal), gb.Dot(bend.Normal));
        }
    }
}
