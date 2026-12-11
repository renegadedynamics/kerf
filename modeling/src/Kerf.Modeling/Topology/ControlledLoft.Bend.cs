namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // A span whose sections turn less than this to each other, or whose turn is about an axis further than this many of
    // the loft's sizes away, is measured straight only: there the bend's region is the straight one to rounding
    private const double LeastBend = 1e-9;
    private const double FurthestBendAxis = 1e6;
    // Steps of the secant search for the bend's plane that holds a point
    private const int FrameSteps = 8;

    /// <summary>
    /// A span whose sections turn to each other (decision 85006), and the region its sections sweep along the bend, which
    /// depends on the sections alone, not on how the loft is interpolated. The sections' frames are carried from the
    /// loft's frame by the least turn from each normal to the next; the rigid screw motion G taking the span's first frame
    /// to its second (a turn of <see cref="Angle"/> about <see cref="Axis"/> through <see cref="Origin"/>, and a shift of
    /// <see cref="Shift"/> along it) is followed a share τ of the way, G(τ). The first section moved by G(τ) is the
    /// section round the bend at τ: like sections on an arc sweep the arc's tube exactly. The straight loft cuts the
    /// corner: at τ its section is the first scaled towards the axis by f(τ) = cos(θ/2)/cos((τ − ½)θ). Between the two the
    /// loft may run anywhere; past both it strays.
    /// </summary>
    private sealed class BendSpan
    {
        public required Point3D Origin { get; init; }
        public required Vector3D Axis { get; init; }
        public required double Angle { get; init; }
        public required double Shift { get; init; }
        // The first section's normal and center, and the direction in its plane square to the axis, away from it
        public required Vector3D Normal { get; init; }
        public required Point3D Center { get; init; }
        public required Vector3D Out { get; init; }
        // At a half turn exactly, the same motion the other way round, which may as well be the bend's
        public BendSpan? Reverse { get; init; }

        /// <summary>A point taken back by G(τ)⁻¹, so the bend's section at τ lies on the first.</summary>
        public Point3D Back(Point3D p, double tau)
        {
            var d = p - Origin - Axis * (tau * Shift);
            var (sin, cos) = Math.SinCos(-tau * Angle);
            return Origin + (d * cos + Axis.Cross(d) * sin + Axis * (Axis.Dot(d) * (1 - cos)));
        }

        /// <summary>
        /// The straight loft's share towards the axis at τ. Past a half turn the chord passes beyond the axis (a share
        /// below 0), and near the ends, where the plane at τ doesn't meet the chord, nothing inward is excluded.
        /// </summary>
        public double Corner(double tau)
        {
            var c = Math.Cos((tau - 0.5) * Angle);
            return c > 0 ? Math.Cos(Angle / 2) / c : double.NegativeInfinity;
        }

        /// <summary>A point by its distance out from the axis (in the first section's plane), along the axis, and off that plane.</summary>
        public BendPoint Of(Point3D q)
        {
            var d = q - Origin;
            return new BendPoint(d.Dot(Out), d.Dot(Axis), (q - Center).Dot(Normal));
        }

        /// <summary>The share of the turn at which a point lies round the axis (a first guess at its τ).</summary>
        public double Round(Point3D p)
        {
            var d = p - Origin;
            return Math.Atan2(d.Dot(Axis.Cross(Out)), d.Dot(Out)) / Angle;
        }
    }

    private readonly record struct BendPoint(double Out, double Along, double Off);

    /// <summary>The spans that bend, each with its screw motion (see <see cref="BendSpan"/>); null where none does.</summary>
    private static BendSpan?[]? Bends(IReadOnlyList<Station> sections, bool closed, Frame loftFrame, double size)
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
            var chord = sections[s].Centroid - sections[s - 1].Centroid;
            frames[s] = [LeastTurn(a, b, chord, frames[s - 1][0]), LeastTurn(a, b, chord, frames[s - 1][1]), LeastTurn(a, b, chord, frames[s - 1][2])];
            if (a.Cross(b).Magnitude > LeastBend)
                any = true;
        }
        if (closed && sections[k - 1].Normal.Cross(sections[0].Normal).Magnitude > LeastBend)
            any = true;
        if (!any)
            return null;

        var result = new BendSpan?[spans];
        var found = false;
        for (int s = 0; s < spans; s++)
        {
            var e = (s + 1) % k;
            // A span to a sharp tip is measured straight only: a point has no plane to turn (decision 88004)
            if (!sections[s].Bends || !sections[e].Bends)
                continue;
            var (r0, r1) = (frames[s], frames[e]);
            // The turn Q = R1·R0ᵀ, its angle and axis
            Vector3D Q(Vector3D x) => r1[0] * x.Dot(r0[0]) + r1[1] * x.Dot(r0[1]) + r1[2] * x.Dot(r0[2]);
            var (qx, qy, qz) = (Q(new Vector3D(1, 0, 0)), Q(new Vector3D(0, 1, 0)), Q(new Vector3D(0, 0, 1)));
            var skew = new Vector3D(qy.Z - qz.Y, qz.X - qx.Z, qx.Y - qy.X);
            var cos = Math.Clamp((qx.X + qy.Y + qz.Z - 1) / 2, -1, 1);
            var angle = Math.Atan2(skew.Magnitude / 2, cos);
            if (!(angle > LeastBend))
                continue;
            // The axis: from the skew part, 2 sin θ times the axis, within a quarter turn; beyond it from the symmetric
            // part, (Q + Qᵀ)/2 − cos θ·I = (1 − cos θ)·k·kᵀ, whose largest column lies along the axis and stays well
            // defined up to and at a half turn (where the skew part vanishes), its sign taken from the skew part
            Vector3D axis;
            if (cos > 0)
                axis = skew.Normalized();
            else
            {
                var columns = new[] { qx, qy, qz };
                var rows = new[] { new Vector3D(qx.X, qy.X, qz.X), new Vector3D(qx.Y, qy.Y, qz.Y), new Vector3D(qx.Z, qy.Z, qz.Z) };
                var units = new[] { new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), new Vector3D(0, 0, 1) };
                var best = Enumerable.Range(0, 3).Select(j => 0.5 * (columns[j] + rows[j]) - units[j] * cos).MaxBy(c => c.Magnitude);
                axis = best.Normalized();
                if (axis.Dot(skew) < 0)
                    axis = -axis;
            }
            var (c0, c1) = (sections[s].Centroid, sections[e].Centroid);
            var t = c1 - c0;
            // The way round: beyond a quarter turn, sections whose chord runs back against their normals (t·(n0 + n1) < 0)
            // turn the long way, more than half round, the same motion at its end; where the chord lies square to both
            // (a half turn exactly) either way may be the bend's, and both are kept
            var ahead = cos < 0 && t.Magnitude > 0 ? t.Dot(sections[s].Normal + sections[e].Normal) / t.Magnitude : 1;
            if (ahead < -1e-9)
                (axis, angle) = (-axis, 2 * Math.PI - angle);
            // The screw axis: the points x with (I − Q)x = t across it, t the move of the first center
            var across = t - axis * t.Dot(axis);
            var offset = 0.5 * across + 0.5 / Math.Tan(angle / 2) * axis.Cross(across);
            var middle = 0.5 * t;
            offset += axis * (middle - offset).Dot(axis);
            if (!((offset - middle).Magnitude <= FurthestBendAxis * Math.Max(1, size)))
                continue;
            var origin = c0 + offset;
            var normal = sections[s].Normal;
            var arm = c0 - origin;
            var outward = arm - axis * arm.Dot(axis);
            outward -= normal * outward.Dot(normal);
            if (!(outward.Magnitude > 1e-9 * Math.Max(1, size)))
                continue;
            result[s] = new BendSpan
            {
                Origin = origin,
                Axis = axis,
                Angle = angle,
                Shift = t.Dot(axis),
                Normal = normal,
                Center = c0,
                Out = outward.Normalized(),
                Reverse = !(Math.Abs(ahead) <= 1e-9) ? null : new BendSpan
                {
                    Origin = origin,
                    Axis = -axis,
                    Angle = 2 * Math.PI - angle,
                    Shift = -t.Dot(axis),
                    Normal = normal,
                    Center = c0,
                    Out = outward.Normalized(),
                },
            };
            found = true;
        }
        return found ? result : null;
    }

    /// <summary>
    /// The least turn taking unit a to unit b, applied to x. Where a and b are opposite there is none: the half turn about
    /// the axis square to a and to the chord between the sections' centers is taken (a bend's own, where the sections lie
    /// round it), or, the chord along a, the frame is kept (the span is then measured straight).
    /// </summary>
    private static Vector3D LeastTurn(Vector3D a, Vector3D b, Vector3D chord, Vector3D x)
    {
        var w = a.Cross(b);
        var c = a.Dot(b);
        if (!(c > -1 + 1e-9))
        {
            var h = a.Cross(chord);
            if (!(h.Magnitude > 1e-9 * chord.Magnitude))
                return x;
            h = h.Normalized();
            return h * (2 * h.Dot(x)) - x;
        }
        var wx = w.Cross(x);
        return x + wx + w.Cross(wx) * (1 / (1 + c));
    }

    /// <summary>
    /// How far a point of a bending span lies outside the region its sections sweep along the bend (see
    /// <see cref="BendSpan"/>), as a length. The bend's plane that holds it is found (where none does, it lies beyond an
    /// end, by its distance past that end's plane); taken back onto the first section's plane, it is compared with the two
    /// sections' points at its u (the second taken back by the whole motion): along the axis, between them; out from the
    /// axis, between the straight loft's (the nearer, scaled towards the axis by f(τ)) and the further; and from the
    /// center, which may stand anywhere from the bend's own to the straight loft's, within the larger of the two
    /// sections' distances from it.
    /// </summary>
    private static double BendExcess(BendSpan bend, double v0, double v1, Point3D p, double vAt, in BendEnds ends, double size)
    {
        var excess = OneBendExcess(bend, v0, v1, p, vAt, ends, size);
        // The other way round shares the first section's plane, its distances along the axis the other way
        if (bend.Reverse is { } other && excess > 0)
            excess = Math.Min(excess, OneBendExcess(other, v0, v1, p, vAt, ends.Flipped(), size));
        return excess;
    }

    private static double OneBendExcess(BendSpan bend, double v0, double v1, Point3D p, double vAt, in BendEnds ends, double size)
    {
        var tolerance = 1e-12 * Math.Max(1, size);
        var (aOff, bOff) = (ends.A.Off, ends.B.Off);
        double along = 0;
        var at = bend.Round(p);
        at = double.IsFinite(at) ? Math.Clamp(at, 0, 1) : Math.Clamp((vAt - v0) / (v1 - v0), 0, 1);
        var ft = PastBendPlane(bend, p, at, aOff, bOff, out var q);
        if (Math.Abs(ft) > tolerance)
        {
            var f0 = PastBendPlane(bend, p, 0, aOff, bOff, out var q0);
            if (f0 <= 0)
                (along, at, q) = (-f0, 0, q0);
            else
            {
                var f1 = PastBendPlane(bend, p, 1, aOff, bOff, out var q1);
                if (f1 >= 0)
                    (along, at, q) = (f1, 1, q1);
                else
                {
                    // The secant from the first guess, kept within the bracket
                    var (lo, flo, hi, fhi) = (0.0, f0, 1.0, f1);
                    var tau = at;
                    for (int i = 0; i < FrameSteps && Math.Abs(ft) > tolerance; i++)
                    {
                        if (ft > 0)
                            (lo, flo) = (tau, ft);
                        else
                            (hi, fhi) = (tau, ft);
                        var next = lo - flo * (hi - lo) / (fhi - flo);
                        if (!(next > lo && next < hi))
                            next = (lo + hi) / 2;
                        tau = next;
                        ft = PastBendPlane(bend, p, tau, aOff, bOff, out q);
                    }
                    at = tau;
                }
            }
        }
        var g = bend.Of(q);
        var corner = bend.Corner(at);
        var excess = along;
        excess = Math.Max(excess, Past(g.Along, ends.A.Along, ends.B.Along));
        var (near, far) = (Math.Min(ends.A.Out, ends.B.Out), Math.Max(ends.A.Out, ends.B.Out));
        excess = Math.Max(excess, Math.Max(0, Math.Max(g.Out - far, corner * near - g.Out)));
        // From the center, which may stand anywhere between the bend's (c) and the straight loft's (f·c)
        var off = Math.Max(0, Math.Max(g.Out - ends.CenterOut, corner * ends.CenterOut - g.Out));
        var r = Math.Sqrt(off * off + (g.Along - ends.CenterAlong) * (g.Along - ends.CenterAlong));
        return Math.Max(excess, r - Math.Max(ends.RadiusA, ends.RadiusB));
    }

    // How far p lies past the bend's plane at τ, in the first section's terms (0 on a planar section's plane), and p taken back
    private static double PastBendPlane(BendSpan bend, Point3D p, double tau, double aOff, double bOff, out Point3D back)
    {
        back = bend.Back(p, tau);
        return (back - bend.Center).Dot(bend.Normal) - ((1 - tau) * aOff + tau * bOff);
    }

    private static double Past(double x, double a, double b) => Math.Max(0, Math.Max(x - Math.Max(a, b), Math.Min(a, b) - x));

    /// <summary>
    /// A bending span's two sections at a u, on the first section's plane (the second taken back by the whole motion),
    /// the first section's center there, and each point's distance from it.
    /// </summary>
    private readonly record struct BendEnds(BendPoint A, BendPoint B, double CenterOut, double CenterAlong, double RadiusA, double RadiusB)
    {
        public BendEnds Flipped() => new(A with { Along = -A.Along }, B with { Along = -B.Along }, CenterOut, -CenterAlong, RadiusA, RadiusB);

        public static BendEnds Of(BendSpan bend, Point3D a, Point3D b)
        {
            var (ga, gb, gc) = (bend.Of(a), bend.Of(bend.Back(b, 1)), bend.Of(bend.Center));
            static double Radius(BendPoint g, BendPoint c) => Math.Sqrt((g.Out - c.Out) * (g.Out - c.Out) + (g.Along - c.Along) * (g.Along - c.Along));
            return new BendEnds(ga, gb, gc.Out, gc.Along, Radius(ga, gc), Radius(gb, gc));
        }
    }
}
