// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// A free end that runs out through more than one face (unit 18D). Where an edge ends on a face it runs past, the tool stands out past
/// that face, and what it takes is the section, run along the edge as far as the solid goes. On a prism whose faces meet at other than
/// right angles, a large fillet's section reaches past the face at the edge's end: a hexagonal prism's top edge at 8, whose contact on
/// the top lies past the next side face's far edge, ends on that side face near the edge and on the one beyond it further in. The plane
/// at the end isn't then one plane but, on a convex solid, the nearest of all the faces the edge runs towards, so the length along the
/// edge is the least of their lengths (and the greatest of those behind), each a linear function across the section. The volume, the
/// new face's area, the strips it stands on and what each end face loses are their integrals over the section, piece by piece where
/// each face is the nearest: polygons clipped by lines, less where they cross the fillet's disc, each piece exact, from the planes
/// alone, so the check stays apart from how the Boolean builds it.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>A point of a section in its own plane: x along the first face's inward direction, y square to it, towards the second.</summary>
    private readonly record struct SectionPoint(double X, double Y);

    /// <summary>A linear function across a section: where along the edge a point of it meets a plane.</summary>
    private readonly record struct AcrossSection(double A, double B, double C)
    {
        public double At(in SectionPoint p) => A + B * p.X + C * p.Y;
    }

    /// <summary>A section, with its fillet's disc if it has one: the triangle of edge and contacts, less the disc.</summary>
    private sealed record FlatSection(SectionPoint Contact1, SectionPoint Contact2, SectionPoint? Centre, double Radius)
    {
        public List<SectionPoint> Triangle => [new SectionPoint(0, 0), Contact1, Contact2];

        /// <summary>The area and first moments of a convex polygon of the triangle's, less the disc.</summary>
        public (double Area, double Mx, double My) Moments(List<SectionPoint> polygon)
        {
            (double a, double mx, double my) = PolygonMoments(polygon);
            if (Centre is { } c)
            {
                (double da, double dmx, double dmy) = DiscMoments(polygon, c, Radius);
                (a, mx, my) = (a - da, mx - dmx, my - dmy);
            }
            return (a, mx, my);
        }

        public double Integral(List<SectionPoint> polygon, in AcrossSection f)
        {
            (double a, double mx, double my) = Moments(polygon);
            return f.A * a + f.B * mx + f.C * my;
        }
    }

    /// <summary>The faces of a convex solid of planes, each as a point on it and its outward normal; null if it isn't one.</summary>
    private static (Face Face, Point3D On, Direction3D Normal)[]? ConvexPlanes(Shape shape, Neighbours neighbours)
    {
        Vertex[] vertices = [.. shape.AllVertices()];
        var planes = new List<(Face, Point3D, Direction3D)>();
        foreach (Face face in shape.AllFaces())
        {
            if (neighbours.Normal(face) is not { } normal || face.AllVertices().Length == 0)
            {
                return null;
            }
            Point3D on = Kerf.Engine.Topology.Brep.Tool.Pnt(face.AllVertices()[0]);
            foreach (Vertex vertex in vertices)
            {
                double tolerance = Math.Max(Tolerance, Math.Max(Kerf.Engine.Topology.Brep.Tool.Tolerance(vertex), Kerf.Engine.Topology.Brep.Tool.Tolerance(face)));
                if (new Vector3D(on, Kerf.Engine.Topology.Brep.Tool.Pnt(vertex)).Dot(new Vector3D(normal)) > tolerance)
                {
                    return null;
                }
            }
            planes.Add((face, on, normal));
        }
        return [.. planes];
    }

    private sealed partial record Prism
    {
        /// <summary>At the first end, every face of a convex solid the edge runs back through, where one past the face at its end is
        /// nearer somewhere across the section; null for the end's own plane alone.</summary>
        public PrismEnd[]? Firsts { get; init; }

        /// <summary>As <see cref="Firsts"/>, at the last end.</summary>
        public PrismEnd[]? Lasts { get; init; }

        /// <summary>How far the section runs along the edge at this point of it.</summary>
        public double Length(in Vector3D offset) => Between(offset);

        private double FirstAt(in Vector3D offset)
        {
            if (Firsts is not { } all)
            {
                return First.Along(offset, Corner.Along);
            }
            double most = double.MinValue;
            foreach (PrismEnd end in all)
            {
                most = Math.Max(most, end.Along(offset, Corner.Along));
            }
            return most;
        }

        private double LastAt(in Vector3D offset)
        {
            if (Lasts is not { } all)
            {
                return Last.Along(offset, Corner.Along);
            }
            double least = double.MaxValue;
            foreach (PrismEnd end in all)
            {
                least = Math.Min(least, end.Along(offset, Corner.Along));
            }
            return least;
        }

        /// <summary>This, with its free ends on the solid's faces where another than the end's own is nearer somewhere across the
        /// section; itself if none is; null if that's a face of another selected edge, or the section runs out of the solid.</summary>
        public Prism? WithEndsOn((Face Face, Point3D On, Direction3D Normal)[] planes, IEnumerable<Corner> selected)
        {
            if (!Corner.IsConvex)
            {
                return this;
            }
            Vector3D[] hull = [new Vector3D(0, 0, 0), new Vector3D(Corner.One.Inward) * Cut.On1, new Vector3D(Corner.Two.Inward) * Cut.On2];
            PrismEnd[]? Ends(in PrismEnd own, int sign, out bool refused)
            {
                refused = false;
                if (own.Kind != EndKind.Free)
                {
                    return null;
                }
                var all = new List<PrismEnd>();
                bool nearer = false;
                foreach ((Face face, Point3D on, Direction3D normal) in planes)
                {
                    double towards = normal.Dot(Corner.Along) * sign;
                    if (towards <= 1e-9 || face.IsSame(Corner.One.Face) || face.IsSame(Corner.Two.Face))
                    {
                        continue;
                    }
                    var end = new PrismEnd(EndKind.Free, new Vector3D(Corner.Start, on).Dot(new Vector3D(normal)) / normal.Dot(Corner.Along), normal);
                    all.Add(end);
                    PrismEnd mine = own;
                    if (hull.Any(v => sign * (mine.Along(v, Corner.Along) - end.Along(v, Corner.Along)) > Tolerance))
                    {
                        nearer = true;
                        if (selected.Any(c => !c.Edge.IsSame(Corner.Edge) && (c.One.Face.IsSame(face) || c.Two.Face.IsSame(face))))
                        {
                            refused = true;
                        }
                    }
                }
                return nearer ? [.. all] : null;
            }
            PrismEnd[]? firsts = Ends(First, -1, out bool refusedFirst), lasts = Ends(Last, 1, out bool refusedLast);
            if (refusedFirst || refusedLast)
            {
                return null;
            }
            if (firsts is null && lasts is null)
            {
                return this;
            }
            Prism ended = this with { Firsts = firsts, Lasts = lasts };
            return hull.All(v => ended.Between(v) >= -Tolerance) && WithinSides(planes, Corner, hull) ? ended : null;
        }

        /// <summary>The volume taken, and the change to the area, over a section whose ends are several planes, piece by piece.</summary>
        private (double Volume, double AreaChange) SweptAcross()
        {
            Vector3D e1 = new(Corner.One.Inward), towardsTwo = new(Corner.Two.Inward);
            Vector3D e2 = towardsTwo - e1 * towardsTwo.Dot(e1);
            e2 *= 1 / e2.Magnitude;
            SectionPoint Of(in Vector3D v) => new(v.Dot(e1), v.Dot(e2));
            AcrossSection Linearised(PrismEnd end)
            {
                Vector3D g = new Vector3D(end.Normal) * (1 / end.Normal.Dot(Corner.Along));
                return new AcrossSection(end.At, -g.Dot(e1), -g.Dot(e2));
            }
            double? radius = Cut.Radius;
            var section = new FlatSection(Of(new Vector3D(Corner.One.Inward) * Cut.On1), Of(new Vector3D(Corner.Two.Inward) * Cut.On2),
                                          radius is null ? null : Of(ToCentre), radius ?? 0);
            AcrossSection[] lasts = [.. (Lasts ?? [Last]).Select(Linearised)], firsts = [.. (Firsts ?? [First]).Select(Linearised)];
            PrismEnd[] lastEnds = Lasts ?? [Last], firstEnds = Firsts ?? [First];

            double volume = 0, lost = 0;
            foreach ((int i, List<SectionPoint> piece) in Pieces(section.Triangle, lasts, least: true))
            {
                volume += section.Integral(piece, lasts[i]);
                lost += lastEnds[i].Kind == EndKind.Free ? section.Moments(piece).Area / Math.Abs(lastEnds[i].Normal.Dot(Corner.Along)) : 0;
            }
            foreach ((int i, List<SectionPoint> piece) in Pieces(section.Triangle, firsts, least: false))
            {
                volume -= section.Integral(piece, firsts[i]);
                lost += firstEnds[i].Kind == EndKind.Free ? section.Moments(piece).Area / Math.Abs(firstEnds[i].Normal.Dot(Corner.Along)) : 0;
            }

            double newFace = section.Centre is { } centre
                ? AlongArc(centre, section.Radius, section.Contact1, section.Contact2, lasts, firsts)
                : AlongLine(section.Contact1, section.Contact2, lasts, firsts);
            double strips = AlongLine(new SectionPoint(0, 0), section.Contact1, lasts, firsts) + AlongLine(new SectionPoint(0, 0), section.Contact2, lasts, firsts);
            return (volume, newFace - strips - lost);
        }
    }

    /// <summary>Chamfers on straight edges apart, on a convex solid of planes, once ChFi3d has failed, at a limit or not: on such a
    /// solid what a chamfer of one edge takes is the section run along the edge as far as the solid goes, ends and all, so its tool
    /// runs past the solid both ways and the faces the edge runs out through end it. The answer is checked against the section's
    /// integrals, from the planes alone.</summary>
    private static EngineOutcome? BuildChamfersOnConvex(Shape shape, ChamferSpec[] specs, Face[] referenceFaces)
    {
        if (shape.AllSolids().Length != 1 || shape.Type is not (ShapeType.Solid or ShapeType.Compound))
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var corners = new List<Corner>();
        foreach (ChamferSpec spec in specs)
        {
            Cancellation.ThrowIfRequested();
            if (Read(neighbours, spec.Edge) is not { } corner || !corner.IsConvex
                || corners.Any(c => c.Edge.IsSame(corner.Edge) || c.Edge.AllVertices().Any(v => corner.Edge.AllVertices().Any(w => w.IsSame(v)))))
            {
                return null;
            }
            corners.Add(corner);
        }
        if (ConvexPlanes(shape, neighbours) is not { } planes)
        {
            return null;
        }
        Point3D[] points = [.. shape.AllVertices().Select(static v => Kerf.Engine.Topology.Brep.Tool.Pnt(v))];
        var prisms = new List<Prism>();
        var tools = new List<Shape>();
        for (int i = 0; i < corners.Count; i++)
        {
            Corner corner = corners[i];
            bool referenceIsOne = corner.One.Face.IsSame(referenceFaces[i]);
            double second = specs[i].Distance2 ?? specs[i].Distance;
            double on1 = referenceIsOne ? specs[i].Distance : second, on2 = referenceIsOne ? second : specs[i].Distance;
            var cut = new Cutter(corner, on1, on2, null);

            // Every face of the solid the edge runs out through, either way, as an end
            PrismEnd[] Ends(int sign) =>
                [.. planes.Where(p => p.Normal.Dot(corner.Along) * sign > 1e-9)
                          .Select(p => new PrismEnd(EndKind.Free, new Vector3D(corner.Start, p.On).Dot(new Vector3D(p.Normal)) / p.Normal.Dot(corner.Along), p.Normal))];
            PrismEnd[] firsts = Ends(-1), lasts = Ends(1);
            if (firsts.Length == 0 || lasts.Length == 0)
            {
                return null;
            }
            var prism = new Prism(cut, firsts[0], lasts[0]) { Firsts = firsts, Lasts = lasts };
            Vector3D[] hull = [new Vector3D(0, 0, 0), new Vector3D(corner.One.Inward) * on1, new Vector3D(corner.Two.Inward) * on2];
            if (hull.Any(v => prism.Length(v) < -Tolerance) || !WithinSides(planes, corner, hull))
            {
                return null;
            }
            prisms.Add(prism);

            // Past the solid both ways along the edge, and out past its faces
            double margin = Math.Max(1, Math.Max(on1, on2));
            double from = points.Min(p => new Vector3D(corner.Start, p).Dot(new Vector3D(corner.Along))) - margin;
            double to = points.Max(p => new Vector3D(corner.Start, p).Dot(new Vector3D(corner.Along))) + margin;
            tools.Add(cut.PrismTool(from, to, margin));
        }
        if (Boolean(new Kerf.Engine.Booleans.Api.Cut(), shape, tools, out History? history) is not { } result || result.AllSolids().Length != 1)
        {
            return null;
        }
        (Shape Source, Func<Face, bool> IsNew)[] made = [.. prisms.Select(static p => ((Shape)p.Cut.Corner.Edge, (Func<Face, bool>)(f => p.Cut.IsNewFace(f))))];
        return Checked(shape, result.AllSolids()[0], history ?? new History(), -prisms.Sum(static p => p.Volume), prisms.Sum(static p => p.AreaChange), made, ownSize: true);
    }

    // The section stays inside the faces that run along the edge: past one, it would be off the solid sideways, which the integrals
    // along the edge don't take off. The section is in the triangle of the edge and its contacts, so its corners say
    private static bool WithinSides((Face Face, Point3D On, Direction3D Normal)[] planes, in Corner corner, Vector3D[] hull)
    {
        foreach ((Face face, Point3D on, Direction3D normal) in planes)
        {
            if (Math.Abs(normal.Dot(corner.Along)) > 1e-9)
            {
                continue;
            }
            foreach (Vector3D v in hull)
            {
                if (new Vector3D(on, corner.Start.Translated(v)).Dot(new Vector3D(normal)) > Math.Max(Tolerance, Kerf.Engine.Topology.Brep.Tool.Tolerance(face)))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // Where each of the functions is the least (or the greatest) across the polygon: the polygon clipped by the line where it meets each
    // other, as a list of the pieces that aren't empty
    private static IEnumerable<(int Index, List<SectionPoint> Piece)> Pieces(List<SectionPoint> polygon, AcrossSection[] functions, bool least)
    {
        for (int i = 0; i < functions.Length; i++)
        {
            List<(double X, double Y)> piece = [.. polygon.Select(static p => (p.X, p.Y))];
            for (int k = 0; k < functions.Length && piece.Count > 0; k++)
            {
                if (k == i)
                {
                    continue;
                }

                // Least: f_k - f_i >= 0, as (B_k - B_i) x + (C_k - C_i) y >= A_i - A_k; greatest: the other way
                double s = least ? 1 : -1;
                AcrossSection fi = functions[i], fk = functions[k];
                piece = Clip(piece, s * (fk.B - fi.B), s * (fk.C - fi.C), s * (fi.A - fk.A));
            }
            if (piece.Count >= 3)
            {
                yield return (i, [.. piece.Select(static p => new SectionPoint(p.X, p.Y))]);
            }
        }
    }

    private static double Extreme(AcrossSection[] functions, in SectionPoint p, bool least)
    {
        double value = least ? double.MaxValue : double.MinValue;
        foreach (AcrossSection f in functions)
        {
            value = least ? Math.Min(value, f.At(p)) : Math.Max(value, f.At(p));
        }
        return value;
    }

    // The length along the edge, the least of the last ends' less the greatest of the first ends', integrated along a straight line:
    // linear between the places where one end's nearest plane changes, so the trapezium rule between those is exact
    private static double AlongLine(SectionPoint from, SectionPoint to, AcrossSection[] lasts, AcrossSection[] firsts)
    {
        var breaks = new List<double> { 0, 1 };
        foreach (AcrossSection[] set in new[] { lasts, firsts })
        {
            for (int i = 0; i < set.Length; i++)
            {
                for (int k = i + 1; k < set.Length; k++)
                {
                    double a = set[i].At(from) - set[k].At(from), b = set[i].At(to) - set[k].At(to);
                    if (a != b && a * b < 0)
                    {
                        breaks.Add(a / (a - b));
                    }
                }
            }
        }
        breaks.Sort();
        double length = Math.Sqrt((to.X - from.X) * (to.X - from.X) + (to.Y - from.Y) * (to.Y - from.Y)), sum = 0;
        SectionPoint At(double t) => new(from.X + t * (to.X - from.X), from.Y + t * (to.Y - from.Y));
        double G(double t) => Extreme(lasts, At(t), least: true) - Extreme(firsts, At(t), least: false);
        for (int i = 0; i + 1 < breaks.Count; i++)
        {
            sum += (breaks[i + 1] - breaks[i]) * (G(breaks[i]) + G(breaks[i + 1])) / 2;
        }
        return length * sum;
    }

    // As along a line, along the fillet's arc from one contact to the other, the short way: in pieces between where the nearest plane
    // changes, each the integral of a linear function round a circle
    private static double AlongArc(in SectionPoint centre, double r, in SectionPoint from, in SectionPoint to, AcrossSection[] lasts, AcrossSection[] firsts)
    {
        double start = Math.Atan2(from.Y - centre.Y, from.X - centre.X), end = Math.Atan2(to.Y - centre.Y, to.X - centre.X);
        double sweep = Math.IEEERemainder(end - start, 2 * Math.PI);
        var breaks = new List<double> { 0, 1 };
        foreach (AcrossSection[] set in new[] { lasts, firsts })
        {
            for (int i = 0; i < set.Length; i++)
            {
                for (int k = i + 1; k < set.Length; k++)
                {
                    // (A + B cx + C cy) + B r cos t + C r sin t = 0
                    double a = set[i].A - set[k].A, b = set[i].B - set[k].B, c = set[i].C - set[k].C;
                    double constant = a + b * centre.X + c * centre.Y, rho = r * Math.Sqrt(b * b + c * c);
                    if (rho <= 0 || Math.Abs(constant) > rho)
                    {
                        continue;
                    }
                    double phase = Math.Atan2(c, b), spread = Math.Acos(-constant / rho);
                    foreach (double t in new[] { phase + spread, phase - spread })
                    {
                        double s = Math.IEEERemainder(t - start, 2 * Math.PI) / sweep;
                        if (s > 0 && s < 1)
                        {
                            breaks.Add(s);
                        }
                    }
                }
            }
        }
        breaks.Sort();
        double sum = 0;
        for (int i = 0; i + 1 < breaks.Count; i++)
        {
            double t0 = start + breaks[i] * sweep, t1 = start + breaks[i + 1] * sweep, tm = (t0 + t1) / 2;
            var middle = new SectionPoint(centre.X + r * Math.Cos(tm), centre.Y + r * Math.Sin(tm));
            AcrossSection last = lasts.MinBy(f => f.At(middle)), first = firsts.MaxBy(f => f.At(middle));
            double a = last.A - first.A, b = last.B - first.B, c = last.C - first.C;
            double integral = (a + b * centre.X + c * centre.Y) * (t1 - t0) + b * r * (Math.Sin(t1) - Math.Sin(t0)) - c * r * (Math.Cos(t1) - Math.Cos(t0));
            sum += r * integral * Math.Sign(t1 - t0);
        }
        return sum;
    }

    // The area and first moments of a polygon, positive when it runs anticlockwise
    private static (double Area, double Mx, double My) PolygonMoments(List<SectionPoint> polygon)
    {
        double a = 0, mx = 0, my = 0;
        for (int i = 0; i < polygon.Count; i++)
        {
            SectionPoint p = polygon[i], q = polygon[(i + 1) % polygon.Count];
            double cross = p.X * q.Y - q.X * p.Y;
            a += cross / 2;
            mx += (p.X + q.X) * cross / 6;
            my += (p.Y + q.Y) * cross / 6;
        }
        return (a, mx, my);
    }

    // The area and first moments of what a polygon shares with a disc: from the centre, each side's triangle where it's inside the
    // circle and its sector where it's outside, signed, so that the sum over the sides is the shared region's
    private static (double Area, double Mx, double My) DiscMoments(List<SectionPoint> polygon, in SectionPoint centre, double r)
    {
        double a = 0, mx = 0, my = 0;
        for (int i = 0; i < polygon.Count; i++)
        {
            SectionPoint p = new(polygon[i].X - centre.X, polygon[i].Y - centre.Y);
            SectionPoint q = new(polygon[(i + 1) % polygon.Count].X - centre.X, polygon[(i + 1) % polygon.Count].Y - centre.Y);
            double dx = q.X - p.X, dy = q.Y - p.Y;
            double qa = dx * dx + dy * dy, qb = 2 * (p.X * dx + p.Y * dy), qc = p.X * p.X + p.Y * p.Y - r * r;
            var cuts = new List<double> { 0, 1 };
            double discriminant = qb * qb - 4 * qa * qc;
            if (qa > 0 && discriminant > 0)
            {
                double root = Math.Sqrt(discriminant);
                foreach (double t in new[] { (-qb - root) / (2 * qa), (-qb + root) / (2 * qa) })
                {
                    if (t > 0 && t < 1)
                    {
                        cuts.Add(t);
                    }
                }
            }
            cuts.Sort();
            for (int k = 0; k + 1 < cuts.Count; k++)
            {
                SectionPoint s = new(p.X + cuts[k] * dx, p.Y + cuts[k] * dy), e = new(p.X + cuts[k + 1] * dx, p.Y + cuts[k + 1] * dy);
                double tm = (cuts[k] + cuts[k + 1]) / 2;
                double mxm = p.X + tm * dx, mym = p.Y + tm * dy;
                if (mxm * mxm + mym * mym <= r * r)
                {
                    double cross = s.X * e.Y - e.X * s.Y;
                    a += cross / 2;
                    mx += (s.X + e.X) * cross / 6;
                    my += (s.Y + e.Y) * cross / 6;
                }
                else
                {
                    double theta = Math.Atan2(s.X * e.Y - e.X * s.Y, s.X * e.X + s.Y * e.Y);
                    double sector = r * r * theta / 2;
                    double half = theta / 2, middle = Math.Atan2(s.Y, s.X) + half;
                    double distance = Math.Abs(half) < 1e-12 ? 2 * r / 3 : 2 * r * Math.Sin(half) / (3 * half);
                    a += sector;
                    mx += sector * distance * Math.Cos(middle);
                    my += sector * distance * Math.Sin(middle);
                }
            }
        }
        return (a, mx + a * centre.X, my + a * centre.Y);
    }
}
