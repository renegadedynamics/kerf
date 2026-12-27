// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

#nullable disable warnings

using Kerf.Engine.Booleans.Legacy.Data;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Geometry.Projection;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Fillets.Builder_0;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Fillets;

// Kerf (lane MEC, decision 87303): the corner where four or more straight edges between planes meet and all are rounded by one radius,
// built as what the rolling ball leaves, in the place of OCCT's plate. Not a port.
//
// The ball's centre keeps to the faces moved in by the radius. Where every face touches one ball they still meet in one point, and the
// corner is a piece of that ball. Otherwise they meet in up to n - 2 points joined by up to n - 3 short edges, and the corner is a piece
// of the ball at each point and of a cylinder about each short edge. At a concave corner the same, the ball outside the solid.
internal partial class FilletBuilderBase
{
    /// <summary>One place where the ball rests on three faces or more: its centre, and the faces, by their place round the corner.</summary>
    private sealed record BallRest(Vector3D Centre, List<int> Faces);

    /// <summary>A short edge between two rests, along which the ball rolls on two faces.</summary>
    private sealed record BallRoll(int From, int To, int One, int Two);

    // Points nearer than this are one, and a corner whose shape has an arc or an edge between this and nothing isn't built this way
    private const double BallCornerPoint = 1e-6;

    /// <summary>Whether such corners are built so; not, and they are filled with OCCT's plate (decision 87309).</summary>
    internal bool BallCorners { get; set; } = true;

    /// <summary>How many were.</summary>
    internal int BallCornersMade { get; private set; }

    /// <summary>Builds the corner as pieces of ball and of cylinder; false, and nothing written, where it isn't such a corner.</summary>
    private protected bool PerformBallCorner(int index)
    {
        if (!BallCorners)
        {
            return false;
        }
        Vertex vertex = _vDataMap.FindKey(index);
        List<Stripe> stripes = [.. _vDataMap[index]];
        if (stripes.Distinct().Count() != stripes.Count
            || !stripes.TrueForAll(static s => s.Spine() is FilSpine spine && spine.IsConstant())
            || stripes[0].Spine() is not FilSpine one || !stripes.TrueForAll(s => ((FilSpine)s.Spine()).Radius() == one.Radius()))
        {
            return false;
        }
        double r = one.Radius();

        // The edges and faces round the corner in turn: face k lies between edges k and k + 1
        int n = stripes.Count;
        List<Edge> all = Distinct<Edge>(_veMap[vertex], static s => ShapeCasts.Edge(s));
        if (n < 4 || all.Count != n || _vfMap[vertex].Extent() == 0 || Distinct<Face>(_vfMap[vertex], static s => ShapeCasts.Face(s)).Count != n)
        {
            return false;
        }
        Stripe[] stripe = new Stripe[n];
        SurfData[] data = new SurfData[n];
        bool[] first = new bool[n];
        Vector3D[] along = new Vector3D[n];
        Face[] face = new Face[n];
        Vector3D[] normal = new Vector3D[n];
        int[] beyond = new int[n]; // how many pieces of each round lie nearer the corner than its data
        Point3D apex = Tool.Pnt(vertex);
        Edge at = all[0];
        List<Face> beside = Distinct<Face>(_efMap[at], static s => ShapeCasts.Face(s));
        if (beside.Count != 2)
        {
            return false;
        }
        Face before = beside[0];
        List<Edge> left = all;
        for (int k = 0; k < n; k++)
        {
            if (Distinct<Face>(_efMap[at], static s => ShapeCasts.Face(s)) is not [var a, var b] || stripes.Find(s => EndsBy(s, at)) is not { } own)
            {
                return false;
            }
            face[k] = a.IsSame(before) ? b : a;
            stripe[k] = own;
            int last = ChFi3d_IndexOfSurfData(vertex, own, out int sense);
            first[k] = sense == 1;

            // Past an edge that is nearly smooth the round has rolled on to the next face: such pieces go, as the ball rests here before them
            int inner = last;
            while (inner >= 1 && inner <= own.SetOfSurfData().Length() && !Between(own.SetOfSurfData().Value(inner), a, b))
            {
                inner += sense == 1 ? 1 : -1;
            }
            if (inner < 1 || inner > own.SetOfSurfData().Length())
            {
                return false;
            }
            data[k] = own.SetOfSurfData().Value(inner);
            beyond[k] = Math.Abs(last - inner);
            if (Tool.Surface(face[k]) is not PlaneSurface || Tool.Curve(at, out double from, out double to) is not { } curve
                || new Geometry.Adaptors.CurveAdaptor(curve, from, to).GetType() != CurveKind.Line)
            {
                return false;
            }
            Vector3D direction = new(curve.Value(from), curve.Value(to));
            if (curve.Value(to).DistanceTo(apex) < curve.Value(from).DistanceTo(apex))
            {
                direction = -1.0 * direction;
            }
            if (!(direction.Magnitude > BallCornerPoint))
            {
                return false;
            }
            along[k] = direction / direction.Magnitude;
            normal[k] = Outward(face[k]);
            left = left.FindAll(e => !e.IsSame(at));
            Face here = face[k];
            before = here;
            if (k < n - 1)
            {
                int next = left.FindIndex(e => Distinct<Face>(_efMap[e], static s => ShapeCasts.Face(s)).Exists(f => f.IsSame(here)));
                if (next < 0)
                {
                    return false;
                }
                at = left[next];
            }
        }
        if (!before.IsSame(beside[0]))
        {
            return false;
        }

        // All convex, or all concave: every edge under every other face's plane, or over it. The normals are then the ball's way out
        bool convex = normal.All(m => along.All(d => m.Dot(d) < 1e-9));
        if (!convex)
        {
            if (!normal.All(m => along.All(d => m.Dot(d) > -1e-9)))
            {
                return false;
            }
            normal = [.. normal.Select(static m => -1.0 * m)];
        }
        if (Rests(normal, r) is not { } rests || Rolls(rests, normal, r) is not { } rolls)
        {
            return false;
        }
        int[] rest = new int[n]; // where each edge's round ends
        for (int k = 0; k < n; k++)
        {
            int one1 = (k + n - 1) % n, two = k;
            List<int> of = [.. Enumerable.Range(0, rests.Count).Where(i => rests[i].Faces.Contains(one1) && rests[i].Faces.Contains(two))];
            if (of.Count != 1 || r * (normal[one1] - normal[two]).Magnitude < 10 * BallCornerPoint)
            {
                return false;
            }
            rest[k] = of[0];
        }

        // The parameters along each round where it ends, found before anything is written: on its contact lines, inside them
        double[,] parameter = new double[n, 2];
        int[,] side = new int[n, 2]; // the face, by its place, on each round's sides 1 and 2
        DsDataStructure dStr = _ds.ChangeDS();
        for (int k = 0; k < n; k++)
        {
            for (int s = 1; s <= 2; s++)
            {
                int shape = data[k].Index(s);
                int place = shape <= 0 ? -1 : dStr.Shape(shape).IsSame(face[k]) ? k : dStr.Shape(shape).IsSame(face[(k + n - 1) % n]) ? (k + n - 1) % n : -1;
                if (place < 0 || (s == 2 && place == side[k, 0]))
                {
                    return false;
                }
                side[k, s - 1] = place;
                FaceInterference contact = data[k].Interference(s);
                double p0 = contact.FirstParameter(), p1 = contact.LastParameter();
                Surface round = dStr.Surface(data[k].Surf()).Surface();
                Point3D On(double p)
                {
                    Point2D uv = contact.PCurveOnSurf().Value(p);
                    return round.Value(uv.X, uv.Y);
                }
                Point3D q0 = On(p0), q1 = On(p1), foot = apex + Foot(rest[k], place);
                Vector3D line = new(q0, q1);
                double share = new Vector3D(q0, foot).Dot(line) / line.Dot(line), p = p0 + (p1 - p0) * share;
                double slack = BallCornerPoint / line.Magnitude;
                if (!(line.Magnitude > BallCornerPoint) || !(share > -slack) || !(share < 1 + slack)
                    || (first[k] ? 1 - share : share) * line.Magnitude < BallCornerPoint || On(p).DistanceTo(foot) > BallCornerPoint)
                {
                    return false; // the round doesn't reach so far, or its contact isn't that line
                }
                parameter[k, s - 1] = p;
            }
        }

        BallCornersMade++;
        for (int k = 0; k < n; k++)
        {
            for (int d = 0; d < beyond[k]; d++)
            {
                stripe[k].SetOfSurfData().Remove(ChFi3d_IndexOfSurfData(vertex, stripe[k], out _));
            }
        }

        // The surfaces: a ball at each rest, its seam and poles away from the piece (at half a turn of u), and a cylinder along each roll
        Orientation orientation = convex ? Forward : Reversed;
        double tolerance = Tolerances.Linear;
        int solid = stripe[0].SolidIndex();
        int[] ball = new int[rests.Count];
        SphericalSurface[] sphere = new SphericalSurface[rests.Count];
        Vector3D[] middle = new Vector3D[rests.Count];
        for (int i = 0; i < rests.Count; i++)
        {
            Vector3D sum = new(0, 0, 0);
            foreach (int f in rests[i].Faces)
            {
                sum += normal[f];
            }
            middle[i] = sum / sum.Magnitude;
            sphere[i] = new SphericalSurface(new CoordinateSystem(PolesOutside([.. rests[i].Faces.Select(f => normal[f])], apex + rests[i].Centre)), r);
            ball[i] = NewSurface(sphere[i]);
        }

        Dictionary<(int Ball, int Face), int> points = [];
        int PointAt(int i, int f)
        {
            if (!points.TryGetValue((i, f), out int point))
            {
                point = dStr.AddPoint(new DsPoint(apex + Foot(i, f), 2 * BallCornerPoint));
                points[(i, f)] = point;
            }
            return point;
        }

        // The rounds end in arcs of the ball
        for (int k = 0; k < n; k++)
        {
            int f1 = side[k, 0], f2 = side[k, 1], i = rest[k];
            Stripe s = stripe[k];
            SurfData fd = data[k];
            CommonPoint c1 = new(), c2 = new();
            c1.SetPoint(apex + Foot(i, f1));
            c2.SetPoint(apex + Foot(i, f2));
            fd.ChangeInterference(1).SetParameter(parameter[k, 0], first[k]);
            fd.ChangeInterference(2).SetParameter(parameter[k, 1], first[k]);
            fd.ChangeVertex(first[k], 1) = c1;
            fd.ChangeVertex(first[k], 2) = c2;
            Surface round = dStr.Surface(fd.Surf()).Surface();
            Point2D uv1 = fd.InterferenceOnS1().PCurveOnSurf().Value(parameter[k, 0]), uv2 = fd.InterferenceOnS2().PCurveOnSurf().Value(parameter[k, 1]);
            Curve3D? arc = null;
            Curve2D? onRound = null;
            double from = 0, to = 0;
            ChFi3d_ComputeArete(c1, uv1, c2, uv2, round, ref arc, ref onRound, ref from, ref to, _tolapp3d, _tol2d, out double reached, 0);
            int curve = dStr.AddCurve(new DsCurve(arc, Math.Max(reached, tolerance)));
            s.SetOrientation(Forward, first[k]);
            s.SetCurve(curve, first[k]);
            s.SetIndexPoint(PointAt(i, f1), first[k], 1);
            s.SetIndexPoint(PointAt(i, f2), first[k], 2);
            s.SetParameters(first[k], from, to);
            s.ChangePCurve(first[k]) = onRound;
            Ends(curve, PointAt(i, f1), from, PointAt(i, f2), to);
            OnBall(i, curve, arc, from, to);
            Smooth(curve, ball[i], fd.Surf(), false);
        }

        foreach (BallRoll roll in rolls)
        {
            Vector3D run = rests[roll.To].Centre - rests[roll.From].Centre, axis = run / run.Magnitude, mid = normal[roll.One] + normal[roll.Two];
            var frame = new CoordinateSystem(new Frame3D(apex + rests[roll.From].Centre, new Direction3D(axis), new Direction3D(mid / mid.Magnitude)));
            var cylinder = new CylindricalSurface(frame, r);
            int made = NewSurface(cylinder);
            double turn = Math.Atan2(axis.Dot(mid.Cross(normal[roll.One])) / mid.Magnitude, normal[roll.One].Dot(mid) / mid.Magnitude);
            (int low, int high) = turn < 0 ? (roll.One, roll.Two) : (roll.Two, roll.One);
            double half = Math.Abs(turn), length = run.Magnitude;

            // The arcs at its two ends, where it meets the balls
            foreach ((int i, double v) in new[] { (roll.From, 0.0), (roll.To, length) })
            {
                Curve3D arc = cylinder.VIsoCurve(v);
                int curve = dStr.AddCurve(new DsCurve(arc, tolerance));
                // u runs from -half: the circle's parameter is taken a turn on where it would start below nothing
                double from = 2 * Math.PI - half, to = 2 * Math.PI + half;
                Ends(curve, PointAt(i, low), from, PointAt(i, high), to);
                Curve2D line = new LineCurve2D(new Point2D(-2 * Math.PI, v), new Direction2D(1, 0));
                dStr.ChangeSurfaceInterferences(made).Append(ChFi3d_FilCurveInDS(curve, made, line, v == 0.0 ? Forward : Reversed));
                OnBall(i, curve, arc, from, to);
                Smooth(curve, ball[i], made, false);
            }

            // Its contacts on the two faces
            foreach (int f in new[] { low, high })
            {
                Point3D from = apex + Foot(roll.From, f);
                int curve = dStr.AddCurve(new DsCurve(new LineCurve3D(from, new Direction3D(axis)), tolerance));
                Ends(curve, PointAt(roll.From, f), 0.0, PointAt(roll.To, f), length);
                Curve2D line = new LineCurve2D(new Point2D(f == low ? -half : half, 0.0), new Direction2D(0, 1));
                dStr.ChangeSurfaceInterferences(made).Append(ChFi3d_FilCurveInDS(curve, made, line, f == low ? Reversed : Forward));

                // On the face, what's kept lies away from the corner
                Surface plane = Tool.Surface(face[f]);
                plane.D1(0, 0, out Point3D origin, out Vector3D du, out Vector3D dv);
                Vector3D w = new(origin, from);
                Curve2D onFace = new LineCurve2D(new Point2D(w.Dot(du), w.Dot(dv)), new Direction2D(axis.Dot(du), axis.Dot(dv)));
                Vector3D away = along[f] + along[(f + 1) % n];
                Orientation kept = du.Cross(dv).Cross(axis).Dot(away) > 0 ? Forward : Reversed;
                int shape = dStr.AddShape(face[f]);
                dStr.ChangeShapeInterferences(shape).Append(ChFi3d_FilCurveInDS(curve, shape, onFace, kept));
                Smooth(curve, made, shape, true);
            }
        }
        return true;

        Vector3D Foot(int i, int f) => rests[i].Centre + r * normal[f];

        int NewSurface(Surface surface)
        {
            int made = dStr.AddSurface(new DsSurface(surface, tolerance));
            if (!_eviMap.TryGetValue(vertex, out NCollection_List<int> list))
            {
                _eviMap[vertex] = list = new NCollection_List<int>();
            }
            list.Append(made);
            dStr.ChangeShapeInterferences(solid).Append(new DsSolidSurfaceInterference(new DsTransition(orientation), DsKind.Solid, solid, DsKind.Surface, made));
            return made;
        }

        void Ends(int curve, int point1, double from, int point2, double to)
        {
            dStr.ChangeCurveInterferences(curve).Append(ChFi3d_FilPointInDS(Forward, curve, point1, from));
            dStr.ChangeCurveInterferences(curve).Append(ChFi3d_FilPointInDS(Reversed, curve, point2, to));
        }

        // An arc on the ball's piece, which lies on the side of its middle
        void OnBall(int i, int curve, Curve3D arc, double from, double to)
        {
            double off = tolerance;
            Curve2D onSphere = GeomProjLib.Curve2d(arc, from, to, sphere[i], ref off);
            arc.D1((from + to) / 2, out Point3D p, out Vector3D tangent);
            Vector3D up = new Vector3D(apex + rests[i].Centre, p);
            Orientation way = up.Cross(tangent).Dot(middle[i]) > 0 ? Forward : Reversed;
            dStr.ChangeSurfaceInterferences(ball[i]).Append(ChFi3d_FilCurveInDS(curve, ball[i], onSphere, way));
        }

        void Smooth(int curve, int surface, int other, bool isFace)
        {
            Regul regular = new();
            regular.SetCurve(curve);
            regular.SetS1(surface, false);
            regular.SetS2(other, isFace);
            _regul.Append(regular);
        }

        bool Between(SurfData piece, Face a, Face b)
        {
            bool On(int s, Face f) => piece.Index(s) > 0 && _ds.ChangeDS().Shape(piece.Index(s)).IsSame(f);
            return (On(1, a) && On(2, b)) || (On(1, b) && On(2, a));
        }

        bool EndsBy(Stripe s, Edge edge)
        {
            Spine spine = s.Spine();
            return spine.Edges(1).IsSame(edge) || spine.Edges(spine.EdgeCount).IsSame(edge);
        }
    }

    // A frame for a ball's piece whose corners are these ways out from its centre, with the poles and the seam off the piece. They are in the
    // plane across the way that is nearest to every corner's: all the corners of a pointed solid's lie in the half before it, and so does
    // the piece. The mean of the corners' ways needn't have them so: at a sharp, uneven tip a pole fell inside the piece (decision 87309)
    private static Frame3D PolesOutside(Vector3D[] corners, Point3D centre)
    {
        double Nearest(Vector3D way) => corners.Min(c => c.Dot(way));
        Vector3D middle = new(0, 0, 0);
        double best = double.NegativeInfinity;
        void Try(Vector3D way)
        {
            if (way.Magnitude > 1e-9)
            {
                way /= way.Magnitude;
                foreach (Vector3D w in new[] { way, -1.0 * way })
                {
                    if (Nearest(w) > best + 1e-12)
                    {
                        (middle, best) = (w, Nearest(w));
                    }
                }
            }
        }
        for (int a = 0; a < corners.Length; a++)
        {
            for (int b = a + 1; b < corners.Length; b++)
            {
                Try(corners[a] + corners[b]);
                for (int c = b + 1; c < corners.Length; c++)
                {
                    Try((corners[b] - corners[a]).Cross(corners[c] - corners[a]));
                }
            }
        }

        // The poles, across it, as far from the corners as twelve directions give
        Vector3D x = corners.Select(c => c - (c.Dot(middle) * middle)).MaxBy(static v => v.Magnitude);
        x /= x.Magnitude;
        Vector3D y = middle.Cross(x), pole = y;
        double furthest = double.PositiveInfinity;
        for (int k = 0; k < 12; k++)
        {
            Vector3D way = Math.Cos(k * Math.PI / 12) * y + Math.Sin(k * Math.PI / 12) * x;
            double near = corners.Max(c => Math.Abs(c.Dot(way)));
            if (near < furthest - 1e-9)
            {
                (pole, furthest) = (way, near);
            }
        }
        return new Frame3D(centre, new Direction3D(pole), new Direction3D(-1.0 * middle));
    }

    // A planar face's normal out of the solid
    private static Vector3D Outward(Face face)
    {
        Tool.Surface(face).D1(0, 0, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal / (face.Orientation == Reversed ? -normal.Magnitude : normal.Magnitude);
    }

    // Where a ball of radius r inside every plane through the origin rests on three of them or more, given the planes' normals outwards;
    // null where that can't be told
    private static List<BallRest>? Rests(Vector3D[] normal, double r)
    {
        int n = normal.Length;
        List<BallRest> rests = [];
        for (int a = 0; a < n; a++)
        {
            for (int b = a + 1; b < n; b++)
            {
                for (int c = b + 1; c < n; c++)
                {
                    Vector3D bc = normal[b].Cross(normal[c]), ca = normal[c].Cross(normal[a]), ab = normal[a].Cross(normal[b]);
                    double volume = normal[a].Dot(bc);
                    if (Math.Abs(volume) < 1e-9)
                    {
                        continue;
                    }
                    Vector3D centre = (-r / volume) * (bc + ca + ab);
                    if (normal.Any(m => m.Dot(centre) + r > BallCornerPoint) || rests.Exists(o => (o.Centre - centre).Magnitude <= BallCornerPoint))
                    {
                        continue;
                    }
                    rests.Add(new BallRest(centre, [.. Enumerable.Range(0, n).Where(i => Math.Abs(normal[i].Dot(centre) + r) <= BallCornerPoint)]));
                }
            }
        }
        // The nearest rests' distance, so that none is a hair from another, which could be told as one or two
        for (int i = 0; i < rests.Count; i++)
        {
            for (int j = i + 1; j < rests.Count; j++)
            {
                if ((rests[i].Centre - rests[j].Centre).Magnitude < 10 * BallCornerPoint)
                {
                    return null;
                }
            }
        }
        return rests.Count == 0 ? null : rests;
    }

    // The short edges between the rests, which must make a tree; null where they don't
    private static List<BallRoll>? Rolls(List<BallRest> rests, Vector3D[] normal, double r)
    {
        List<BallRoll> rolls = [];
        for (int i = 0; i < rests.Count; i++)
        {
            for (int j = i + 1; j < rests.Count; j++)
            {
                List<int> both = [.. rests[i].Faces.Intersect(rests[j].Faces)];
                if (both.Count > 2 || (both.Count == 2 && r * (normal[both[0]] - normal[both[1]]).Magnitude < 10 * BallCornerPoint))
                {
                    return null;
                }
                if (both.Count == 2)
                {
                    rolls.Add(new BallRoll(i, j, both[0], both[1]));
                }
            }
        }
        List<int> reached = [0];
        for (int i = 0; i < reached.Count; i++)
        {
            foreach (BallRoll roll in rolls)
            {
                int other = roll.From == reached[i] ? roll.To : roll.To == reached[i] ? roll.From : -1;
                if (other >= 0 && !reached.Contains(other))
                {
                    reached.Add(other);
                }
            }
        }
        return rolls.Count == rests.Count - 1 && reached.Count == rests.Count ? rolls : null;
    }
}
