// Derived from build123d (Apache-2.0), changed: see NOTICE.md in this folder.
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Examples.Build123d;

using Kerf.Modeling;

/// <summary>
/// The Too Tall Toby tutorials in build123d's documentation (docs/tttt.rst and docs/assets/ttt/*.py in build123d 0.13.0),
/// ported from builder mode to Kerf's algebra mode. Each tutorial gives a target mass at a stated density; each test
/// checks Kerf's volume against a volume worked out independently from the drawing's dimensions (the
/// <c>Independent</c> class beside this one), not against the tutorial's rounded mass or OCCT's figure.
/// </summary>
public class TooTallTobyTests(ITestOutputHelper output)
{
    // The tutorials' densities, in grams per cubic millimetre
    internal const double Steel = 7800 / 1e6, Aluminium = 2700 / 1e6, Abs = 1020 / 1e6;

    /// <summary>Party Pack 01-01, the bearing bracket: 797.15 g of steel.</summary>
    internal static Part BearingBracket()
    {
        Sketch plan = new Rectangle(115, 50) - Placement.Translation(5.0 / 2, 0) * new SlotOverall(90, 12);
        Part p = Extrude(plan, 15).Value;

        // The upright tab, drawn on the XZ plane 25 in front of the origin and extruded back 12 (towards +Y)
        Sketch tabPlan = Frame3D.XZ.Offset(50.0 / 2) * (Placement.Translation(-115.0 / 2 + 26, 15) * new SlotOverall(42 + 2 * 26 + 12, 2 * 26, rotation: Angle.FromDegrees(90)));
        Part tab = Extrude(tabPlan, -12).Value;
        p = Split(p + tab, Frame3D.XY).Value;
        // build123d's edges along Y, grouped by X, second group from the far end: the tab's foot at x = -5.5
        var foot = p.Edges().ParallelTo(Axis3D.YAxis).GroupBy(Axis3D.XAxis);
        p = Fillet(p, foot[foot.Count - 2], 9).Value;

        // The counterbored hole at the centre of the tab's upper arc, from its front face (y = -25) back through it. The
        // location is placed by hand: build123d takes it from the tab's face and offsets it in that face's own frame,
        // whose x direction OCCT leaves to how the face was made (as with PPP 01-07's rib); this is where the drawing
        // and the script's mass put it
        var front = Placement.FromFrame(Frame3D.At(new Point3D(-115.0 / 2 + 26, -25, 42), zDirection: new Vector3D(0, -1, 0)));
        p = CutCounterBoreHole(p, [front], 24.0 / 2, 34.0 / 2, 4).Value;
        p += Mirror(p, Frame3D.XZ);

        p &= Extrude(new RectangleRounded(115, 50, 6), 80).Value;

        // The dovetail channel along the underside: 18 wide at the bottom, opening out at 60 degrees to 8 high
        var l1 = new Line(new Point3D(0, 0, 0), new Point3D(18.0 / 2, 0, 0));
        var l2 = new PolarLine(l1.PositionAt(1), 8, Angle.FromDegrees(60), lengthMode: LengthMode.Vertical);
        var l3 = new Line(l2.PositionAt(1), new Point3D(0, 8, 0));
        Curve half = new Curve().Add([l1, l2, l3]).Value;
        Curve outline = half + Mirror(half, Frame3D.YZ);
        Sketch channel = Frame3D.YZ * FillOutline(outline).Value;
        p -= Extrude(channel, 115.0 / 2, new ModelExtrudeOptions { BothDirections = true }).Value;
        return p;
    }

    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    /// <summary>Party Pack 01-02, the post cap: 43.09 g of ABS.</summary>
    internal static Part PostCap()
    {
        Sketch outline = new Rectangle(49, 48 - 8, align: new Alignment(Align.Center, Align.Minimum))
                         + new Rectangle(9, 48, align: new Alignment(Align.Center, Align.Minimum))
                         + Placement.Translation(9.0 / 2, 40) * new Ellipse(20, 8);
        Sketch half = Frame3D.XZ * Split(outline, Frame3D.YZ).Value;
        Part p = Revolve(half, Axis3D.ZAxis).Value;

        // The handle: an elliptical section swept round a half circle on the XZ plane
        Sketch section = Frame3D.YZ.Offset(-15) * (Placement.Translation(0, 40.0 / 2 - 17) * new Ellipse(10.0 / 2, 4.0 / 2));
        Curve path = Frame3D.XZ * new CenterArc(P(-15, 40.0 / 2), 17, Angle.FromDegrees(90), Angle.FromDegrees(180));
        p += Sweep(section, path).Value.Shape;
        p = Fillet(p, p.Edges().WhereNot(GeometryKind.Circle).GroupBy(Axis3D.XAxis)[0], 1).Value;

        // The cavity: a construction line at 94 degrees gives the top of its side
        var construction = new PolarLine(P(42.0 / 2, 0), 37, Angle.FromDegrees(94), lengthMode: LengthMode.Vertical);
        Point3D end = construction.PositionAt(1);
        Sketch cavity = new Polygon([P(0, 0), P(42.0 / 2, 0), P(end.X, end.Y), P(0, end.Y)], align: Align.None);
        cavity = (Sketch)Fillet(cavity, cavity.Vertices().GroupBy(Axis3D.XAxis)[1], 3).Value;
        p -= Revolve(Frame3D.XZ * cavity, Axis3D.ZAxis).Value;
        return p;
    }

    /// <summary>Party Pack 01-03, the C clamp base: 96.13 g of aluminium.</summary>
    internal static Part CClampBase()
    {
        Sketch plan = new RectangleRounded(34 * 2, 95, 18)
                      - Placement.Translation(0, -2) * new RectangleRounded((34 - 16) * 2, 95 - 18 - 14, 7)
                      - Placement.Translation(-34.0 / 2, 0) * new Rectangle(34, 95);
        Part p = Extrude(plan, 16).Value;
        p += Extrude(Frame3D.XZ.Offset(-95.0 / 2) * (Placement.Translation(0, 16.0 / 2) * new Circle(16.0 / 2)), 18).Value;
        p += Extrude(Frame3D.XZ.Offset(95.0 / 2 - 14) * (Placement.Translation(0, 16.0 / 2) * new Circle(16.0 / 2)), 23).Value;
        // The countersunk hole starts on the end of the longer boss, 9 beyond the plate, and goes right through
        var start = Placement.FromFrame(Frame3D.At(P(0, -(95.0 / 2 + 9), 16.0 / 2), zDirection: new Vector3D(0, -1, 0)));
        return CutCounterSinkHole(p, [start], 5.5 / 2, 11.2 / 2, Angle.FromDegrees(90)).Value;
    }

    /// <summary>Party Pack 01-04, the angle bracket: 310 g of steel.</summary>
    internal static Part AngleBracket()
    {
        const double d1 = 38, d2 = 26, d3 = 16, h1 = 20, h2 = 8, h3 = 7, h4 = 23, w1 = 80, w2 = 10, w3 = 5, f1 = 4, f2 = 10, f3 = 5;
        const double sloth1 = 18, sloth2 = 12, slotw1 = 17, slotw2 = 14;
        Part p = Extrude(new Circle(d1 / 2), h1).Value;
        p += Extrude(Placement.Translation(0, 0, h1) * new Circle(d2 / 2), h2).Value;
        p += Extrude(Frame3D.YZ * new Rectangle(d1 + 15, h3, align: new Alignment(Align.Center, Align.Minimum)), w1 - d1 / 2).Value;
        // build123d's workaround: the fillet round the column's foot is made on the wide arm, whose sides are then cut back
        var foot = p.Edges().GroupBy(Axis3D.ZAxis)[2].Where(GeometryKind.Circle);
        p = Fillet(p, foot, f1).Value;
        Sketch sides = new Rectangle(d1 + 15, 15, align: new Alignment(Align.Center, Align.Minimum))
                       - new Rectangle(d1, 15, align: new Alignment(Align.Center, Align.Minimum));
        p -= Extrude(Frame3D.YZ * sides, w1 - d1 / 2).Value;
        p -= Extrude(new Circle(d3 / 2), h1 + h2).Value;
        p += Extrude(Placement.Translation(w1 - d1 / 2 - w2 / 2, 0) * new Rectangle(w2, d1), -h4).Value;
        p = Fillet(p, [p.Edges().GroupBy(Axis3D.XAxis)[^1].OrderBy(Axis3D.ZAxis)[^1]], f2).Value;
        var groups = p.Edges().GroupBy(Axis3D.XAxis);
        p = Fillet(p, [groups[groups.Count - 4].OrderBy(Axis3D.ZAxis)[^2]], f3).Value;
        Frame3D end = Frame3D.YZ.Offset(w1 - d1 / 2);
        p -= Extrude(end * (Placement.Translation(0, -h4) * new SlotOverall(slotw1 * 2, sloth1, Angle.FromDegrees(90))), -w3).Value;
        p -= Extrude(end * (Placement.Translation(0, -h4) * new SlotOverall(slotw2 * 2, sloth2, Angle.FromDegrees(90))), -w2).Value;
        return p;
    }

    /// <summary>Party Pack 01-05, the paste sleeve: 57.08 g of ABS.</summary>
    internal static Part PasteSleeve()
    {
        Sketch bottomOuter = Offset(new SlotOverall(45, 38), 3).Value;
        Sketch topOuter = Placement.Translation(0, 0, 133 - 30) * Offset(new SlotOverall(60, 4), 3).Value;
        // Edge for edge, as build123d's loft joins them: a slot has no corners, so the loft's own pairing would join the
        // two slots by arc length, and its sections between would not be slots (decision 3310)
        var drawn = new ModelLoftOptions { CornerPairing = CornerPairing.DrawingOrder };
        Part p = Loft([bottomOuter, topOuter], drawn).Value.Part;
        p -= Loft([new SlotOverall(45, 38), Placement.Translation(0, 0, 133 - 30) * new SlotOverall(60, 4)], drawn).Value.Part;
        p += Extrude(p.Faces().OrderBy(Axis3D.ZAxis)[0], 30).Value;
        return p;
    }

    /// <summary>Party Pack 01-06, the bearing jig: 328.02 g of steel.</summary>
    internal static Part BearingJig()
    {
        const double r1 = 30.0 / 2, r2 = 13.0 / 2, r3 = 12.0 / 2, r5 = 6, x1 = 44;
        const double y1 = 36, y2 = 36 - 22.0 / 2, y3 = 22.0 / 2, y4 = 42, yTot = 69;
        Sketch body = BearingJigFillet(BearingJigOutline());
        body -= new PlacementList(P(x1 / 2, yTot - 10), P(-x1 / 2, yTot - 10)) * new Circle(r2);
        body -= Placement.Translation(0, r1) * new Circle(r3);
        body -= Placement.Translation(0, r1) * new Rectangle(4, 3 + 6, align: new Alignment(Align.Center, Align.Minimum));

        Part p = new Box(200, 200, 22);
        p += new Cylinder(r1, y2, align: new Alignment(Align.Center, Align.Center, Align.Maximum));
        p = Fillet(p, p.Edges(Select.New).Value, r5).Value;
        p &= Extrude(Placement.At(new Point3D(0, -r1, y3)) * body, -y1).Value;
        p -= Placement.Translation(0, yTot - r1 - y4, 0) * new Box(yTot, yTot, 10, align: new Alignment(Align.Center, Align.Minimum, Align.Center));
        return p;
    }

    /// <summary>The bearing jig's outline: a 44 wide top with R10 ends, 45-degree sides, straight sides, an R15 bottom.</summary>
    internal static Sketch BearingJigOutline()
    {
        const double r1 = 30.0 / 2, r4 = 10, x1 = 44, yTot = 69;
        var c1 = new Line(P(r1, 0), P(r1, yTot));
        var m1 = new Line(P(0, yTot), P(x1 / 2, yTot));
        var m2 = new TangentRadiusArc(m1.PositionAt(1), m1.TangentAt(1), r4, Angle.FromDegrees(-90 - 45));
        var m3 = new IntersectingLine(m2.PositionAt(1), m2.TangentAt(1), c1);
        var m4 = new Line(m3.PositionAt(1), P(r1, r1));
        var m5 = new TangentRadiusArc(m4.PositionAt(1), m4.TangentAt(1), r1, Angle.FromDegrees(-90));
        Curve half = new Curve().Add([m1, m2, m3, m4, m5]).Value;
        return FillOutline(half + Mirror(half, Frame3D.YZ)).Value;
    }

    // The drawing's R12 is in the 135-degree corners where the 45-degree sides meet the straight ones. build123d's
    // script asks for the outline's second group of vertices up Y: in build123d that is the pair at y = 15, where the
    // straight side runs smoothly into the boss's arc, which its 2D fillet leaves as it is, so its part has no R12
    // (0.58 g lighter than the drawing). Kerf's FillOutline joins the mirrored halves of the boss's arc into one edge,
    // where build123d keeps a vertex at the bottom between them, so the groups up Y start one later and the same call
    // finds the 135-degree corners and makes the drawing's R12; the test checks
    // which vertices it found.
    internal static ShapeList<Vertex> BearingJigCorners(Sketch body) => body.Vertices().GroupBy(Axis3D.YAxis)[1];

    internal static Sketch BearingJigFillet(Sketch body) => (Sketch)Fillet(body, BearingJigCorners(body), 12).Value;

    /// <summary>Party Pack 01-07, the flanged hub: 372.99 g of aluminium.</summary>
    internal static Part FlangedHub(bool kerfsOwnXDir = false)
    {
        Part p = Extrude(new Circle(130.0 / 2), 8).Value;
        p += Extrude(Placement.Translation(0, 0, 8) * new Circle(84.0 / 2), 25 - 8).Value;
        p += Extrude(Placement.Translation(0, 0, 25) * new Circle(35.0 / 2), 52 - 25).Value;
        p -= Extrude(new Circle(73.0 / 2), 18).Value;
        Face ceiling = p.Faces().OrderBy(Axis3D.ZAxis)[5];
        p -= Extrude(Placement.Translation(0, 0, 52) * new Circle(20.0 / 2), -52).Value;
        var rims = p.Edges().Where(GeometryKind.Circle).OrderBy(Axis3D.ZAxis)[2..^2].OrderBy(ShapeKey.Radius)[1..];
        p = Fillet(p, rims, 3).Value;

        // A rib: its sloping top is a plane through the cavity's ceiling turned 45 degrees, and it is extruded down from
        // it, widening at 10 degrees a side, then cut off at the hub's top and 1 inside the boss
        // build123d takes the plane's x direction from the face's surface, which OCCT leaves to how the face was made; the
        // drawing's rib, and the script's passing its mass check, need it along -X, so the port gives it
        Frame3D pln = kerfsOwnXDir ? Frame3D.Of(ceiling) : Frame3D.Of(ceiling, new Vector3D(-1, 0, 0));
        pln = pln.WithOrigin(pln.Origin + new Vector3D(20.0 / 2, 0, 0)).Rotated(Angle.FromDegrees(0), Angle.FromDegrees(45), Angle.FromDegrees(0)).Offset(-25 + 3 + 0.10);
        Part rib = Extrude(pln * new Rectangle((73 - 35) / 2.0 * 1.414 + 5, 3), 15, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-20.0 / 2) }).Value;
        rib = Split(rib, Frame3D.XY.Offset(25)).Value;
        rib = Split(rib, Frame3D.YZ.Offset(35.0 / 2 - 1)).Value;
        p += new PolarPlacements(0, 3) * rib;

        var holes = new PolarPlacements(107.95 / 2, 6).Select(l => Placement.Translation(0, 0, 8) * l).ToList();
        return CutCounterBoreHole(p, holes, 6.0 / 2, 13.0 / 2, 4).Value;
    }

    /// <summary>Party Pack 01-08, the tie plate: 3387.06 g of steel.</summary>
    internal static Part TiePlate()
    {
        Sketch s1 = new Rectangle(188.0 / 2 - 33, 162, align: new Alignment(Align.Minimum, Align.Center))
                    + Placement.Translation(188.0 / 2 - 33, 0) * new SlotOverall(190, 33 * 2, rotation: Angle.FromDegrees(90));
        s1 += Mirror(s1, Frame3D.YZ);
        s1 -= new GridPlacements(188 - 2 * 33, 190 - 2 * 33, 2, 2) * new Circle(29.0 / 2);
        s1 -= new Circle(84.0 / 2);
        Part p = Extrude(s1, 16).Value;

        // A lug below the plate: its side profile, 20 wide, then narrowed to 8 for its first 40
        var l1 = new Polyline([P(222.0 / 2 + 14 - 40 - 40, 0), P(222.0 / 2 + 14 - 40, -35 + 16), P(222.0 / 2 + 14, -35 + 16),
                               P(222.0 / 2 + 14, -35 + 16 + 30), P(222.0 / 2 + 14 - 40 - 40, -35 + 16 + 30)], close: true);
        Sketch side = FillOutline(l1).Value - Placement.Translation(222.0 / 2, -35 + 16 + 14) * new Circle(11.0 / 2);
        Part lug = Extrude(Frame3D.XZ * side, 20.0 / 2, new ModelExtrudeOptions { BothDirections = true }).Value;
        Point3D start = l1.PositionAt(0);
        Sketch plan = Placement.Translation(start.X, start.Y) * (new Rectangle(40 + 40, 8, align: new Alignment(Align.Minimum, Align.Center))
                                                   + Placement.Translation(40, 0) * new Rectangle(40, 20, align: new Alignment(Align.Minimum, Align.Center)));
        lug &= Extrude(plan, 30, new ModelExtrudeOptions { BothDirections = true }).Value;
        lug += Mirror(lug, Frame3D.YZ);
        return p + lug;
    }

    /// <summary>Party Pack 01-09, the corner tie: 307.23 g of aluminium.</summary>
    internal static Part CornerTie()
    {
        Sketch one = new Rectangle(69, 75, align: new Alignment(Align.Maximum, Align.Center));
        one = (Sketch)Fillet(one, one.Vertices().GroupBy(Axis3D.XAxis)[0], 17).Value;
        Part p = Extrude(one, 13).Value;
        var centers = p.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis)[^1].Select(e => Placement.At(e.ArcCenter!.Value)).ToList();
        p = CutCounterBoreHole(p, centers, 8.0 / 2, 15.0 / 2, 4).Value;

        // The upright: a boss of R15 at 45 high, joined to the base by lines tangent to it at 37.5 degrees from its top
        Sketch boss = Placement.Translation(0, 45) * new Circle(15);
        Edge rim = boss.Edges()[0];
        var c = new Line(P(75.0 / 2, 0), P(75.0 / 2, 60));
        double u = rim.ParametersWithTangentAngle(Angle.FromDegrees(75.0 / 2 + 90))[0];
        var l1 = new IntersectingLine(rim.PositionAt(u), -rim.TangentAt(u), c);
        var toCentre = new Line(l1.PositionAt(0), P(0, 45));
        var foot = new Polyline(P(0, 0), c.PositionAt(0), l1.PositionAt(1));
        Curve half = new Curve().Add([l1, toCentre, foot]).Value;
        Sketch two = boss + FillOutline(half + Mirror(half, Frame3D.YZ)).Value - Placement.Translation(0, 45) * new Circle(12.0 / 2);
        p += Extrude(Frame3D.YZ * two, -13).Value;

        // The 45-degree flange, cut where it meets the upright, then joined to it up to the upright's face
        var flangePlane = Frame3D.At(P(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(1, 0, 1));
        Sketch strip = new Rectangle(45 * 2 / Math.Sqrt(2) - 37.5, 75, align: new Alignment(Align.Minimum, Align.Center));
        Point3D end = strip.Edges().OrderBy(Axis3D.XAxis)[^1].Center();
        Sketch three = strip + Placement.At(end) * new Circle(37.5) - Placement.At(end) * new Circle(33.0 / 2);
        three = Split(three, Frame3D.YZ).Value;
        p += Extrude(flangePlane * three, 6).Value;
        Face f = p.Faces().ParallelTo(Axis3D.Through(P(0, 0, 0), new Vector3D(-1, 0, 1)))[0];
        p += Extrude(f, Until.Next, p).Value;
        return Fillet(p, [p.Edges().ParallelTo(Axis3D.YAxis).OrderBy(Axis3D.ZAxis)[2]], 16).Value;
    }

    /// <summary>Party Pack 01-10, the light cap: 211.30 g of ABS.</summary>
    internal static Part LightCap()
    {
        // The smaller section's sides are tangent from the base's ends (42 out) to the R40 arc centred 6 up
        double op = Math.Sqrt(42.0 * 42 + 6 * 6), tp = Math.Sqrt(op * op - 40 * 40);
        double angle = (Math.Asin(40 / op) + Math.Asin(6 / op)) * 180 / Math.PI;
        var l1 = new PolarLine(P(-84.0 / 2, 0), tp, Angle.FromDegrees(angle));
        var l2 = new TangentArc(l1.PositionAt(1), P(0, 46), l1.TangentAt(1));
        Curve outer = new Curve().Add([l1, l2]).Value;
        Curve l3 = Offset(outer, -8, new ModelOffsetOptions { Side = Side.Right, Closed = false }).Value;
        var l4 = new Line(l1.PositionAt(0), l3.PositionAt(1));
        var l5 = new Line(l3.PositionAt(0), l2.PositionAt(1));
        Sketch wall = FillOutline(new Curve().Add([l1, l2, l3, l4, l5]).Value).Value;
        var l6 = new Line(l2.PositionAt(1), P(0, 46 - 16));
        var l7 = new IntersectingLine(l6.PositionAt(1), new Vector3D(-1, 0, 0), l3);
        var l8 = new TangentArc(l7.PositionAt(1), l2.PositionAt(1), new Vector3D(-1, 0, 0), tangentFromFirst: false);
        Sketch crown = FillOutline(new Curve().Add([l6, l7, l8]).Value).Value;
        Sketch sk = Frame3D.XZ * (wall + crown);
        Part outerPart = Revolve(sk, Axis3D.ZAxis).Value;

        sk &= Frame3D.XZ * new Rectangle(1000, 1000, align: new Alignment(Align.Center, Align.Minimum));
        Part positiveZ = new Box(100, 100, 100, align: new Alignment(Align.Center, Align.Minimum, Align.Minimum));
        Part p = outerPart & positiveZ;
        Sketch crossSection = sk + Mirror(sk, Frame3D.YZ);
        p += Extrude(crossSection, 50).Value;
        p += Mirror(p, Frame3D.XZ.Offset(50));
        p += Fillet(p, p.Edges().Where(GeometryKind.Line).ParallelTo(Axis3D.YAxis).GroupBy(Axis3D.ZAxis)[^1], 8).Value;
        return p;
    }

    /// <summary>Challenge 23-T-24, the curved support: 1294 g of steel.</summary>
    internal static Part CurvedSupport()
    {
        // build123d solves for the arcs' centers with sympy and takes its second solution; the equations solve by hand.
        // The R30 arc's centre is 30 from the 8-degree line's end, square to it, and the R66 arc touches it and the
        // line y = 32, with its centre to the right (the second solution)
        double sin8 = Math.Sin(8 * Math.PI / 180), cos8 = Math.Cos(8 * Math.PI / 180), tan8 = Math.Tan(8 * Math.PI / 180);
        double x30 = 77 - 55.0 / 2, y66 = 66 + 32;
        double xl8 = x30 + 30 * sin8, yl8 = 50 + tan8 * (55.0 / 2 - xl8), y30 = yl8 - 30 * cos8;
        double x66 = x30 + Math.Sqrt(96.0 * 96 - (y66 - y30) * (y66 - y30));
        Point3D c30 = P(x30, y30), c66 = P(x66, y66), l8 = P(xl8, yl8);
        Point3D i30_66 = new Line(c30, c66).PositionAt(30.0 / (30 + 66));
        Point3D lh = P(c66.X, 32);
        var l1 = new Line(P(55.0 / 2, 50), l8);
        var l2 = new RadiusArc(l1.PositionAt(1), i30_66, 30);
        var l3 = new RadiusArc(l2.PositionAt(1), lh, -66);
        var l4 = new Polyline(l3.PositionAt(1), P(125, 32), P(125, 0), P(0, 0), P(0, l1.PositionAt(0).Y), l1.PositionAt(0));
        Curve profile = new Curve().Add([l1, l2, l3, l4]).Value;

        Sketch post = new Circle(55.0 / 2), foot = Placement.Translation(0, 125) * new Circle(30.0 / 2);
        Sketch hull = ConvexHull((post + foot).Edges()).Value;
        Part p = Extrude(post + foot, 32).Value;
        p += Extrude(post, 60).Value;
        p += Extrude(hull, 11).Value;
        p += Extrude(Frame3D.YZ * FillOutline(profile).Value, 11.0 / 2, new ModelExtrudeOptions { BothDirections = true }).Value;
        p -= new Hole(35.0 / 2, 200);
        p -= Placement.Translation(0, 125) * new Hole(20.0 / 2, 200);
        return p;
    }

    /// <summary>Challenge 24-SPO-06, the buffer stand: 3.923 lb of steel, drawn in inches.</summary>
    internal static Part BufferStand()
    {
        var arc = new ThreePointArc(P(5.0 / 2, -1.25), P(5.5 / 2, 0), P(5.0 / 2, 1.25));
        var lines = new Polyline(arc.PositionAt(0), P(0, -1.25), P(0, 1.25), arc.PositionAt(1));
        Part p = Extrude(FillOutline(new Curve().Add([arc, lines]).Value).Value, 4).Value;

        Sketch yz = new Trapezoid(2.5, 4, Angle.FromDegrees(90 - 6), align: new Alignment(Align.Center, Align.Minimum));
        yz = FullRound(yz.Edges().OrderBy(ShapeKey.Length)[0], yz).Value;
        Edge round = yz.Edges().Where(GeometryKind.Circle)[0];
        Point3D arcCentre = round.ArcCenter!.Value;
        double arcRadius = round.Radius!.Value;
        p &= Extrude(Frame3D.YZ * yz, 10).Value;

        // The inside, removed: build123d cuts it rather than extending the top arc, to keep clear of OCCT's problems
        double y = p.Edges().ParallelTo(Axis3D.XAxis).OrderBy(Axis3D.ZAxis)[^1].Center().Z;
        Sketch upper = new Trapezoid(2.5, y, Angle.FromDegrees(90 - 6), align: new Alignment(Align.Center, Align.Minimum)) - Placement.At(arcCentre) * new Circle(arcRadius);
        Part inside = Extrude(Frame3D.YZ.Offset(4.25 / 2) * upper, -(4.25 - 3.5) / 2).Value;
        inside += Extrude(Frame3D.YZ.Offset(3.5 / 2) * new Trapezoid(2.5, 4, Angle.FromDegrees(90 - 6), align: new Alignment(Align.Center, Align.Minimum)), -3.5 / 2).Value;
        inside &= Extrude(Frame3D.XZ.Offset(-2) * (Placement.Translation(0, 4) * new RectangleRounded(4.25, 7.5, 0.5)), 4).Value;
        p -= inside;
        Face seat = p.Faces(Select.Last).Value.Where(GeometryKind.Plane).OrderBy(Axis3D.ZAxis)[^1];
        p = CutCounterBoreHole(p, [Placement.FromFrame(Frame3D.Of(seat))], 0.625 / 2, 1.25 / 2, 0.5).Value;

        Sketch rib = Placement.Translation(0, 0.25) * new Trapezoid(0.5, 1, Angle.FromDegrees(90 - 8), align: new Alignment(Align.Center, Align.Minimum));
        rib = FullRound(rib.Edges().OrderBy(ShapeKey.Length)[0], rib).Value;
        p += Extrude(Frame3D.YZ * rib, 4.25 / 2).Value;
        p += Mirror(p, Frame3D.YZ);
        return Scale(p, 25.4);
    }

    // A tutorial's mass is given to the gram, as the drawing's answer, within ±1 g. Kerf's volume is checked against the
    // independent figure to 1e-9 of it, but where noted, and its mass against the tutorial's answer within the
    // tutorial's own tolerance.
    private void Check(string name, Part p, double independent, double density, double target, int faces, int edges,
        (double, double, double) min, (double, double, double) max, double relative = 1e-9, double tolerance = 1)
    {
        ModelCheck.Solid(output, name, p, solids: 1, volume: independent, relative: relative, faces: faces, edges: edges, min: min, max: max);
        double mass = p.Volume * density;
        output.WriteLine($"{name}: mass {mass:F3} against the tutorial's {target} (independent {independent * density:F3})");
        Assert.InRange(mass, target - tolerance, target + tolerance);
    }

    [Fact]
    public void PartyPack0101BearingBracket() =>
        Check("ppp0101", BearingBracket(), Independent.BearingBracket(), Steel, 797.15, 32, 84, (-57.5, -25, 0), (57.5, 25, 68));

    // The two R1 blends where the handle meets the body have no closed form; everything else does. A blend in a corner
    // adds material, at most 0.8 mm² of section (where the handle meets the wall at 56 degrees) along a junction about 25
    // round, so the two add between 0 and 40 mm³.
    [Fact]
    public void PartyPack0102PostCap()
    {
        Part p = PostCap();
        double rest = Independent.PostCapWithoutBlends();
        ModelCheck.Solid(output, "ppp0102", p, solids: 1, faces: 10, edges: 17, min: (-34, -24.5, 0), max: (24.5, 24.5, 48));
        output.WriteLine($"ppp0102: the blends add {p.Volume - rest:F3}; mass {p.Volume * Abs:F3} against 43.09");
        Assert.InRange(p.Volume - rest, 0, 40);
        Assert.InRange(p.Volume * Abs, 43.09 - 1, 43.09 + 1);
    }

    [Fact]
    public void PartyPack0103CClampBase() =>
        Check("ppp0103", CClampBase(), Independent.CClampBase(), Aluminium, 96.13, 18, 47, (-8, -56.5, 0), (34, 47.5, 16));

    [Fact]
    public void PartyPack0104AngleBracket() =>
        Check("ppp0104", AngleBracket(), Independent.AngleBracket(), Steel, 310, 23, 62, (-19, -19, -23), (61, 19, 28));

    // The tutorial's answer is 57.08 g; the script's part, and Kerf's, are 56.73 g, inside its ±1 g. Kerf's loft, joining
    // the slots as drawn (decision 3310), makes 20 faces and 46 edges where ThruSections made 18 and 40
    [Fact]
    public void PartyPack0105PasteSleeve() =>
        Check("ppp0105", PasteSleeve(), Independent.PasteSleeve(), Abs, 57.08, 20, 46, (-33, -22, -30), (33, 22, 103));

    [Fact]
    public void PartyPack0106BearingJig()
    {
        Sketch outline = BearingJigOutline();
        // The fillet's vertices are the 135-degree corners, as the drawing's R12 needs (see BearingJigCorners)
        Assert.All(BearingJigCorners(outline), v => Assert.Equal(59 - 10 / Math.Sqrt(2) - (22 + 10 / Math.Sqrt(2) - 15), v.Y, 9));
        // and the vertices where the straight sides run smoothly into the R10 arcs are left as they are, as smooth joints are
        // whichever way their edges run (kernel decision 3654: it was refused here, both edges running backwards)
        var joints = outline.Vertices().Where(v => Math.Abs(v.Y - (59 - 10 / Math.Sqrt(2))) < 1e-6).ToList();
        Assert.Equal(2, joints.Count);
        var smooth = (Sketch)Fillet(outline, joints, 12).Value;
        Assert.Equal(outline.Area, smooth.Area, 9);
        Assert.Equal(outline.Edges().Count, smooth.Edges().Count);
        Check("ppp0106", BearingJig(), Independent.BearingJig(r12: true), Steel, 328.02, 32, 89, (-32, -15, -25), (32, 54, 11));
        output.WriteLine($"ppp0106: build123d's script, without the R12, would be {Independent.BearingJig(r12: false) * Steel:F3} g");
    }

    [Fact]
    public void PartyPack0107FlangedHub()
    {
        Check("ppp0107", FlangedHub(), Independent.FlangedHub(), Aluminium, 372.99, 44, 95, (-65, -65, 0), (65, 65, 52));
        // With the plane's x direction left to Kerf, it is +X, and the ribs are cut almost away (OCCT's is -X)
        Part own = FlangedHub(kerfsOwnXDir: true);
        output.WriteLine($"ppp0107 with Kerf's own x direction: {own.Volume:R}, {own.Volume * Aluminium:F3} g");
    }

    [Fact]
    public void PartyPack0108TiePlate() =>
        Check("ppp0108", TiePlate(), Independent.TiePlate(), Steel, 3387.06, 37, 101, (-125, -95, -19), (125, 95, 16));

    [Fact]
    public void PartyPack0109CornerTie() =>
        Check("ppp0109", CornerTie(), Independent.CornerTie(), Aluminium, 307.23, 24, 60, (-69, -37.5, -45), (45 + 6 / Math.Sqrt(2), 37.5, 60));

    // The independent figure is exact to about 1e-15; Kerf's is 1.2e-9 of it (2.5e-4 mm³) small. The difference is in
    // the R8 round where the domes' flat inside top meets their R32 sphere: Kerf makes that round a B-spline (two faces
    // of 445 mm²), not the torus a ball rolling between a plane and a coaxial sphere sweeps, and the B-spline lies a
    // little inside it. Within the modelling tolerance, so the check allows 1e-8. On macOS two of its edges come out joined to
    // their neighbours, the volume the same to 5e-12
    [Fact]
    public void PartyPack0110LightCap() =>
        Check("ppp0110", LightCap(), Independent.LightCap(), Abs, 211.30, 21, OperatingSystem.IsMacOS() ? 42 : 44, (-42, -142, 0), (42, 42, 46), relative: 1e-8);

    [Fact]
    public void CurvedSupport23T24() =>
        Check("23-T-24", CurvedSupport(), Independent.CurvedSupport(), Steel, 1294, 18, 47, (-27.5, -27.5, 0), (27.5, 140, 60));

    // In inches, scaled to millimetres; the answer is in pounds. Its full rounds are the circles touching the trapezoids'
    // sides and tops (decision 2749), so the part is checked against the independent figure for them. Kerf's volume is
    // 1.0e-7 of it small, all of it where the end's R3.25 cylinder meets the profile's round, a cylinder across it: the
    // kernel makes that intersection a B-spline (a quartic in truth), which lies a little inside it; the same body with a
    // flat end in place of the cylinder is within 7e-11 of its figure. So the check allows 1.5e-7. With FullRound's arc
    // touching the sides, the part has 26 faces and 64 edges, where the Voronoi circle's arc gave 28 and 72
    [Fact]
    public void BufferStand24SPO06()
    {
        const double inch3 = 25.4 * 25.4 * 25.4, pound = 453.59237;
        Check("24-SPO-06", BufferStand(), Independent.BufferStand() * inch3, Steel / pound, 3.923, 26, 64,
              (-69.85, -31.75, 0), (69.85, 31.75, 101.6), relative: 1.5e-7, tolerance: 0.001);
    }

    // FullRound's circle touches the edges it rounds (decision 2749). It used to be found from a Voronoi diagram of
    // points sampled on the edges, as build123d finds it, and was near the touching circle, not on it: on the buffer
    // stand's trapezoid 8e-6 too large (9e-6 of it), on its rib 3e-6 (2.4e-5 of it), its arc meeting the sides at a slight
    // angle and the solid 3.2e-6 of its volume too large, with no warning
    [Theory]
    [InlineData(2.5, 0.0, 4.0, 84.0)]
    [InlineData(0.5, 0.25, 1.25, 82.0)]
    public void FullRound_touches_the_edges_it_rounds(double width, double bottom, double top, double angle)
    {
        Sketch trapezoid = Placement.Translation(0, bottom) * new Trapezoid(width, top - bottom, Angle.FromDegrees(angle), align: new Alignment(Align.Center, Align.Minimum));
        Sketch rounded = FullRound(trapezoid.Edges().OrderBy(ShapeKey.Length)[0], trapezoid).Value;
        Edge round = rounded.Edges().Where(GeometryKind.Circle)[0];
        var exact = Independent.FullRound(width, bottom, top, angle);
        output.WriteLine($"full round: Kerf's radius {round.Radius!.Value:R}, the touching circle's {exact.Radius:R}");
        Assert.Equal(exact.Radius, round.Radius!.Value, 1e-9);
        Assert.Equal(exact.Centre, round.ArcCenter!.Value.Y, 1e-9);
    }
}
