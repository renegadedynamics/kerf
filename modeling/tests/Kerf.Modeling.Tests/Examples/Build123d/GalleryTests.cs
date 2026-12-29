// Derived from build123d (Apache-2.0), changed: see NOTICE.md in this folder.
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Examples.Build123d;

using Kerf.Fillets;
using Kerf.Modeling;

/// <summary>
/// build123d's examples gallery (docs/examples_1.rst and examples/*.py in build123d 0.13.0), ported to Kerf's algebra
/// mode; the builder-mode ones are rewritten as the same sequence of operations. Where an example publishes a volume,
/// the test checks Kerf's against a figure worked out independently (<see cref="Independent"/>), not against the
/// example's own, which comes from OCCT.
/// </summary>
public class GalleryTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);
    private static Alignment Min2 => new(Align.Minimum, Align.Minimum);

    /// <summary>The toy truck (toy_truck.py): its body and its cab, two parts joined by a rigid joint.</summary>
    /// <remarks>
    /// Kerf's differs from build123d's in three places (kernel decisions 2974 and 3134; the owner, 7 December 2026, for the body; the
    /// cab's corners by the same rule, below). build123d rounds its plan's
    /// corners 1 and the body's top 1, but the body is extruded 10 at a taper of 4 degrees, so the top's corners are arcs of 0.3007
    /// beside cone walls, round which no ball of more than 0.3225 rolls: the fillet it asks for can't exist, and OCCT built a
    /// body that isn't it without a word (its corner faces a ball of 1.02 to 1.5, up to 0.56 off the wall; review 2 of lane U4).
    /// So the plan's corners are 2 here, the top's arcs 1.3007, whose limit is 1.3949, and the top is rounded 1 as build123d's
    /// is. And the ledge where the second extrusion stands out at 8 is chosen by its height, where build123d takes the sixth group
    /// of edges from the top, which counts the top fillet's edges and so changed with the corners.
    /// </remarks>
    internal static (Part Body, Part Cab) ToyTruck() => ToyTruck(2);

    internal static (Part Body, Part Cab) ToyTruck(double corner)
    {
        Sketch bodyPlan = new Rectangle(20, 35);
        bodyPlan = (Sketch)Fillet(bodyPlan, bodyPlan.Vertices(), corner).Value;
        Part body = Extrude(bodyPlan, 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(4) }).Value;
        body += Extrude(bodyPlan, 8, new ModelExtrudeOptions { Taper = Angle.FromDegrees(2) }).Value;

        Sketch fender = new Trapezoid(18, 6, Angle.FromDegrees(80), Angle.FromDegrees(88), align: Min2);
        fender = (Sketch)Fillet(fender, fender.Vertices().GroupBy(Axis3D.YAxis)[^1], 1.5).Value;
        body += Extrude(Frame3D.YZ * fender, 10.5, new ModelExtrudeOptions { BothDirections = true }).Value;

        Sketch well = new Trapezoid(12, 4, Angle.FromDegrees(70), Angle.FromDegrees(85), align: Min2);
        well = (Sketch)Fillet(well, well.Vertices().GroupBy(Axis3D.YAxis)[^1], 2).Value;
        body -= Extrude(Frame3D.YZ.ShiftOrigin(P(0, 3.5, 0)) * well, 10.5, new ModelExtrudeOptions { BothDirections = true }).Value;

        body = Fillet(body, body.Edges().GroupBy(Axis3D.ZAxis)[^1], 1).Value;
        var ledge = body.Edges().GroupBy(Axis3D.ZAxis).First(g => Math.Abs(g[0].Center().Z - 8) < 1e-6);
        body = Fillet(body, ledge, 0.1).Value;
        var byX = body.Edges().GroupBy(Axis3D.XAxis);
        var fenderEdges = new ShapeList<Edge>(byX[0].Concat(byX[^1])).GroupBy(Axis3D.ZAxis);
        body = Fillet(body, fenderEdges.Skip(1).SelectMany(g => g), 0.4).Value;

        // The grill, on the front face, with two headlights and four vents
        double front = body.Vertices().OrderBy(Axis3D.YAxis)[^1].Point.Y;
        Sketch grill = new Rectangle(16, 8.5, align: new Alignment(Align.Center, Align.Minimum));
        grill = (Sketch)Fillet(grill, grill.Vertices().GroupBy(Axis3D.YAxis)[^1], 1).Value;
        grill -= Placement.Translation(0, 6.5) * new GridPlacements(12, 0, 2, 1) * new Circle(1);
        grill -= Placement.Translation(0, 3) * new GridPlacements(0, 0.8, 1, 4) * new SlotOverall(10, 0.5);
        body += Extrude(Frame3D.XZ.Offset(-front - 0.5) * grill, 2).Value;
        Face grillFace = body.Faces().OrderBy(Axis3D.YAxis)[^1];
        body = Fillet(body, grillFace.OuterWire().Value.Edges(), 0.2).Value;

        // The bumper: an elliptical arc thickened to 2 and extruded 1 each way, every edge rounded
        Point3D frontCentre = body.Edges().GroupBy(Axis3D.ZAxis)[0].OrderBy(Axis3D.YAxis)[^1].PositionAt(0.5) - new Vector3D(0, 3, 0);
        Curve arc = new EllipticalCenterArc(frontCentre, 20, 4, startAngle: Angle.FromDegrees(60), sweepAngle: Angle.FromDegrees(60));
        Curve band = Offset(arc, 1).Value;
        Part bumper = Extrude(FillOutline(band).Value, 1, new ModelExtrudeOptions { BothDirections = true }).Value;
        bumper = Fillet(bumper, bumper.Edges(), 0.25).Value;
        body += bumper;

        // The cab, built at the origin, then placed where the body's joint is
        // The cab's plan corners 1.2 where build123d has 1 (kernel decision 3134, as for the body's above): extruded leaning 0.15
        // forward, its front wall overhangs the top by 8.53°, k = 1.161, so a ball of 1 doesn't fit a corner arc of 1
        Sketch cabPlan = Split(new RectangleRounded(16, 16, 1.2), Frame3D.YZ).Value;
        Part cab = Extrude(cabPlan, 7, new ModelExtrudeOptions { Direction = new Vector3D(0, 0.15, 1) }).Value;
        cab = Fillet(cab, cab.Edges().GroupBy(Axis3D.ZAxis)[^1].GroupBy(Axis3D.XAxis).Skip(1).SelectMany(g => g), 1).Value;
        cab -= Extrude(Frame3D.XZ.ShiftOrigin(P(0, 0, 3)) * new RectangleRounded(8, 4, 0.75), 10).Value;
        cab -= Extrude(Frame3D.XZ * new RectangleRounded(15.2, 11, 0.75), -10).Value;
        Sketch side = new Trapezoid(9, 5.5, Angle.FromDegrees(80), Angle.FromDegrees(100), align: new Alignment(Align.Center, Align.Minimum));
        side = (Sketch)Fillet(side, side.Vertices().GroupBy(Axis3D.YAxis)[^1], 0.5).Value;
        cab -= Extrude(Frame3D.YZ * (new Sketch() + Placement.Translation(3.5, 0) * new GridPlacements(10, 0, 2, 1) * side), 12, new ModelExtrudeOptions { BothDirections = true }).Value;
        cab += Mirror(cab, Frame3D.YZ);
        return (body, Placement.Translation(0, -7.5, 10) * cab);
    }

    /// <summary>The tea cup (tea_cup_algebra.py): a revolved spline bowl, shelled, with a base, every edge rounded, and a swept handle.</summary>
    internal static Part TeaCup()
    {
        const double wall = 3, round = wall * 0.49;
        var s = new Spline([new SplinePoint(P(30, 10)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0.5, 0))], Weight = 1.75 }, new SplinePoint(P(69, 105)) { Tangents = [new SplineTangent.Along(new Vector3D(0.7, 1, 0))], Weight = 1 }]);
        Point3D s0 = s.PositionAt(0), s1 = s.PositionAt(1);
        Curve outline = new Curve().Add([s, new Polyline(s0, s0 + new Vector3D(10, -10, 0), P(0, 0), P(0, s1.Y), s1)]).Value;
        Part cup = Revolve(Frame3D.XZ * FillOutline(outline).Value, Axis3D.ZAxis).Value;
        cup = Offset(cup, -wall, new ModelOffsetOptions { Openings = [.. cup.Faces().Where(GeometryKind.Plane)] }).Value;
        cup += Placement.Translation(0, 0, s0.Y) * new Cylinder(s0.X, wall);
        cup = Fillet(cup, cup.Edges(), round).Value;

        // Where the handle meets the bowl: the outermost crossings of lines out along X at 35 and 80
        Point3D low = cup.FindIntersectionPoints(Axis3D.Through(P(0, 0, 35), new Vector3D(1, 0, 0)))[^1].Point;
        Point3D high = cup.FindIntersectionPoints(Axis3D.Through(P(0, 0, 80), new Vector3D(1, 0, 0)))[^1].Point;
        // The weights are the lengths build123d gives these tangents: its own depend on how the model is turned (decision 3652)
        var path = new Spline([new SplinePoint(low - new Vector3D(wall / 2, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0, 1.25))], Weight = 1.1124956214262396 }, low + new Vector3D(35, 0, 30), low + new Vector3D(40, 0, 60), new SplinePoint(high - new Vector3D(wall / 2, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(-0.2, 0, -1))], Weight = 1.8533078669142808 }]);
        Sketch section = path.PlacementAt(0) * new RectangleRounded(wall, 8, round);
        return cup + Sweep(section, path).Value.Shape;
    }

    /// <summary>The vase (vase_algebra.py): a revolved profile of arcs and splines, shelled open at the top, its rims rounded.</summary>
    internal static Part Vase()
    {
        var l1 = new Line(P(0, 0), P(12, 0));
        var l2 = new RadiusArc(l1.PositionAt(1), P(15, 20), 50);
        // The weights are the lengths build123d gives these tangents: its own depend on how the model is turned (decision
        // 3652). At their natural lengths l5 bends to a radius of 0.70, too tight for the shell 1 thick, which is refused, as
        // build123d's lengths have it too with the profile turned by 10 to 45 degrees
        var l3 = new Spline([new SplinePoint(l2.PositionAt(1)) { Tangents = [new SplineTangent.Along(l2.TangentAt(1))], Weight = 1.2500866996630562 }, P(22, 40), new SplinePoint(P(20, 50)) { Tangents = [new SplineTangent.Along(new Vector3D(-0.75, 1, 0))], Weight = 0.9712001866495864 }]);
        var l4 = new RadiusArc(l3.PositionAt(1), l3.PositionAt(1) + new Vector3D(0, 5, 0), 5);
        var l5 = new Spline([new SplinePoint(l4.PositionAt(1)) { Tangents = [new SplineTangent.Along(l4.TangentAt(1))], Weight = 1.5529142706151209 }, l4.PositionAt(1) + new Vector3D(2.5, 2.5, 0), new SplinePoint(l4.PositionAt(1) + new Vector3D(0, 5, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(-1, 0, 0))], Weight = 2.1213203435596424 }]);
        Point3D top = l5.PositionAt(1);
        var closing = new Polyline(top, top + new Vector3D(0, 1, 0), P(0, top.Y + 1), l1.PositionAt(0));
        Curve outline = new Curve().Add([l1, l2, l3, l4, l5, closing]).Value;
        Part vase = Revolve(FillOutline(outline.Edges()).Value, Axis3D.YAxis).Value;
        vase = Offset(vase, -1, new ModelOffsetOptions { Openings = [vase.Faces().OrderBy(Axis3D.YAxis)[^1]] }).Value;
        vase = Fillet(vase, vase.Edges().Where(GeometryKind.Circle).Between(Axis3D.YAxis, 60, 62), 0.25).Value;
        return Fillet(vase, [vase.Edges().OrderBy(Axis3D.YAxis)[0]], 0.5).Value;
    }

    /// <summary>The key cap (key_cap.py, as key_cap_algebra.py writes it): a tapered, dished, rounded and hollowed Cherry MX cap with ribs and a socket.</summary>
    internal static Part KeyCap()
    {
        Part cap = Extrude(new Rectangle(18, 18), 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(15) }).Value;
        cap -= Placement.At(P(0, -3, 47), Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)) * new Sphere(40);
        cap = Fillet(cap, cap.Edges().Between(Axis3D.ZAxis, 0, 30, includeMinimum: false), 1).Value;
        cap -= Scale(cap, new Vector3D(0.925, 0.925, 0.85));
        Face section = Section(cap, Frame3D.XY.Offset(4)).Value.Faces()[0];
        Vector3D inside = section.InnerWires()[0].Bounds().Value.Size;
        Sketch ribs = new Rectangle(inside.X, 0.5) + new Rectangle(0.5, inside.Y) + new Circle(5.51 / 2);
        cap += Extrude(Placement.Translation(0, 0, 4) * ribs, Until.Next, cap).Value;
        Sketch socket = new Circle(5.5 / 2) - new Rectangle(4.1, 1.17) - new Rectangle(1.17, 4.1);
        return cap + Extrude(Frame3D.XY.Offset(4) * socket, -3.5).Value;
    }

    /// <summary>The heat exchanger (heat_exchanger_algebra.py): a hexagonal bundle of tubes through a tube plate, the joints rounded, mirrored.</summary>
    internal static (Part Exchanger, IReadOnlyList<Placement> Tubes, double Before, double After) HeatExchanger()
    {
        const double diameter = 100, length = 300, plateThickness = 5, tubeDiameter = 5, spacing = 2, wall = 0.5, extension = 3;
        const double bundle = diameter - 2 * tubeDiameter, round = spacing / 3;
        var tubes = new HexPlacements((tubeDiameter + spacing) / 2, (int)(diameter / tubeDiameter), (int)(diameter / tubeDiameter))
            .Where(l => l.Origin.ToVector().Magnitude < bundle / 2).ToList();
        Sketch ring = new Circle(tubeDiameter / 2) - new Circle(tubeDiameter / 2 - wall);
        Part hx = Extrude(new Sketch() + tubes * ring, length / 2).Value;
        var platePlane = Frame3D.At(P(0, 0, length / 2 - extension - plateThickness), zDirection: new Vector3D(0, 0, 1));
        Sketch plate = new Circle(diameter / 2) - tubes * new Circle(tubeDiameter / 2 - wall);
        hx += Extrude(platePlane * plate, plateThickness).Value;
        var edges = hx.Edges().Where(GeometryKind.Circle).GroupBy(ShapeKey.Radius)[1].GroupBy(Axis3D.ZAxis)[2];
        double before = hx.Volume;
        hx = Fillet(hx, edges, round).Value;
        double after = hx.Volume;
        return (hx + Mirror(hx, Frame3D.XY), tubes, before, after);
    }

    /// <summary>The Lego brick (lego_algebra.py): a 2 by 6 brick, its walls, ribs and hollow posts from one sketch.</summary>
    internal static Part Lego()
    {
        const int pips = 6;
        const double unit = 8, pipHeight = 1.8, pipDiameter = 4.8, length = unit * pips, width = 16, baseHeight = 9.6;
        const double postOuter = 6.5, postInner = 4.8, ridgeWidth = 0.6, ridgeDepth = 0.3, wall = 1.2;
        Sketch plan = new Rectangle(length, width);
        plan -= Offset(plan, -wall, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value;
        plan += new GridPlacements(0, unit, 1, 2) * new Rectangle(length, ridgeWidth);
        plan += new GridPlacements(unit, 0, pips, 1) * new Rectangle(ridgeWidth, width);
        plan -= new Rectangle(length - 2 * (wall + ridgeDepth), width - 2 * (wall + ridgeDepth));
        plan += new GridPlacements(unit, 0, pips - 1, 1) * (new Circle(postOuter / 2) - new Circle(postInner / 2));
        Part lego = Extrude(plan, baseHeight - wall).Value;
        lego += Placement.Translation(0, 0, lego.Vertices().OrderBy(Axis3D.ZAxis)[^1].Point.Z)
                * new Box(length, width, wall, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        var top = Frame3D.Of(lego.Faces().OrderBy(Axis3D.ZAxis)[^1]);
        return lego + Placement.FromFrame(top) * (new GridPlacements(unit, unit, pips, 2))
                      * new Cylinder(pipDiameter / 2, pipHeight, align: new Alignment(Align.Center, Align.Center, Align.Minimum));
    }

    /// <summary>The pillow block (pillow_block_algebra.py): a rounded plate with a counterbored bearing seat and four counterbored screw holes.</summary>
    internal static Part PillowBlock()
    {
        const double height = 60, width = 80, thickness = 10, padding = 12;
        Sketch plan = new Rectangle(width, height);
        plan = (Sketch)Fillet(plan, plan.Vertices(), 5).Value;
        Part block = Extrude(plan, thickness).Value;
        var top = Frame3D.Of(block.Faces().OrderBy(Axis3D.ZAxis)[^1]);
        block -= top * new CounterBoreHole(4, 11, 7, height);
        return block - Placement.FromFrame(top) * (new GridPlacements(width - 2 * padding, height - 2 * padding, 2, 2)) * new CounterBoreHole(1.5, 3, 3, height);
    }

    /// <summary>The cast bearing unit (cast_bearing_unit.py): a hulled flange and boss, drafted 4 degrees, rounded, bored and drilled.</summary>
    internal static Part CastBearingUnit()
    {
        const double a = 26, a1 = 11, db2 = 57, h = 98.5, j = 76.5;
        Sketch housing = new Circle(db2 / 2);
        var boltCentres = new GridPlacements(j, 0, 2, 1);
        Sketch plan = ConvexHull((housing + boltCentres * new Circle((h - j) / 2)).Edges()).Value;
        Part unit = Extrude(plan, a1).Value + Extrude(housing, a).Value;
        unit = Draft(unit, unit.Faces().NotParallelTo(Axis3D.ZAxis), Frame3D.XY, Angle.FromDegrees(4)).Value;
        unit = Fillet(unit, unit.Edges(), 1).Value;
        Face top = unit.Faces().OrderBy(Axis3D.ZAxis)[^1];
        unit = CutCounterBoreHole(unit, [Placement.FromFrame(Frame3D.Of(top))], 14.0 / 2, 47.0 / 2, 14).Value;
        // build123d's Hole goes both ways from the bolt centres on the base; started on the base, square to it, it goes through
        var under = boltCentres.Select(l => Placement.FromFrame(Frame3D.At(l.Origin, zDirection: new Vector3D(0, 0, -1)))).ToList();
        return CutHole(unit, under, 5).Value;
    }

    /// <summary>The DIN rail (din_rail_algebra.py): a top-hat section with its corners rounded, a metre long, slotted every 25.</summary>
    internal static Part DinRail()
    {
        const double overallWidth = 35, topWidth = 27, height = 7.5, thickness = 1, round = 0.8, length = 1000;
        const double slotWidth = 6.2, slotLength = 15, pitch = 25;
        var bottom = new Alignment(Align.Center, Align.Minimum);
        Sketch din = new Rectangle(overallWidth, thickness, align: bottom) + new Rectangle(topWidth, height, align: bottom)
                     - new Rectangle(topWidth - 2 * thickness, height - thickness, align: bottom);
        var inside = din.Vertices().Between(Axis3D.YAxis, 0, height, false, false).Between(Axis3D.XAxis, -overallWidth / 2, overallWidth / 2, false, false);
        din = (Sketch)Fillet(din, inside, round).Value;
        // build123d compares with == on the rounded sketch's vertices; those on the two lines are exactly on them
        var outside = din.Vertices().Where(v => (v.Y == 0.0 || v.Y == height) && -overallWidth / 2 < v.X && v.X < overallWidth / 2);
        din = (Sketch)Fillet(din, outside, round + thickness).Value;
        Part rail = Extrude(din, length).Value;
        var plane = Frame3D.Of(rail.Faces().OrderBy(Axis3D.YAxis)[^1]);
        var slots = new GridPlacements(0, pitch, 1, (int)(length / pitch) - 1)
            .Select(l => (Placement.FromFrame(plane) * l * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(90)) * new SlotOverall(slotLength, slotWidth)).Faces()[0]).ToList();
        rail -= Extrude(slots, -height).Value;
        return Frame3D.XZ * rail;
    }

    /// <summary>The multi-sketch loft (loft_algebra.py): eleven circles lofted, then shelled outwards open at both ends.</summary>
    internal static Part Loft()
    {
        var sections = Enumerable.Range(0, 11)
            .Select(i => (IShape)(Frame3D.At(P(0, 0, i * 3), zDirection: new Vector3D(0, 0, 1)) * new Circle(10 * Math.Sin(i * Math.PI / 10) + 5)))
            .ToList();
        Part art = Operations.Loft(sections).Value.Part;
        return Offset(art, 0.5, new ModelOffsetOptions { Openings = [.. art.Faces().Where(GeometryKind.Plane)] }).Value;
    }

    /// <summary>The handle (handle_algebra.py): a multi-section sweep from a circle through rounded rectangles back to a circle.</summary>
    internal static Part Handle()
    {
        var centerLine = new Spline([new SplinePoint(P(-10, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, 1))], Weight = 1.5 }, P(0, 0, 5), new SplinePoint(P(10, 0, 0)) { Tangents = [new SplineTangent.Along(new Vector3D(0, 0, -1))], Weight = 1.5 }]);
        var sections = new List<Shape>();
        for (int i = 0; i <= 6; i++)
        {
            Placement at = centerLine.PlacementAt(i / 6.0);
            Sketch section;
            if (i % 6 == 0)
                section = at * new Circle(1);
            else
            {
                section = at * new Rectangle(1.25, 3);
                section = (Sketch)Fillet(section, section.Vertices(), 0.2).Value;
            }
            sections.Add(section.Faces()[0]);
        }
        return (Part)Sweep(sections, centerLine, new ModelSweepOptions { Multisection = true }).Value.Shape;
    }

    /// <summary>Boxes on faces (boxes_on_faces_algebra.py): a thin box turned 45 degrees on each face of a cube.</summary>
    internal static Part BoxesOnFaces()
    {
        Part b = new Box(3, 3, 3);
        Part b2 = Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(45)) * Extrude(new Rectangle(1, 2), 0.1).Value;
        foreach (Frame3D plane in b.Faces().Select(f => Frame3D.Of(f)).ToList())
            b += plane * b2;
        return b;
    }

    /// <summary>Multiple workplanes (multiple_workplanes_algebra.py): spheres centred on a plate's top and bottom, cut out of it.</summary>
    internal static Part MultipleWorkplanes()
    {
        Part obj = new Box(5, 5, 1);
        var planes = obj.Faces().ParallelTo(Axis3D.ZAxis).Select(f => Frame3D.Of(f)).ToList();
        return obj - planes.Select(p => (Shape)(p * new Sphere(1.8)).Shape);
    }

    /// <summary>Intersecting pipes (intersecting_pipes.py): a turned cube bored from every face, a pipe on each, their rims rounded.</summary>
    internal static Part IntersectingPipes()
    {
        Part box = new Box(10, 10, 10, placement: Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)));
        var faces = box.Faces().Select(f => Frame3D.Of(f)).ToList();
        Part pipes = box - Extrude(new Sketch(faces.Select(f => (Shape)(f * new Circle(4)).Shape)), -5).Value;
        Part rings = Extrude(new Sketch(faces.Select(f => (Shape)(f * (new Circle(4.5) - new Circle(4))).Shape)), 10).Value;
        Part joined = pipes + rings;
        return Fillet(joined, joined.Edges(Select.Last).Value, 0.2).Value;
    }

    /// <summary>The circuit board (circuit_board_algebra.py): a board with rows of holes along its edges and four mounting holes.</summary>
    internal static Part CircuitBoard()
    {
        Sketch pcb = new Rectangle(70, 30);
        foreach (int i in Enumerable.Range(0, 65 / 5))
            foreach (double y in new double[] { -15, -10, 10, 15 })
                pcb -= Placement.Translation(i * 5 - 30, y) * new Circle(1);
        foreach (double x in new double[] { 30, 35 })
            foreach (int i in Enumerable.Range(0, 30 / 5 - 1))
                pcb -= Placement.Translation(x, i * 5 - 10) * new Circle(1);
        pcb -= new GridPlacements(60, 20, 2, 2) * new Circle(2);
        return Extrude(pcb, 3).Value;
    }

    /// <summary>The spring (spring.py): a circle swept along a helix.</summary>
    internal static Part Spring()
    {
        var path = new Helix(pitch: 1, height: 10, radius: 2);
        return Sweep(path.PlacementAt(0) * new Circle(0.3), path).Value.Shape;
    }

    /// <summary>The pegboard J hook (pegboard_j_hook_algebra.py): a round bar swept along lines and arcs, a peg, both cut flat top and bottom.</summary>
    internal static Part PegboardHook()
    {
        const double pegd = 6.35 + 0.1, c2c = 25.4, arcd = 7.2, both = 10, topx = 6, midx = 8, maind = 0.82 * pegd, midd = 1.0 * pegd;
        const double hookd = 23, hookx = 10, splitz = maind / 2 - 0.1, topangs = 70;
        var l1 = new Line(P(-both, 0), P(c2c - arcd / 2 - 0.5, 0));
        var l2 = new TangentRadiusArc(l1.PositionAt(1), l1.TangentAt(1), arcd / 2, Angle.FromDegrees(topangs));
        var l3 = new PolarLine(l2.PositionAt(1), topx, direction: l2.TangentAt(1));
        var l4 = new TangentRadiusArc(l3.PositionAt(1), l3.TangentAt(1), arcd / 2, Angle.FromDegrees(-topangs));
        var l5 = new PolarLine(l4.PositionAt(1), topx, direction: l4.TangentAt(1));
        var l6 = new TangentRadiusArc(l1.PositionAt(0), -l1.TangentAt(0), hookd / 2, Angle.FromDegrees(170));
        var l7 = new PolarLine(l6.PositionAt(1), hookx, direction: l6.TangentAt(1));
        Curve profile = new Curve().Add([l1, l2, l3, l4, l5, l6, l7]).Value;
        Wire path = Operations.ConnectEdges(profile.Edges()).Value[0];
        Part main = Sweep(Frame3D.YZ * new Circle(maind / 2), path).Value.Shape;
        main += Sweep(Frame3D.XZ * new Circle(midd / 2), new Line(P(0, 0), P(0, midx + maind / 2))).Value.Shape;
        main = Split(main, Frame3D.At(P(0, 0, -splitz))).Value;
        return Split(main, Frame3D.At(P(0, 0, splitz)), Keep.Bottom).Value;
    }

    /// <summary>The platonic solids (platonic_solids.py): the five, each the convex hull of its vertices, sized to a diameter of 1.</summary>
    internal static IReadOnlyList<Part> PlatonicSolids()
    {
        double phi = (1 + Math.Sqrt(5)) / 2;
        int[] pm = [-1, 1];
        var tetra = new[] { P(1, 1, 1), P(1, -1, -1), P(-1, 1, -1), P(-1, -1, 1) };
        var cube = (from i in pm from j in pm from k in pm select P(i, j, k)).ToArray();
        var octa = new[] { P(-1, 0, 0), P(1, 0, 0), P(0, -1, 0), P(0, 1, 0), P(0, 0, -1), P(0, 0, 1) };
        var dodeca = cube.Concat(from i in pm from j in pm select P(0, i / phi, j * phi))
                         .Concat(from i in pm from j in pm select P(i / phi, j * phi, 0))
                         .Concat(from i in pm from j in pm select P(i * phi, 0, j / phi)).ToArray();
        var icosa = (from i in pm from j in pm select P(0, i, j * phi))
                    .Concat(from i in pm from j in pm select P(i, j * phi, 0))
                    .Concat(from i in pm from j in pm select P(i * phi, 0, j)).ToArray();
        Point3D[][] all = [tetra, cube, octa, dodeca, icosa];
        return all.Select((vertices, i) =>
        {
            // build123d scales the hull so that its first vertex is 0.5 from the centre; every vertex is as far
            double scale = 0.5 / vertices[0].ToVector().Magnitude;
            Part solid = new ConvexPolyhedron(vertices.Select(v => P(v.X * scale, v.Y * scale, v.Z * scale)));
            return Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromDegrees(72 * i)) * Placement.Translation(1, 0, 0) * solid;
        }).ToList();
    }

    // Each figure is checked to 1e-9 of itself, but where noted

    [Fact]
    public void BoxesOnFaces_is_exact() =>
        ModelCheck.Solid(output, "boxes on faces", BoxesOnFaces(), solids: 1, volume: Independent.BoxesOnFaces(), faces: 36, edges: 84,
                         min: (-1.6, -1.6, -1.6), max: (1.6, 1.6, 1.6));

    [Fact]
    public void MultipleWorkplanes_is_exact() =>
        ModelCheck.Solid(output, "multiple workplanes", MultipleWorkplanes(), solids: 1, volume: Independent.MultipleWorkplanes(),
                         faces: 8, edges: 17, min: (-2.5, -2.5, -0.5), max: (2.5, 2.5, 0.5));

    // build123d's figure, from OCCT: 3212.187337781355
    [Fact]
    public void Lego_is_exact() =>
        ModelCheck.Solid(output, "lego", Lego(), solids: 1, volume: Independent.Lego(), faces: 119, edges: 282,
                         min: (-24, -8, 0), max: (24, 8, 11.4));

    [Fact]
    public void PillowBlock_is_exact() =>
        ModelCheck.Solid(output, "pillow block", PillowBlock(), solids: 1, volume: Independent.PillowBlock(), faces: 25, edges: 54,
                         min: (-40, -30, 0), max: (40, 30, 10));

    [Fact]
    public void CircuitBoard_is_exact() =>
        ModelCheck.Solid(output, "circuit board", CircuitBoard(), solids: 1, volume: Independent.CircuitBoard(), faces: 97, edges: 285,
                         min: (-35, -15, 0), max: (35, 15, 3));

    // build123d's figure, from OCCT (commented out in the example): 42462.863388694714
    [Fact]
    public void DinRail_is_exact() =>
        ModelCheck.Solid(output, "din rail", DinRail(), solids: 1, volume: Independent.DinRail(), faces: 178, edges: 528,
                         min: (-17.5, -1000, 0), max: (17.5, 0, 7.5));

    // build123d's figure, from OCCT: 1015.939005681509
    // 114 edges: the frames of the box's faces are as computed (decision 3060), each face's the same directions, so each
    // pipe meets each face in exact ellipses. Rounded to 14 places, as build123d does, the faces' directions differed in
    // the last places, the curves where pipe and face meet were B-spline approximations and the count was 107
    [Fact]
    public void IntersectingPipes_is_exact() =>
        ModelCheck.Solid(output, "intersecting pipes", IntersectingPipes(), solids: 1, volume: Independent.IntersectingPipes(),
                         faces: 48, edges: 114);

    [Fact]
    public void PegboardHook_is_exact() =>
        ModelCheck.Solid(output, "pegboard hook", PegboardHook(), solids: 1, volume: Independent.PegboardHook(),
                         faces: 31, edges: 80);

    // A circle swept square to a helix fills its area times the helix's length. Kerf's is 6e-6 of it short: the
    // swept surface is an approximation, its mean distance from the true tube about 1e-6 mm, within the modelling
    // tolerance, so the check allows 1e-5
    [Fact]
    public void Spring_is_its_area_times_its_length() =>
        ModelCheck.Solid(output, "spring", Spring(), solids: 1, volume: Independent.Spring(), relative: 1e-5, faces: 3, edges: 3);

    [Fact]
    public void PlatonicSolids_are_exact()
    {
        int[] faces = [4, 6, 8, 12, 20], edges = [6, 12, 12, 30, 30];
        var solids = PlatonicSolids();
        for (int i = 0; i < 5; i++)
            ModelCheck.Solid(output, $"platonic {faces[i]}", solids[i], solids: 1, volume: Independent.Platonic(i), faces: faces[i], edges: edges[i]);
    }

    // build123d's figure for the fillets, from OCCT: 469.88331045553787. The example's comment says 149 tubes; its own
    // rule keeps 148 (Independent.HeatExchangerTubes), and the fillets' volume is 148 tubes' worth.
    [Fact]
    public void HeatExchanger_fillets_are_exact()
    {
        var (hx, tubes, before, after) = HeatExchanger();
        int count = Independent.HeatExchangerTubes();
        Assert.Equal(148, count);
        Assert.Equal(count, tubes.Count);
        double fillets = 2 * (after - before), expected = Independent.HeatExchangerFillets(count);
        output.WriteLine($"heat exchanger: fillets {fillets:R}, independent {expected:R}");
        Assert.InRange(fillets, expected * (1 - 1e-9), expected * (1 + 1e-9));
        ModelCheck.Solid(output, "heat exchanger", hx, solids: 1, faces: 1190, edges: 2374, min: (-50, -50, -150), max: (50, 50, 150));
    }

    // The next have no closed form; build123d's figures come from OCCT. Each is checked for its structure, and Kerf's
    // volume is written beside OCCT's: the vase (none published); the key cap (OCCT 644.8900473617498; Kerf 645.0537,
    // 0.025% more); the multi-sketch loft (OCCT 1306.3405290344635; Kerf 1310.1829, 0.29% more: Kerf's follows
    // exactly from its own loft's profile and an exact 0.5 shell of it, while the same shell of a smooth profile
    // through the circles comes to 1318.79 with its ends square to the surface and 1309.98 cut flat, so OCCT's figure
    // is unexplained); the handle (OCCT 94.77361455046953; Kerf 94.7809, 0.008% more: a multi-section sweep isn't
    // unique); the cast bearing unit and the toy truck (none published).

    [Fact]
    public void Vase_builds() =>
        ModelCheck.Solid(output, "vase", Vase(), solids: 1, faces: 19, edges: 34);

    [Fact]
    public void KeyCap_builds() =>
        ModelCheck.Solid(output, "key cap", KeyCap(), solids: 1, faces: 70, edges: 171);

    // About 6 s (the loft's proof and the shell), so only with KERF_GALLERY_SLOW=1
    [Fact]
    public void Loft_builds()
    {
        if (ModelCheck.SlowEnabled)
            // Six faces and twelve edges, where build123d's loft (OCCT's ThruSections) gives four and six: the loft cuts a
            // closed loop joined at one point (its seam) in two, so no face wraps round onto itself (decision 2712), so the
            // side is two halves inside and out, and each rim two half circles. The volume is the solid of revolution of the
            // side's own meridian shelled by 0.5 in its plane, cut at z = 0 and 30: 1309.99038, within 1e-8 of it (the
            // ThruSections loft, interpolated differently, shelled to 1310.18288)
            ModelCheck.Solid(output, "loft", Loft(), solids: 1, volume: 1309.990374, relative: 1e-8, faces: 6, edges: 12);
    }

    [Fact]
    public void Handle_builds()
    {
        Part handle = Handle();
        ModelCheck.Solid(output, "handle", handle, solids: 1, faces: 11, edges: 27);
        // Through every section, blended by length along the path (kernel decision 2917): 94.7809 before, as OCCT's
        // missed the sections between the ends
        Assert.Equal(94.9431, handle.Volume, 4);
    }

    // The volume was worked out without Kerf: the convex edges' rounds by Pappus and by sections, which come to 74726.786818, and the round of
    // the boss's foot over them by integrating along the ball's path, 16.942225 (kernel decision 95003); then the bores, by pi r^2 h. The
    // top edges' rounds run right to the boss, three edges fewer than when they stopped short of it
    [Fact]
    public void CastBearingUnit_builds()
    {
        Part unit = CastBearingUnit();
        ModelCheck.Solid(output, "cast bearing unit", unit, solids: 1, volume: 46879.373002, relative: 1e-8, faces: 37);
        // 82 where the boss's seam is turned for its foot's rounds and 81 where it isn't, which hangs on a rounding
        Assert.InRange(unit.Edges().Count, 81, 82);
    }

    // About 8 s, so only with KERF_GALLERY_SLOW=1
    [Fact]
    public void ToyTruck_builds()
    {
        if (!ModelCheck.SlowEnabled)
            return;
        var (body, cab) = ToyTruck();
        // 145 faces as before, two edges more, as the top's corners are now rounded; the top's fillet is checked by Pappus apart
        ModelCheck.Solid(output, "truck body", body, solids: 1, faces: 145, edges: 355);
        // The cab's corners 1.2 (kernel decision 3134): the same 43 faces, six edges more, where the wider corners meet the cuts
        ModelCheck.Solid(output, "truck cab", cab, solids: 1, faces: 43, edges: 117);
    }

    // build123d's dimensions, corners of 1 tapered to arcs of 0.3007 on top: the top's fillet of 1 is refused, saying what fits
    [Fact]
    public void ToyTruck_as_build123d_gives_it_is_refused_at_its_tops_fillet()
    {
        Sketch plan = new Rectangle(20, 35);
        plan = (Sketch)Fillet(plan, plan.Vertices(), 1).Value;
        Part body = Extrude(plan, 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(4) }).Value;
        var refused = Fillet(body, body.Edges().GroupBy(Axis3D.ZAxis)[^1], 1);
        Assert.Equal(ModelingDiagnostics.FilletFailed, refused.Error!.Code);
        Assert.Contains("the most that fits is 0.322495458", refused.Error.Message, StringComparison.Ordinal);
    }

    // build123d's cab, its plan's corners 1, extruded 7 leaning 0.15 forward. Its wall is an oblique cylinder whose section square
    // to its rulings is an ellipse of semi-axes 1 and 1/√1.0225; the balls' centres are its inward offset, which cusps where r
    // reaches that ellipse's least radius of curvature, 1/1.0225 = 0.977995 (review 2 of the spline-bends lane): no fillet of 1
    // is there, and OCCT built one valid and 0.038 off as a rolling ball. Kerf refuses it at its guard, 0.861178808, what it can
    // confirm (decision 3134: the front wall overhangs the top by 8.53°, k 1.161, and ρ/k is 0.8612), not what fits: ChFi3d
    // builds 0.87 to 0.975 right. The port's corners of 1.2 take the fillet of 1 (guard 1.0334, truth 1.1736), right to 1e-5
    [Fact]
    public void ToyTrucks_cab_as_build123d_gives_it_is_refused_at_its_tops_fillet()
    {
        Sketch cabPlan = Split(new RectangleRounded(16, 16, 1), Frame3D.YZ).Value;
        Part cab = Extrude(cabPlan, 7, new ModelExtrudeOptions { Direction = new Vector3D(0, 0.15, 1) }).Value;
        var top = cab.Edges().GroupBy(Axis3D.ZAxis)[^1].GroupBy(Axis3D.XAxis).Skip(1).SelectMany(g => g).ToList();
        var refused = Fillet(cab, top, 1);
        Assert.Equal(ModelingDiagnostics.FilletFailed, refused.Error!.Code);
        // The guard's figure, said as what Kerf can confirm; the true limit is 0.977995
        Assert.Contains("the largest it can confirm is 0.861178808", refused.Error.Message, StringComparison.Ordinal);
        Assert.True(Fillet(cab, top, 0.86).IsSuccess);

        Sketch widened = Split(new RectangleRounded(16, 16, 1.2), Frame3D.YZ).Value;
        Part port = Extrude(widened, 7, new ModelExtrudeOptions { Direction = new Vector3D(0, 0.15, 1) }).Value;
        var portTop = port.Edges().GroupBy(Axis3D.ZAxis)[^1].GroupBy(Axis3D.XAxis).Skip(1).SelectMany(g => g).ToList();
        // The guard's figure at corners of 1.2 (the truth, 1.1736, is the ellipse's 1.2/1.0225)
        Assert.InRange(port.Shape.FilletRadiusBound(portTop).Value!.Value.Value, 1.0334, 1.0335);
        Assert.True(Fillet(port, portTop, 1).IsSuccess);
    }

    // The truck's tapered body with its corners of 2, its top rounded 1, against Pappus: the section a corner of two lines 86 degrees
    // apart, r²(tan 43° - 43° in radians) cut off, swept along the top's straight runs and, round each corner's cone, about its
    // axis at the top's arc of 1.3007 less the section's centroid's inset
    [Fact]
    public void ToyTrucks_tapered_top_rounded_1_is_right_by_pappus()
    {
        Sketch plan = new Rectangle(20, 35);
        plan = (Sketch)Fillet(plan, plan.Vertices(), 2).Value;
        Part body = Extrude(plan, 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(4) }).Value;
        const double r = 1;
        double taper = 4 * Math.PI / 180, inset = 10 * Math.Tan(taper), rho = 2 - inset, w = 20 - 2 * inset, h = 35 - 2 * inset;
        double beta = Math.PI / 2 - taper, k = Math.Tan(beta / 2);

        // In the section, x inward along the top from the edge, z down: the ball's centre C (r·k, r), its contacts T (r·k, 0) on
        // the top and Wc on the wall, which runs down and out from the edge. What's cut off is the kite O-T-C-Wc less the sector
        double wx = -Math.Sin(taper), wz = Math.Cos(taper), cx = r * k, cz = r, along = cx * wx + cz * wz;
        double wcx = along * wx, wcz = along * wz;
        double t1 = 0.5 * r * cx, t2 = 0.5 * Math.Abs(cx * wcz - cz * wcx); // the triangles O-T-C and O-C-Wc
        double sector = 0.5 * r * r * beta;
        double bx = -cx / Math.Sqrt(cx * cx + cz * cz); // the bisector from C towards O
        double sectorX = cx + bx * 4 * r * Math.Sin(beta / 2) / (3 * beta);
        double area = t1 + t2 - sector, moment = t1 * (cx + cx) / 3 + t2 * (cx + wcx) / 3 - sector * sectorX;
        Assert.Equal(r * r * (k - beta / 2), area, 1e-12);
        double removed = area * (2 * (w - 2 * rho) + 2 * (h - 2 * rho) + 2 * Math.PI * (rho - moment / area));
        Part rounded = Fillet(body, body.Edges().GroupBy(Axis3D.ZAxis)[^1], r).Value;
        Assert.Equal(body.Volume - removed, rounded.Volume, 1e-5);
    }

    // The tea cup's bowl (a revolved spline, open at its planar top and bottom) shelled 3 inwards. Kerf refused it until
    // kernel decision 2826: the offset's size check read the inner wall's loose box, whose poles (the turned spline made a
    // B-spline, its circles three rational arcs) reach twice its radius out on one side, as the shell reaching far outside
    // its input; it now refines such a box by the control hull, which encloses the face. Its volume is checked against Pappus on the wall's section (Independent.TeaCupBowlShell: the spline, its
    // offset by 3, the arc join's arc about the corner where the spline meets the cone, the cone moved in); build123d
    // publishes none. Its offset walls are exact, 3 from the bowl to 2.4e-14 by Kerf's proved distances and from the spline by
    // the independent measure; the arc join's torus about the corner where the spline meets the cone is a B-spline pipe the
    // kernel fits, 2e-6 off (within its tolerance of 1e-4), so the wall is checked to 1e-5. That fit leaves the volume,
    // integrated to 1e-10 (Volume's default of 1e-6 reads 3.7e-8 over), 2.4e-8 over the reference, checked to 5e-8
    [Fact]
    public void TeaCup_bowl_shell_is_exact()
    {
        var s = new Spline([new SplinePoint(P(30, 10)) { Tangents = [new SplineTangent.Along(new Vector3D(1, 0.5, 0))], Weight = 1.75 }, new SplinePoint(P(69, 105)) { Tangents = [new SplineTangent.Along(new Vector3D(0.7, 1, 0))], Weight = 1 }]);
        // The spline is the reference's: one cubic span through the two points, a third of the chord along each tangent
        var reference = Independent.TeaCupSpline();
        Assert.True(s.Edge.TryGetCurve(out var curve, out _));
        var spline = Assert.IsType<BSplineCurve3D>(curve);
        Assert.Equal(3, spline.Degree);
        Assert.Equal(4, spline.ControlPoints.Count);
        for (int i = 0; i < 4; i++)
            Assert.True(spline.ControlPoints[i].DistanceTo(P(reference.Poles[i].X, reference.Poles[i].Y)) < 1e-12,
                        $"pole {i} is {spline.ControlPoints[i]}, not the reference's {reference.Poles[i]}");
        Point3D s0 = s.PositionAt(0), s1 = s.PositionAt(1);
        Curve outline = new Curve().Add([s, new Polyline(s0, s0 + new Vector3D(10, -10, 0), P(0, 0), P(0, s1.Y), s1)]).Value;
        Part bowl = Revolve(Frame3D.XZ * FillOutline(outline).Value, Axis3D.ZAxis).Value;
        List<Face> openings = [.. bowl.Faces().Where(GeometryKind.Plane)];
        var shell = Offset(bowl, -3, new ModelOffsetOptions { Openings = [.. openings] });
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        ModelCheck.Solid(output, "tea cup bowl shell", shell.Value, solids: 1, faces: 7, edges: 12, min: (-69, -69, 0), max: (69, 69, 105));
        RevolvedShellTests.WallThickness(output, bowl, shell.Value, openings, reference, 3, 1e-5);
        double volume = RevolvedShellTests.Measured(shell.Value), expected = Independent.TeaCupBowlShell(3);
        output.WriteLine($"tea cup bowl shell: integrated to 1e-10 {volume:R}, independent {expected:R}, relative {(volume - expected) / expected:E3}");
        Assert.InRange(volume, expected * (1 - 5e-8), expected * (1 + 5e-8));
    }

    // The whole cup: the shell, a base, every edge rounded and the handle swept on. No figure is published and the fillets and
    // the swept handle have no closed form, so it is checked for its structure
    [Fact]
    public void TeaCup_builds() =>
        ModelCheck.Solid(output, "tea cup", TeaCup(), solids: 1, faces: 28, edges: 68, min: (-67.776, -67.776, 0), max: (101.614, 67.776, 105),
                         boxTolerance: 1e-3);
}
