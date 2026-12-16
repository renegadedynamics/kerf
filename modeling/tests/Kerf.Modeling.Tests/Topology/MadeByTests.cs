// What a step made, asked of an object made from it through later steps (Swarf's request 27; the owner's rulings on 27(b),
// 24 November 2026): each ruling its own test, and "unknown" told from "none".
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class MadeByTests
{
    // Request 27's example: a 60 × 40 × 10 plate, its top at z = 5, and a 20 × 10 boss extruded 8 mm onto it
    private static readonly Box Plate = new(60, 40, 10);

    private static Part Boss(double x = 0, double y = 0, double width = 20, double depth = 10) =>
        Ops.Extrude(Placement.Translation(x, y, 5) * new Rectangle(width, depth), 8).Value;

    private static bool Near(double a, double b) => Math.Abs(a - b) < 1e-6;

    [Fact]
    public void WhatTheBossMadeIsFollowedThroughTheFilletAfterIt()
    {
        var boss = Boss();
        var joined = Plate + boss;
        // The boss's top edges, rounded
        var top = joined.EdgesMadeBy(boss).Value.Where(e => Near(e.Center().Z, 13));
        Assert.Equal(4, top.Count);
        var rounded = Ops.Fillet(joined, top, 1).Value;

        // Swarf's boss node is the extrusion and its join: what they made is its four walls and its top, trimmed
        var made = rounded.FacesMadeBy([boss, joined]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Diagnostics);
        Assert.Equal(5, made.Value.Count);
        Assert.Single(made.Value, f => Near(f.Center().Z, 13));
        Assert.True(made.Value.Single(f => Near(f.Center().Z, 13)).Area < 200 - 1e-6);   // trimmed by the fillet
        Assert.Equal(4, made.Value.Count(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.NormalAt().Z) < 1e-9));

        // The fillet's faces, generated from the boss's edges, on request
        var withRounds = rounded.FacesMadeBy([boss, joined], MadeByIncluding.Generated).Value;
        Assert.Equal(9, withRounds.Count);
        Assert.Equal(4, withRounds.Count(f => f.GeometryKind == GeometryKind.Cylinder));

        // The join made no face; the fillet made its four rounds; the plate's faces stay the plate's
        Assert.Empty(rounded.FacesMadeBy(joined).Value);
        Assert.Equal(4, rounded.FacesMadeBy(rounded).Value.Count);
        Assert.Equal(6, rounded.FacesMadeBy(Plate).Value.Count);
        // Every face is someone's: the plate's six, the boss's five, the fillet's four
        Assert.Equal(15, rounded.Faces().Count);
    }

    [Fact]
    public void AMadeBySelectionCanBeFilletedAndKeepsItsObject()
    {
        var boss = Boss();
        var joined = Plate + boss;
        var edges = joined.EdgesMadeBy(boss).Value;
        Assert.Same(joined, edges.Origin);
    }

    // ---- ruling 1: shared faces ----

    [Fact]
    public void AFaceMergedFromTwoStepsIsLeftOutAndSaid()
    {
        // The boss flush with the plate's +X side: its wall there and the plate's side merge into one face
        var boss = Boss(x: 20);
        var joined = Plate + boss;
        var side = joined.Faces().Single(f => Near(f.Center().X, 30));
        Assert.True(side.Area > 400 - 1e-6);   // the plate's 400 and the boss's 80, one face

        var made = joined.FacesMadeBy([boss, joined]);
        Assert.True(made.IsSuccess);
        Assert.Equal(4, made.Value.Count);   // three walls and the top
        Assert.DoesNotContain(made.Value, f => f.IsSame(side));
        var said = Assert.Single(made.Diagnostics);
        Assert.Equal(ModelingDiagnostics.MadeByShared, said.Code);
        Assert.False(said.IsError);
        Assert.True(Assert.Single(said.Shapes).IsSame(side));

        // Included on request, and then nothing to say
        var including = joined.FacesMadeBy([boss, joined], MadeByIncluding.Shared);
        Assert.Equal(5, including.Value.Count);
        Assert.Empty(including.Diagnostics);
        // The plate's side is shared with the boss as well
        Assert.Single(joined.FacesMadeBy(Plate).Diagnostics);
    }

    [Fact]
    public void ABossFlushWithACornerSharesTwoFaces()
    {
        var boss = Boss(x: 20, y: 15);
        var joined = Plate + boss;
        var made = joined.FacesMadeBy(boss);
        Assert.Equal(3, made.Value.Count);   // two walls and the top
        Assert.Equal(2, Assert.Single(made.Diagnostics).Shapes.Length);
        // The corner edge, merged likewise from the plate's and the boss's
        var edges = joined.EdgesMadeBy(boss);
        Assert.Contains(edges.Diagnostics, d => d.Code == ModelingDiagnostics.MadeByShared);
    }

    // ---- ruling 2: credit to the step that made it ----

    [Fact]
    public void AJoinCreditsTheSameFacesWhicheverOperandIsWhich()
    {
        var boss = Boss();
        var plateFirst = Plate + boss;
        var bossFirst = boss + Plate;
        foreach (var joined in new[] { plateFirst, bossFirst })
        {
            var bosses = joined.FacesMadeBy(boss).Value;
            Assert.Equal(5, bosses.Count);
            Assert.Equal(boss.Faces().Where(f => f.Center().Z > 5 + 1e-9).Sum(f => f.Area), bosses.Sum(f => f.Area), 6);
            Assert.Equal(6, joined.FacesMadeBy(Plate).Value.Count);
            // The join made only what it truly created: no face
            Assert.Empty(joined.FacesMadeBy(joined).Value);
        }
        // An intersection likewise keeps each face its maker's
        var cutter = Placement.Translation(20, 0, 0) * new Box(40, 10, 20);
        var common = Plate & cutter;
        Assert.Empty(common.FacesMadeBy(common).Value);
        Assert.Equal(3, common.FacesMadeBy(Plate).Value.Count);    // its +X side, top and bottom
        Assert.Equal(3, common.FacesMadeBy(cutter).Value.Count);   // its -X side and its sides in Y
        Assert.Equal(3, (cutter & Plate).FacesMadeBy(Plate).Value.Count);
    }

    [Fact]
    public void ACutMakesThePocketAndTheTargetKeepsItsFaces()
    {
        var tool = Ops.Extrude(Placement.Translation(0, 0, 5) * new Rectangle(20, 10), -3).Value;
        var pocketed = Plate - tool;
        var pocket = pocketed.FacesMadeBy(pocketed).Value;
        Assert.Equal(5, pocket.Count);   // four walls and the floor
        Assert.Single(pocket, f => Near(f.Center().Z, 2));
        // The plate's six faces are still the plate's, its top with the pocket's opening in it
        var plates = pocketed.FacesMadeBy(Plate).Value;
        Assert.Equal(6, plates.Count);
        Assert.Equal(60 * 40 - 20 * 10, plates.Single(f => Near(f.Center().Z, 5)).Area, 6);
        // The tool made none of the result: the cut made what it left. That is none, not unknown
        var tools = pocketed.FacesMadeBy(tool);
        Assert.True(tools.IsSuccess);
        Assert.Empty(tools.Value);
    }

    // ---- ruling 3: copies ----

    [Fact]
    public void AMirrorsCopiesAreItsOwnAndRememberWhatTheyCopy()
    {
        var boss = Boss(x: 15);
        var mirrored = Ops.Mirror(boss, Frame3D.YZ);
        var both = Plate + boss + mirrored;
        Assert.Equal(5, both.FacesMadeBy(boss).Value.Count);
        Assert.Equal(5, both.FacesMadeBy(mirrored).Value.Count);
        var withCopies = both.FacesMadeBy(boss, MadeByIncluding.Copies).Value;
        Assert.Equal(10, withCopies.Count);
        Assert.Equal(5, withCopies.Count(f => f.Center().X < 0));
    }

    [Fact]
    public void APatternsCopiesAreItsOwnAndRememberWhatTheyCopy()
    {
        var boss = Boss(width: 10);
        // Swarf's way: the boss itself, and copies of it at the other places
        var copies = new[] { Placement.Translation(new Vector3D(-20, 0, 0)), Placement.Translation(new Vector3D(20, 0, 0)) } * boss;
        var patterned = Plate + boss + copies;
        Assert.Equal(5, patterned.FacesMadeBy(boss).Value.Count);
        Assert.Equal(15, patterned.FacesMadeBy(boss, MadeByIncluding.Copies).Value.Count);
        // One step made every copy
        Assert.Equal(10, patterned.FacesMadeBy(copies[0]).Value.Count);
        Assert.Equal(10, patterned.FacesMadeBy(copies[1]).Value.Count);
        // One place is a move, not a copy: what it moves stays the boss's
        var moved = Placement.Translation(new Vector3D(0, 10, 0)) * boss;
        Assert.Equal(5, (Plate + moved).FacesMadeBy(boss).Value.Count);
    }

    // ---- unknown is not none ----

    [Fact]
    public void AChainThroughAShapeWithNoRecordIsUnknown()
    {
        // A boss given as its kernel shape brings no record: what came from it might be anything's
        var boss = Boss();
        var joined = Plate + (Shape)boss;
        var made = joined.FacesMadeBy(Plate);
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.MadeByUnknown, made.Error!.Code);
        Assert.Equal(5, made.Error.Shapes.Length);
        // What the join made is known: the unknown faces came from before it
        Assert.True(joined.FacesMadeBy(joined).IsSuccess);

        // Given its shape, an object has no record, so it can't be asked of nor about
        var given = new Part(boss.Shape);
        Assert.Equal(ModelingDiagnostics.NoHistory, given.FacesMadeBy(boss).Error!.Code);
        Assert.Equal(ModelingDiagnostics.NoHistory, boss.FacesMadeBy(given).Error!.Code);
        // A step this object wasn't made through is said, not answered "none"
        Assert.Equal(ModelingDiagnostics.NotInHistory, Plate.FacesMadeBy(boss).Error!.Code);
    }

    [Fact]
    public void SelectNewSaysUnknownApartFromNone()
    {
        // Unknown: given its shape, there is no record
        var given = new Part(global::Kerf.Construction.Primitives.Box(10, 10, 10).Value.Shape);
        var unknown = given.Faces(Select.New);
        Assert.False(unknown.IsSuccess);
        Assert.Equal(ModelingDiagnostics.NoHistory, unknown.Error!.Code);
        Assert.False(given.Edges(Select.Last).IsSuccess);
        // None: a cylinder cut right through a box makes no new face, and that is an answer
        var drilled = new Box(10, 10, 10) - new Cylinder(2, 20);
        var none = drilled.Faces(Select.New);
        Assert.True(none.IsSuccess);
        Assert.Empty(none.Value);
        Assert.Empty(none.Diagnostics);
    }

    // ---- the operations that record ----

    [Fact]
    public void WhatConsumesItsInputMakesAllOfIt()
    {
        var profile = new Rectangle(10, 20);
        var path = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 30));
        Part[] made =
        [
            Ops.Extrude(profile, 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value,
            Ops.Sweep(profile, path).Value.Shape,
            Ops.Thicken(profile, 2).Value,
            Ops.Revolve(Placement.Translation(20, 0, 0) * new Rectangle(4, 4), Axis3D.YAxis, Angle.FromDegrees(90)).Value,
        ];
        foreach (var part in made)
        {
            var faces = part.FacesMadeBy(part);
            Assert.True(faces.IsSuccess, faces.Error?.Message);
            Assert.Equal(part.Faces().Count, faces.Value.Count);
            Assert.Equal(part.Edges().Count, part.EdgesMadeBy(part).Value.Count);
        }
    }

    [Fact]
    public void AShellsRecordKeepsWhatCameThroughItItsMakers()
    {
        // The kernel's shell names the faces it doesn't open as kept (decision 2763), so made-by answers through it: the walls
        // kept and the rim are the box's, and the walls offset inside from them the shell's, as their sources are still there
        // (rule B, decision 2758)
        var box = new Box(20, 20, 20);
        var top = box.Faces().Single(f => Near(f.Center().Z, 10));
        var shell = Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [top] }).Value;
        Assert.NotNull(shell.History);
        var boxes = shell.FacesMadeBy(box);
        Assert.True(boxes.IsSuccess, boxes.Error?.Message);
        Assert.Equal(6, boxes.Value.Count);
        Assert.Equal(5, shell.FacesMadeBy(shell).Value.Count);
        // A step after it answers for what it made itself
        var rounded = Ops.Fillet(shell, shell.Edges().Where(e => Near(e.Center().Z, -10) && Near(Math.Abs(e.Center().X), 10)), 1).Value;
        Assert.Equal(2, rounded.FacesMadeBy(rounded).Value.Count);
        Assert.Equal(6, rounded.FacesMadeBy(box).Value.Count);
        Assert.Equal(5, rounded.FacesMadeBy(shell).Value.Count);
    }

    [Fact]
    public void AStepThatRecordedNothingIsUnknownAskedAboutItself()
    {
        // Unknown, never "none": what an unrecorded step made might be any of its result
        var offset = Ops.Offset(new Rectangle(10, 10), 1).Value;
        Assert.Equal(ModelingDiagnostics.MadeByUnknown, offset.FacesMadeBy(offset).Error!.Code);
        Assert.Equal(ModelingDiagnostics.MadeByUnknown, offset.EdgesMadeBy(offset).Error!.Code);
        var joined = (Sketch)offset + Placement.Translation(20, 0) * new Rectangle(4, 4);
        Assert.Equal(ModelingDiagnostics.MadeByUnknown, joined.FacesMadeBy(offset).Error!.Code);
        // New geometry made from an object's keeps no record it can't answer for
        var boss = Boss();
        var plateAndBoss = Plate + boss;
        var rounded = Ops.Fillet(plateAndBoss, plateAndBoss.EdgesMadeBy(boss).Value.Where(e => Near(e.Center().Z, 13)), 1).Value;
        Assert.Equal(4, rounded.FacesMadeBy(rounded).Value.Count);
        Assert.Equal(ModelingDiagnostics.NoHistory, rounded.ToSplines().FacesMadeBy(rounded).Error!.Code);
    }

    [Fact]
    public void ASolidsOffsetKeepsItsFacesTheirMakers()
    {
        // Each face moved out stays its maker's; the rounds the offset makes at the edges and corners are its own
        var box = new Box(20, 20, 20);
        var grown = Ops.Offset(box, 1).Value;
        Assert.Equal(6, grown.FacesMadeBy(box).Value.Count);
        Assert.Equal(20, grown.FacesMadeBy(grown).Value.Count);
        Assert.All(grown.FacesMadeBy(grown).Value, f => Assert.NotEqual(GeometryKind.Plane, f.GeometryKind));

        // A longer chain: a boss joined and rounded, a pocket cut, all of it offset
        var boss = Boss();
        var joined = Plate + boss;
        var rounded = Ops.Fillet(joined, joined.EdgesMadeBy(boss).Value.Where(e => Near(e.Center().Z, 13)), 1).Value;
        var tool = Ops.Extrude(Placement.Translation(-20, 10, 5) * new Rectangle(10, 10), -4).Value;
        var cut = rounded - tool;
        var thick = Ops.Offset(cut, 0.5).Value;
        Assert.Equal(5, thick.FacesMadeBy([boss, joined]).Value.Count);
        Assert.Equal(6, thick.FacesMadeBy(Plate).Value.Count);
        Assert.Equal(5, thick.FacesMadeBy(cut).Value.Count);
        Assert.Equal(4, thick.FacesMadeBy(rounded).Value.Count);
        Assert.All(thick.FacesMadeBy(thick).Value, f => Assert.NotEqual(GeometryKind.Plane, f.GeometryKind));
    }

    [Fact]
    public void AnExplicitTargetBringsWhoMadeItsFaces()
    {
        // A plain list of edges has no object behind it: the target given says which
        var boss = Boss();
        var joined = Plate + boss;
        IEnumerable<Edge> plain = [.. joined.Edges().Where(e => Near(e.Center().Z, 13))];
        var rounded = Ops.Fillet(joined, plain, 1).Value;
        Assert.Equal(5, rounded.FacesMadeBy(boss).Value.Count);
        Assert.Equal(6, rounded.FacesMadeBy(Plate).Value.Count);
        var bevelled = Ops.Chamfer(joined, plain, 1).Value;
        Assert.Equal(5, bevelled.FacesMadeBy(boss).Value.Count);
        IEnumerable<Face> sides = [.. Plate.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 1e-9)];
        var drafted = Ops.Draft(Plate, sides, Frame3D.XY, Angle.FromDegrees(5)).Value;
        Assert.Equal(6, drafted.FacesMadeBy(Plate).Value.Count);
        // A kernel shape given brings no record: unknown, said
        Assert.Equal(ModelingDiagnostics.MadeByUnknown, Ops.Fillet(joined.Shape, plain, 1).Value.FacesMadeBy(boss).Error!.Code);
    }

    [Fact]
    public void ACutsToolSharingTheTargetsFaceLeavesItTheTargets()
    {
        // A tool extruded up from the box's own top: the cut removes nothing, and the top is still the box's
        var box = new Box(20, 20, 20);
        var up = Ops.Extrude(box.Faces().Single(f => Near(f.Center().Z, 10)), 3).Value;
        var cut = box - up;
        Assert.Equal(6, cut.FacesMadeBy(box).Value.Count);
        Assert.Empty(cut.FacesMadeBy(cut).Value);
    }

    [Fact]
    public void AMirrorOfKernelShapesMadeAllItsCopies()
    {
        var boss = Boss(x: 15);
        var mirrored = Ops.Mirror([boss.Shape], Frame3D.YZ);
        var own = mirrored.FacesMadeBy(mirrored);
        Assert.Equal(6, own.Value.Count);
        Assert.Empty(own.Diagnostics);
        // What they copy is unknown: the boss came as a kernel shape
        Assert.Equal(ModelingDiagnostics.MadeByUnknown, mirrored.FacesMadeBy(boss).Error!.Code);
    }

    [Fact]
    public void NoSelectionIsRefusedAndEveryOperatorHasItsObjectForm()
    {
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Box(1, 1, 1).Faces(default(Select)));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new Part(global::Kerf.Construction.Primitives.Box(1, 1, 1).Value.Shape).Faces(default(Select)));
        var cutter = Placement.Translation(20, 0, 0) * new Box(40, 10, 20);
        Assert.Equal(3, (Plate & (IEnumerable<ModelShape>)[cutter]).FacesMadeBy(cutter).Value.Count);
    }

    [Fact]
    public void ASubShapeBothOperandsBringIsSharedWhicheverIsWhich()
    {
        // A tool extruded up from the plate's own top keeps the top's edges and corners: joined either way round, they are
        // both's, so shared and said, the same answer in both orders
        foreach (var clean in new[] { false, true })
        {
            var top = Plate.Faces().Single(f => Near(f.Center().Z, 5));
            var up = Ops.Extrude(top, 3, new ModelExtrudeOptions { Clean = clean }).Value;
            var plateFirst = Plate + up;
            var upFirst = up + Plate;
            foreach (var step in new Part[] { Plate, up })
            {
                Assert.Equal(Answer(plateFirst.FacesMadeBy(step)), Answer(upFirst.FacesMadeBy(step)));
                Assert.Equal(Answer(plateFirst.EdgesMadeBy(step)), Answer(upFirst.EdgesMadeBy(step)));
                Assert.Equal(Answer(plateFirst.VerticesMadeBy(step)), Answer(upFirst.VerticesMadeBy(step)));
            }
        }

        static (int, int) Answer<T>(Result<ShapeList<T>> made) where T : IShape =>
            (made.Value.Count, made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.MadeByShared).Sum(d => d.Shapes.Length));
    }

    [Fact]
    public void ASketchsFilletAndChamferKeepTheTrimmedSidesTheRectangles()
    {
        var square = new Rectangle(10, 10);
        foreach (var edited in new[] { Ops.Fillet(square, square.Vertices(), 1).Value, Ops.Chamfer(square, square.Vertices(), 1).Value })
        {
            Assert.Equal(4, edited.EdgesMadeBy(square).Value.Count);    // the sides, trimmed
            Assert.Single(edited.FacesMadeBy(square).Value);            // the face, rebuilt
            Assert.Equal(4, edited.EdgesMadeBy(edited).Value.Count);    // the rounds or flats
            Assert.Equal(4, edited.Edges(Select.New).Value.Count);
        }
        // One of two faces edited: the other is kept as it was
        var two = square + Placement.Translation(20, 0, 0) * new Rectangle(4, 4);
        var one = Ops.Fillet(square, square.Vertices(), 1).Value;
        var partly = Ops.Fillet(two, two.Vertices().Where(v => v.Point.X < 10), 1).Value;
        Assert.True(partly.FacesMadeBy(two).IsSuccess, partly.FacesMadeBy(two).Error?.Message);
        Assert.Equal(4, partly.EdgesMadeBy(partly).Value.Count);
        Assert.Equal(4, one.EdgesMadeBy(one).Value.Count);
    }

    // ---- which end is which (request 22) ----

    [Fact]
    public void AnEdgesEndsAreTracedThroughATurnAndAFillet()
    {
        // A bar 60 × 10; its left upright edge's lower end, where a peg would be held
        var bar = new Box(60, 10, 10);
        var left = bar.Edges().Where(e => Near(e.Center().X, -30) && Near(e.Center().Y, -5)).Single();
        var lowerEnd = left.Vertices().Single(v => Near(v.Point.Z, -5));

        // Turned half round about Z and its far edges rounded: the edge now leftmost is the other end of the bar
        var turned = bar.Rotated(Axis3D.ZAxis, Angle.FromDegrees(180));
        var far = turned.Edges().Where(e => Near(e.Center().X, -30) && Math.Abs(e.Center().Z) < 1e-6);
        var rounded = Ops.Fillet(turned, far, 1).Value;

        var now = rounded.Edges().Single(e => Near(e.Center().X, 30) && Near(e.Center().Y, 5) && Math.Abs(e.Center().Z) < 1e-6);
        var traced = rounded.Trace(now, bar);
        Assert.True(traced.IsSuccess, traced.Error?.Message);
        Assert.True(Assert.Single(traced.Value).IsSame(left));
        // Its ends: the one now at (30, 5, -5) is the bar's lower end at (-30, -5, -5)
        var end = rounded.Trace(now.Vertices().Single(v => Near(v.Point.Z, -5)), bar).Value;
        Assert.True(Assert.Single(end).IsSame(lowerEnd));
        // An edge the fillet made traces to none of the bar's
        var round = rounded.Edges().First(e => e.GeometryKind == GeometryKind.Circle);
        Assert.Empty(rounded.Trace(round, bar).Value);
    }

    [Fact]
    public void ASolidIsNotTracedAndIsNeverTheStepsOwnUnnamed()
    {
        var boss = Boss();
        var joined = Plate + boss;
        var rounded = Ops.Fillet(joined, joined.EdgesMadeBy(boss).Value.Where(e => Near(e.Center().Z, 13)), 1).Value;
        // Trace follows a vertex, edge or face: a solid holds what many steps made
        KerfAssert.Throws<ArgumentException>(() => joined.Trace(joined.Solids()[0], Plate));
        KerfAssert.Throws<ArgumentException>(() => rounded.Trace(rounded.Shells()[0], Plate));
        // What a step made of a solid no record names is unknown, never "none" nor the step's own
        var lineage = rounded.Lineage!;
        var credit = lineage.CreditOf(rounded.Solids()[0]);
        Assert.False(credit.IsKnown);
        Assert.Empty(credit.Makers);
        Assert.Equal(boss.Lineage!.Step, Assert.Single(boss.Lineage.CreditOf(boss.Solids()[0]).Makers));   // an extrusion made its solid
    }

    // ---- whether two edges meet smoothly (request 20) ----

    [Fact]
    public void EdgesMeetSmoothlyRoundAFilletedBoxsTop()
    {
        var box = new Box(20, 20, 10);
        var upright = box.Edges().Where(e => Math.Abs(e.TangentAt().Z) > 1 - 1e-9);
        var rounded = Ops.Fillet(box, upright, 2).Value;
        var top = rounded.Edges().Where(e => Near(e.Center().Z, 5)).ToList();
        Assert.Equal(8, top.Count);
        // The chain from one straight top edge runs round all eight, each meeting the next smoothly
        var chain = new List<Edge> { top.First(e => e.GeometryKind == GeometryKind.Line) };
        while (top.FirstOrDefault(e => !chain.Any(c => c.IsSame(e)) && e.MeetsSmoothly(chain[^1])) is { IsDefault: false } next)
            chain.Add(next);
        Assert.Equal(8, chain.Count);
        Assert.True(chain[^1].MeetsSmoothly(chain[0]));
        // A box's own top edges meet at corners
        var corner = box.Edges().Where(e => Near(e.Center().Z, 5)).ToList();
        Assert.False(corner[0].MeetsSmoothly(corner.First(e => !e.IsSame(corner[0]) && e.Vertices().Any(v => corner[0].Vertices().Any(w => w.IsSame(v))))));
        // Edges that don't meet don't meet smoothly
        Assert.False(corner[0].MeetsSmoothly(corner.First(e => !e.Vertices().Any(v => corner[0].Vertices().Any(w => w.IsSame(v))))));
        // Smooth either way round: the kernel's grade of a neighbour now finds the same chain
        Assert.Equal(2, chain[0].ConnectedEdges(rounded, Continuity.C1).Count);
    }
}
