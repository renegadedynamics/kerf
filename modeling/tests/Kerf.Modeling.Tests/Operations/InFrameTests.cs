// Lane FRM (0.14.0): the operations that work near the origin on parts placed far from it (InFrame, the kernel's LocalFrame).
// Decisions 87701 to 87706.
using System.Reflection;
using System.Text.RegularExpressions;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Layers;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class InFrameTests
{
    private static Angle D(double degrees) => Angle.FromDegrees(degrees);

    // Somewhere far, turned: no axis of the part's is the world's
    private static Placement World(double far) => far == 0 ? Placement.Identity
        : Placement.Translation(0.61 * far, -0.7 * far, 0.38 * far) * Placement.Rotation(D(23), D(41), D(67));

    private static Placement At(double x, double y, double z) => Placement.Translation(x, y, z);

    // ---- the gate ----

    /// <summary>
    /// Every operation run near the origin, and every argument of it: "moved" with the parts, or "-", holding no place. An
    /// operation added or an argument changed is written here only after asking which it is: a place left behind makes a wrong
    /// shape and says nothing.
    /// </summary>
    [Fact]
    public void Every_operations_arguments_are_known()
    {
        var cores = typeof(Part).Assembly.GetTypes().SelectMany(t => t.GetMethods(BindingFlags.Static | BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.DeclaredOnly))
            .Where(m => m.GetCustomAttribute<NearOriginAttribute>() is not null).OrderBy(m => m.Name, StringComparer.Ordinal).ToList();
        var said = cores.Select(m => $"{m.Name}: " + string.Join(", ", m.GetParameters().Select(p => p.Name + " " + (InFrame.HoldsAPlace(p.ParameterType) switch
        {
            true => "moved",
            false => "-",
            null => "UNKNOWN (" + p.ParameterType.Name + ")",
        })))).ToList();
        Assert.Equal(
        [
            "BoolOpNear: args moved, tools moved, operation -, options -",
            "ChamferNear: target moved, objects moved, length -, distance2 -, byAngle -, reference moved, options -",
            "CleanNear: shape moved, kept moved",
            "CornerToolsNear: target moved, distinct moved, distance -",
            "ExtrudeNear: faces moved, walled moved, amount -, until -, target moved, options moved",
            "FaceUntrimmedNear: shape moved, face moved, holes moved",
            "FacesOffsetNear: target moved, faces moved, distance -",
            "FacesSplitNear: target moved, faces moved, by moved, part -",
            "FilletNear: target moved, objects moved, radius -, options -",
            "FilletsNear: shape moved, specs moved, options -",
            "HollowNear: target moved, thickness -, options moved",
            "IntersectNear: shape moved, others moved, tolerance -, includeTouched -",
            "OffsetNear: objects moved, amount -, options moved",
            "RevolveNear: profileFaces moved, axis moved, swept -, back -, options -",
            "RevolveUntilNear: faces moved, axis moved, until -, target moved, options -",
            "RibsNear: part moved, lines moved, along -, thickness -, options -, what -",
            "SheetExtendedNear: sheet moved, edge moved, distance -",
            "SplitSortedNear: shape moved, splitter moved, sort -",
        ], said);
    }

    [Fact]
    public void Every_operation_run_there_is_marked()
    {
        var run = Directory.EnumerateFiles(Path.Combine(Root(), "modeling/src/Kerf.Modeling"), "*.cs", SearchOption.AllDirectories)
            .Where(f => !Regex.IsMatch(f, @"[\\/](obj|bin)[\\/]")).SelectMany(f => Regex.Matches(File.ReadAllText(f), @"InFrame\.Run\((\w+)").Select(m => m.Groups[1].Value))
            .Distinct().Order(StringComparer.Ordinal);
        var marked = typeof(Part).Assembly.GetTypes().SelectMany(t => t.GetMethods(BindingFlags.Static | BindingFlags.NonPublic | BindingFlags.Public | BindingFlags.DeclaredOnly))
            .Where(m => m.GetCustomAttribute<NearOriginAttribute>() is not null).Select(m => m.Name).Order(StringComparer.Ordinal);
        Assert.Equal(marked, run);
    }

    // Every public operation of the layer: the work it runs near the origin, or why it runs where the parts are. One added is
    // written here only after asking which it is
    private const string Later = "works where the parts are: left for 0.15.0", Measures = "reads or measures the shapes, and works out none by an algorithm with tolerances", Moves = "places, copies or scales, and works out no geometry";

    private static readonly Dictionary<string, string> PublicOperations = new()
    {
        ["Add"] = "BoolOpNear", ["Subtract"] = "BoolOpNear", ["Intersect"] = "BoolOpNear", ["Chamfer"] = "ChamferNear, CornerToolsNear", ["Clean"] = "CleanNear",
        ["Extrude"] = "ExtrudeNear", ["Fillet"] = "FilletNear, FilletsNear", ["Hollow"] = "HollowNear", ["Offset"] = "OffsetNear", ["OffsetFaces"] = "FacesOffsetNear",
        ["SplitFaces"] = "FacesSplitNear", ["ExtendSheet"] = "SheetExtendedNear", ["UntrimFace"] = "FaceUntrimmedNear",
        ["Revolve"] = "RevolveNear, RevolveUntilNear", ["Rib"] = "RibsNear", ["Web"] = "RibsNear", ["Split"] = "BoolOpNear, SplitSortedNear",
        ["CutHole"] = "BoolOpNear", ["CutCounterBoreHole"] = "BoolOpNear", ["CutCounterSinkHole"] = "BoolOpNear",
        ["Draft"] = Later, ["FullRound"] = Later, ["Loft"] = Later, ["SurfaceLoft"] = Later, ["Pipe"] = Later, ["Sweep"] = Later, ["Section"] = Later, ["Thicken"] = Later,
        ["Project"] = Later, ["Sew"] = Later, ["MeshToSolid"] = Later, ["MeshToSolids"] = Later,
        ["ConnectEdges"] = Later, ["ConvexHull"] = Later, ["Enclose"] = Later, ["FillOutline"] = Later, ["FindRegions"] = Later, ["FromViews"] = Later, ["Interpolate"] = Later, ["Trace"] = Later,
        ["BoundingBox"] = Measures, ["Openings"] = Measures, ["ProjectPoints"] = Measures, ["ProjectWorkplane"] = Measures, ["TangentChain"] = Measures, ["ParentsOf"] = Measures,
        ["Edges"] = Measures, ["Faces"] = Measures, ["Shells"] = Measures, ["Solids"] = Measures, ["Vertices"] = Measures, ["Wires"] = Measures,
        ["EdgesDerivedFrom"] = Measures, ["FacesDerivedFrom"] = Measures, ["VerticesDerivedFrom"] = Measures, ["EdgesMadeBy"] = Measures, ["FacesMadeBy"] = Measures, ["VerticesMadeBy"] = Measures,
        ["Tagged"] = Measures, ["TaggedEdge"] = Measures, ["TaggedFace"] = Measures, ["TaggedVertex"] = Measures,
        ["Mirror"] = Moves, ["Scale"] = Moves,
    };

    [Fact]
    public void Every_public_operation_is_run_there_or_said_why_not()
    {
        // The operations' own class, and what a shape's own members make of it: not the makers of objects ("Make"), nor files
        static bool OfAShape(MethodInfo m) => !m.IsStatic ? typeof(IShape).IsAssignableFrom(m.DeclaringType)
            : m.GetParameters() is [var first, ..] && (typeof(IShape).IsAssignableFrom(first.ParameterType) || first.ParameterType.IsGenericParameter);
        static bool Makes(Type t) => t.IsGenericType && t.GetGenericTypeDefinition() == typeof(Result<>)
            && (typeof(IShape).IsAssignableFrom(t.GetGenericArguments()[0]) || t.GetGenericArguments()[0].IsGenericParameter || t.GetGenericArguments()[0].Name.StartsWith("ShapeList", StringComparison.Ordinal));
        var names = typeof(Part).Assembly.GetExportedTypes()
            .SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.Instance | BindingFlags.DeclaredOnly))
            .Where(m => m.DeclaringType == typeof(Kerf.Modeling.Operations) || (OfAShape(m) && Makes(m.ReturnType) && m.Name != "Make") || m.Name == "Clean")
            .Select(m => m.Name).Distinct().Order(StringComparer.Ordinal).ToList();
        string[] unsaid = [.. names.Except(PublicOperations.Keys)], gone = [.. PublicOperations.Keys.Except(names)];
        Assert.True(unsaid.Length == 0 && gone.Length == 0, $"not said: {string.Join(", ", unsaid)}; not there: {string.Join(", ", gone)}");
        // Every overload, by what its code calls: a new one of a listed name that goes round the gate is found here
        var round = new List<string>();
        foreach (var overload in typeof(Kerf.Modeling.Operations).GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly))
        {
            if (PublicOperations[overload.Name] is not (Later or Measures or Moves) and var works && !works.Split(", ").Any(Reached(overload).Contains))
                round.Add($"{overload.Name}({string.Join(", ", overload.GetParameters().Select(p => p.ParameterType.Name))})");
        }
        Assert.True(round.Count == 0, $"these don't run {nameof(InFrame)}: {string.Join("; ", round)}");
    }

    // The works marked NearOrigin that a method's code can come to, through the layer's own methods and the lambdas they make
    private static HashSet<string> Reached(MethodBase from)
    {
        var (found, met, open) = (new HashSet<string>(StringComparer.Ordinal), new HashSet<(Module, int)>(), new Stack<MethodBase>([from]));
        while (open.TryPop(out var method))
        {
            if (method.Module != typeof(Part).Module || !met.Add((method.Module, method.MetadataToken)))
                continue;
            if (method.GetCustomAttribute<NearOriginAttribute>() is not null)
            {
                found.Add(method.Name);
                continue;
            }
            if (method.GetMethodBody()?.GetILAsByteArray() is not { } code)
                continue;
            for (int at = 0; at < code.Length;)
            {
                var op = code[at] == 0xFE ? OpCodesByValue[(short)(0xFE00 | code[at + 1])] : OpCodesByValue[code[at]];
                at += op.Size;
                if (op.OperandType == System.Reflection.Emit.OperandType.InlineMethod)
                {
                    var type = method.DeclaringType is { IsGenericType: true } g ? g.GetGenericArguments() : null;
                    if (method.Module.ResolveMethod(BitConverter.ToInt32(code, at), type, method.IsGenericMethod ? method.GetGenericArguments() : null) is { } called)
                        open.Push(called);
                }
                at += op.OperandType switch
                {
                    System.Reflection.Emit.OperandType.InlineNone => 0,
                    System.Reflection.Emit.OperandType.ShortInlineBrTarget or System.Reflection.Emit.OperandType.ShortInlineI or System.Reflection.Emit.OperandType.ShortInlineVar => 1,
                    System.Reflection.Emit.OperandType.InlineVar => 2,
                    System.Reflection.Emit.OperandType.InlineI8 or System.Reflection.Emit.OperandType.InlineR => 8,
                    System.Reflection.Emit.OperandType.InlineSwitch => 4 + 4 * BitConverter.ToInt32(code, at),
                    _ => 4,
                };
            }
        }
        return found;
    }

    private static readonly Dictionary<short, System.Reflection.Emit.OpCode> OpCodesByValue = typeof(System.Reflection.Emit.OpCodes)
        .GetFields(BindingFlags.Public | BindingFlags.Static).Select(f => (System.Reflection.Emit.OpCode)f.GetValue(null)!).ToDictionary(o => o.Value);

    [Fact]
    public void Work_that_could_hold_on_to_a_place_is_refused()
    {
        var outside = ((Part)new Box(1, 1, 1)).Shape;
        Assert.Throws<LayerFaultException>(() => InFrame.Run(given => outside, WarningLog.OpenIn, outside));
    }

    /// <summary>
    /// The options given to those operations, by property: only those named here hold a place, and InFrame moves them. A property
    /// added is written here after asking whether it holds one.
    /// </summary>
    [Fact]
    public void Every_options_places_are_known()
    {
        static string Of(Type t) => t.Name + ": " + string.Join(", ", t.GetProperties(BindingFlags.Public | BindingFlags.Instance).Where(p => p.Name != "EqualityContract")
            .Select(p => p.Name + (typeof(IShape).IsAssignableFrom(Element(p.PropertyType)) || InFrame.HoldsAPlace(p.PropertyType) is not false ? $" ({Short(p.PropertyType)})" : "")).Order(StringComparer.Ordinal));
        static Type Element(Type t) => t.IsGenericType ? t.GetGenericArguments()[0] : t;
        static string Short(Type t) => t.IsGenericType ? t.Name.Split('`')[0] + " of " + t.GetGenericArguments()[0].Name : t.Name;
        Assert.Equal(
        [
            "ModelExtrudeOptions: BothDirections, Clean, Direction, EndOffset, ExtendTarget, MaxTaperDeviation, ReverseHoleTaper, RoundedCorners (ImmutableArray of Vertex), SecondAmount, SecondTaper, StartOffset, Taper, TaperCorners, Thin (ThinWall)",
            "ThinWall: InsideThickness, Join, OutsideThickness, Thickness",
            "ModelOffsetOptions: Closed, Join, MinEdgeLength, Openings (ImmutableArray of Face), Side, Tolerance",
            "ModelRevolveOptions: BothDirections, Clean, SecondAngle",
            "ModelRibOptions: BothDirections, Depth, ExtendEnds",
            "ModelFilletOptions: Section, TightCorners, Tolerance",
            "ChamferOptions: CheckResult, Mode, NarrowFaces, TightCorners, Tolerance, WorkLimitScale",
            "BooleanOptions: ApproximateSection, CheckInsideOutInputs, CheckResult, CoincidentFaces, FuzzyTolerance, Parallel, ParallelVolumes, SectionCurvesOnFaces, Simplify, UseOrientedBoxes",
        ], [Of(typeof(ModelExtrudeOptions)), Of(typeof(ThinWall)), Of(typeof(ModelOffsetOptions)), Of(typeof(ModelRevolveOptions)), Of(typeof(ModelRibOptions)),
            Of(typeof(ModelFilletOptions)), Of(typeof(Kerf.Fillets.ChamferOptions)), Of(typeof(BooleanOptions))]);
    }

    [Fact]
    public void An_argument_of_an_unknown_type_is_refused() =>
        Assert.Throws<LayerFaultException>(() => InFrame.Moved(new Version(1, 0), At(1, 2, 3)));

    [Fact]
    public void The_frame_is_for_parts_placed_far_off_alone()
    {
        Shape box = ((Part)new Box(20, 20, 10)).Shape;
        LocalFrame? For(params Shape[] shapes) => LocalFrame.For(shapes);
        Assert.Null(For(box));
        Assert.Null(For(box.Moved(At(1e4, 0, 0))));           // 333 times its size
        Assert.NotNull(For(box.Moved(At(4e4, 0, 0))));
        Assert.Null(For());
        Assert.Null(For(default(Shape)));
        // Drawn far off, alone and beside one placed there
        Shape drawn = box.Transformed(World(1e6).Transform, copyGeometry: true).Value.Shape;
        Assert.Null(For(drawn));
        Assert.Null(For(drawn.Moved(At(1, 2, 3))));
        Assert.Null(For(box.Moved(World(1e6)), drawn));
        // Two far apart are as large as they are apart
        Assert.Null(For(box, box.Moved(World(1e6))));
        // In whatever compound it is held
        Assert.NotNull(For(new Part([box.Moved(World(1e6))]).Shape));
        Assert.NotNull(For(new Part([box]).Shape.Moved(World(1e6))));
        var there = box.Moved(World(1e6));
        var frame = For(there)!;
        Assert.True(there.Moved(frame.Into).BoundsOrThrow().Maximum.DistanceTo(default) < 200);
        Assert.True(there.Moved(frame.Into).Moved(frame.Back).IsSame(there));
        using (frame.Use())
        {
            Assert.Null(For(box.Moved(World(1e6))));
            Assert.Equal("(1, 2, 3)", Formatting.Point(new Point3D(1, 2, 3) + frame.Into.Transform.TranslationPart));
        }
        Assert.Equal("(1, 2, 3)", Formatting.Point(new Point3D(1, 2, 3)));
    }

    // ---- far is near, moved ----

    private static Part P(Placement w, Part p) => new(p.Shape.Moved(w));
    private static Sketch K(Placement w, Sketch s) => new(s.Shape.Moved(w));
    private static Curve C(Placement w, Curve c) => new(c.Shape.Moved(w));
    private static Frame3D F(Placement w, Frame3D f) => f.Transformed(w.Transform);
    private static Axis3D A(Placement w, Axis3D a) => a.Transformed(w.Transform);
    private static Vector3D V(Placement w, double x, double y, double z) => new Vector3D(x, y, z).Transformed(w.Transform);
    private static T Get<T>(Result<T> r) => r.IsSuccess ? r.Value : throw new Xunit.Sdk.XunitException(r.Error!.ToString());
    private static Part Plate(Placement w) => P(w, new Box(30, 20, 10));
    private static bool Along(Placement w, Face f, double x, double y, double z) => f.NormalAt().Dot(V(w, x, y, z)) > 0.99;

    // One for each argument that holds a place, by itself where it can be, and each operation
    private static readonly Dictionary<string, Func<Placement, ModelShape>> Cases = new()
    {
        ["cut"] = w => Get(Plate(w).Subtract(P(w, new Cylinder(4, 30)))),
        ["cut by two"] = w => Get(Plate(w).Subtract([P(w, At(8, 0, 0) * (Part)new Cylinder(3, 30)), P(w, At(-8, 0, 0) * (Part)new Cone(4, 2, 30))])),
        ["fuse"] = w => Get(Plate(w).Add(P(w, At(5, 3, 6) * (Part)new Cylinder(4, 10)))),
        ["common"] = w => Get(Plate(w).Intersect(P(w, At(9, 6, 4) * (Part)new Sphere(8)))),
        ["sketch cut"] = w => Get(K(w, new Rectangle(30, 20)).Subtract(K(w, At(3, 2, 0) * (Sketch)new Circle(5)))),
        ["split by a plane"] = w => Get(Split(Plate(w), F(w, new Frame3D(new Point3D(2, 1, 1), new Direction3D(0.5, 0.2, 0.9))), Keep.Bottom)),
        ["split by a face"] = w => Get(Split([Plate(w).Shape], (Face)K(w, Placement.Rotation(D(20), D(10), D(0)) * (Sketch)new Rectangle(90, 90)).Faces()[0], Keep.Top)),
        ["clean"] = w =>
        {
            // The seam is there to be cleaned away, in a shape made near and placed
            var halves = Get(Split(Plate(Placement.Identity), new Frame3D(new Point3D(2, 0, 0), new Direction3D(1, 0, 0)), Keep.Both)).Solids();
            return P(w, new Part(BooleanOperations.Fuse(halves[0].AsShape(), halves[1].AsShape(), new() { Simplify = false }).Value.Shape)).Clean();
        },
        ["offset a part"] = w => Get(Offset(Plate(w), 2)),
        ["offset, an opening"] = w => { var p = Plate(w); return Get(Offset(p, 1, new ModelOffsetOptions { Openings = [.. p.Faces().Where(f => Along(w, f, 0, 0, 1))] })); },
        ["offset a sketch"] = w => Get(Offset(K(w, new Rectangle(30, 20)), 2)),
        ["offset a curve"] = w => Get(Offset(C(w, new Polyline([new(0, 0, 0), new(20, 0, 0), new(20, 10, 0)])), 2)),
        ["hollow, an opening"] = w => { var p = Plate(w); return Get(Hollow(p, -1, new ModelOffsetOptions { Openings = [.. p.Faces().Where(f => Along(w, f, 0, 0, 1))] })); },
        ["offset faces"] = w => { var p = Plate(w); return Get(OffsetFaces(p, p.Faces().Where(f => Along(w, f, 1, 0, 0)), 3)); },
        ["split faces by a curve"] = w => { var p = Plate(w); return Get(SplitFaces(p, p.Faces().Where(f => Along(w, f, 0, 0, 1)), C(w, At(3, 2, 5) * new Curve(new Circle(4).Edges())))); },
        ["split faces by a part"] = w => { var p = Plate(w); return Get(SplitFaces(p, p.Faces().Where(f => Along(w, f, 0, 0, 1)), P(w, At(9, 6, 4) * (Part)new Sphere(8)))); },
        ["extend a sheet"] = w =>
        {
            var k = K(w, new Rectangle(30, 20));
            return Get(ExtendSheet(k, k.Edges().MinBy(e => e.Center().DistanceTo(w.Transform * new Point3D(15, 0, 0))), 3));
        },
        ["untrim a face"] = w => { var k = K(w, Get(new Rectangle(30, 20).Subtract(At(3, 2, 0) * (Sketch)new Circle(5)))); return Get(UntrimFace(k, k.Faces()[0])); },
        ["extrude"] = w => Get(Extrude(K(w, new Rectangle(20, 10)), 7)),
        ["extrude, tapered, a corner rounded"] = w =>
        {
            var k = K(w, new Rectangle(20, 10));
            var corner = k.Vertices().MinBy(v => v.Point.DistanceTo(w.Transform * new Point3D(10, 5, 0)));
            return Get(Extrude(k, 7, new ModelExtrudeOptions { Taper = D(-5), TaperCorners = TaperCorners.Rounded, RoundedCorners = [corner] }));
        },
        ["extrude, a thin wall"] = w => Get(Extrude(C(w, new Polyline([new(0, 0, 0), new(20, 0, 0), new(20, 10, 0)])), 7, new ModelExtrudeOptions { Thin = ThinWall.Centered(2) })),
        ["extrude both ways"] = w => Get(Extrude(K(w, new Rectangle(20, 10)), 7, new ModelExtrudeOptions { SecondAmount = 3, StartOffset = 1 })),
        ["extrude along a direction"] = w => Get(Extrude(K(w, new Rectangle(20, 10)), 7, new ModelExtrudeOptions { Direction = V(w, 0.2, 0, 1) })),
        ["extrude up to"] = w => Get(Extrude(K(w, At(0, 0, -20) * (Sketch)new Circle(3)), Until.Next, P(w, At(2, 1, 0) * (Part)new Sphere(10)).Shape)),
        ["extrude up to, both ways"] = w => Get(Extrude(K(w, new Circle(3)), Until.Next,
            Get(P(w, At(0, 0, 20) * (Part)new Box(30, 30, 4)).Add(P(w, At(0, 0, -14) * (Part)new Box(30, 30, 4)))).Shape, new ModelExtrudeOptions { BothDirections = true })),
        ["revolve"] = w => Get(Revolve(K(w, At(12, 0, 0) * (Sketch)new Rectangle(8, 5)), A(w, Axis3D.YAxis), D(220), new ModelRevolveOptions { SecondAngle = D(30) })),
        ["revolve up to"] = w => Get(Revolve(K(w, At(12, 0, 0) * (Sketch)new Circle(3)), A(w, Axis3D.YAxis), Until.Next, P(w, At(0, 0, -6) * (Part)new Box(40, 40, 4)).Shape)),
        ["rib"] = w =>
        {
            var part = Get(P(w, new Box(30, 20, 4)).Add(P(w, At(-13, 0, 10) * (Part)new Box(4, 20, 20))));
            return Get(Rib(part, C(w, new Line(new(-11, 0, 16), new(12, 0, 2))), V(w, 0, 0, -1), 3));
        },
        ["chamfer"] = w => { var p = Plate(w); return Get(Chamfer(p, p.Edges().Take(4), 1.5)); },
        ["chamfer, from a face"] = w =>
        {
            var p = Plate(w);
            var top = p.Faces().Single(f => Along(w, f, 0, 0, 1));
            return Get(Chamfer(p, top.Edges(), 1, 2, reference: top));
        },
        ["chamfer corners"] = w => { var p = Plate(w); return Get(Chamfer(p, p.Vertices().Take(2), 2)); },
        ["chamfer a sketch"] = w => { var k = K(w, new Rectangle(30, 20)); return Get(Chamfer(k, k.Vertices().Take(2), 2)); },
        ["fillet"] = w => { var p = Plate(w); return Get(Fillet(p, p.Edges(), 2)); },
        ["fillet, from one radius to another"] = w => { var (one, other) = LongTopEdges(P(w, new Box(30, 20, 10)), w, out var p); return Get(Fillet(p, [new EdgeFillet(one, 1, 2.5), new EdgeFillet(other, 2)])); },
        ["fillet, a law along a chain"] = w => { var p = Rounded(w); return Get(Fillet(p, [ChainEdge(w, p)], RadiusLaw.Smooth(1, 2))); },
        ["fillet, a radius for each edge at the corners"] = w => EachItsOwn(w),
        ["fillet a sketch"] = w => { var k = K(w, new Rectangle(30, 20)); return Get(Fillet(k, k.Vertices(), 2)); },
        ["fillet a curve"] = w => { var c = C(w, new Polyline([new(0, 0, 0), new(20, 0, 0), new(20, 10, 0)])); return Get(Fillet(c, c.Vertices(), 2)); },
    };

    // The two long edges of the top, the one along y = -10 first
    private static (Edge One, Edge Other) LongTopEdges(Part made, Placement w, out Part part)
    {
        part = made;
        Edge Near(Point3D p) => made.Edges().MinBy(e => e.Center().DistanceTo(w.Transform * p));
        return (Near(new(0, -10, 5)), Near(new(0, 10, 5)));
    }

    // Two uprights of one side rounded, so that its top edges are a tangent chain; drawn near and placed
    private static Part Rounded(Placement w)
    {
        Part box = new Box(30, 20, 10);
        return P(w, Get(Fillet(box, box.Edges().Where(e => Math.Abs(e.Center().Z) < 0.1 && e.Center().Y < 0), 3)));
    }

    private static Edge ChainEdge(Placement w, Part p) => p.Edges().MinBy(e => e.Center().DistanceTo(w.Transform * new Point3D(0, -10, 5)));

    // Three edges at a corner, each with a radius of its own: what fills it doesn't quite reach the rounds, which is warned of
    private static Part EachItsOwn(Placement w)
    {
        var p = P(w, new Box(60, 40, 20));
        var corner = w.Transform * new Point3D(-30, -20, 10);
        EdgeFillet On(double x, double y, double z, double radius, double end)
        {
            var edge = p.Edges().MinBy(e => e.Center().DistanceTo(w.Transform * new Point3D(x, y, z)));
            return edge.PositionAt(0).DistanceTo(corner) < 1 ? new(edge, radius, end) : new(edge, end, radius);
        }
        return Get(Fillet(p, [On(0, -20, 10, 3, 5), On(-30, 0, 10, 4, 4.5), On(-30, -20, 0, 1, 5)]));
    }

    /// <summary>A fillet's radii by edge or law: its warnings and refusals name the places the caller knows, and its positions along a
    /// chain, radii and limits are what they are near the origin.</summary>
    [Fact]
    public void A_varying_fillet_says_far_off_what_it_says_near()
    {
        var by = At(40000, -20000, 60000);
        Assert.NotNull(LocalFrame.For([P(by, new Box(30, 20, 10)).Shape]));
        static string Shifted(string message) => Regex.Replace(message, @"\((-?[\d.]+), (-?[\d.]+), (-?[\d.]+)\)", m =>
        {
            double Of(int i, double d) => double.Parse(m.Groups[i].Value, System.Globalization.CultureInfo.InvariantCulture) + d;
            return string.Create(System.Globalization.CultureInfo.InvariantCulture, $"({Of(1, 40000):G6}, {Of(2, -20000):G6}, {Of(3, 60000):G6})");
        });
        // How near a round is to its ball's surface is a figure of rounding
        static string Told(string message) => Regex.Replace(message, @"within [\d.E+-]+", "within");

        var (near, far) = (EachItsOwn(Placement.Identity).Warnings, EachItsOwn(by).Warnings);
        Assert.Contains(near, d => d.Code == FilletDiagnostics.CornerPatched && Shifted(d.Message) != d.Message);
        Assert.Equal(near.Select(d => $"{d.Code} {Told(Shifted(d.Message))}"), far.Select(d => $"{d.Code} {Told(d.Message)}"));
        Assert.All(far.SelectMany(d => d.Shapes).Where(s => s.IsVertex()), v => Assert.True(v.BoundsOrThrow().Center.X > 39000));

        Result<Part> Refused(Placement w) { var p = Rounded(w); return Fillet(p, [ChainEdge(w, p)], RadiusLaw.Linear(1, 25)); }
        var (no, noFar) = (Refused(Placement.Identity), Refused(by));
        Assert.True(no.IsFailure && noFar.IsFailure);
        Assert.NotEqual(no.Error!.Message, Shifted(no.Error.Message));
        Assert.Equal(Shifted(no.Error.Message), noFar.Error!.Message);
        foreach (var (a, b) in no.Diagnostics.Zip(noFar.Diagnostics))
        {
            Assert.Equal((a.Code, Shifted(a.Message)), (b.Code, b.Message));
            Assert.Equal(a.TryGetValue(DiagnosticValue.Limit, out double one), b.TryGetValue(DiagnosticValue.Limit, out double other));
            Assert.Equal(one, other, 1e-9);
        }
    }

    public static TheoryData<string, double> FarCases
    {
        get
        {
            var data = new TheoryData<string, double>();
            foreach (var name in Cases.Keys)
                foreach (double far in new[] { 1e6, 1e8 })
                    data.Add(name, far);
            return data;
        }
    }

    [Theory]
    [MemberData(nameof(FarCases))]
    public void Far_is_near_moved(string name, double far)
    {
        var world = World(far);
        var (near, there) = (Cases[name](Placement.Identity), Cases[name](world));
        Assert.True(there.IsValid);
        Assert.Equal(near.GetType(), there.GetType());
        Assert.Equal((near.Solids().Count, near.Faces().Count, near.Edges().Count, near.Vertices().Count), (there.Solids().Count, there.Faces().Count, there.Edges().Count, there.Vertices().Count));
        // Read where it was drawn: the figures of the far coordinates themselves are rounded
        var home = there.Shape.Moved(world.Inverted());
        double tolerance = 1e-6 + 40 * 2.3e-16 * far;
        double Size(Shape s) => near.Dim switch { 3 => s.Volume, 2 => s.Area, _ => s.Edges().Sum(e => e.Length) };
        Assert.Equal(Size(near.Shape), Size(home), 1e-8 * Size(near.Shape) + 100 * tolerance);
        foreach (var vertex in home.Vertices())
            Assert.True(near.Vertices().Min(v => v.Point.DistanceTo(vertex.Point)) < tolerance, $"no vertex of the near one is at {vertex.Point}");
        // Nothing of it was drawn far off: a further operation has a frame too
        Assert.NotNull(LocalFrame.For([there.Shape]));
        Assert.True(there.Vertices().Max(v => v.Tolerance) <= 2 * near.Vertices().Max(v => v.Tolerance) + 1e-12);
        // How it was made, how sure it is, and what was said
        Assert.Equal(near.Assurance.Class, there.Assurance.Class);
        Assert.Equal(near.Warnings.Select(w => w.Code), there.Warnings.Select(w => w.Code));
        Assert.Equal(near.History is null, there.History is null);
        if (near.History is { } record)
        {
            static (int, int, int) Count(ModelHistory h) => (h.ToHistory().Entries.Count(e => e.Kind == ShapeHistoryKind.Modified), h.ToHistory().Entries.Count(e => e.Kind == ShapeHistoryKind.Generated),
                                                             h.ToHistory().Entries.Count(e => e.Kind == ShapeHistoryKind.Removed));
            Assert.Equal(Count(record), Count(there.History!));
        }
    }

    // ---- a result's placement is what it would have been without the frame ----

    // Every public member that reads a shape's placement, sets it, or works from it, by its name. What each gives is read as
    // figures: of the shape given back, its placement and its vertices
    private static readonly Dictionary<string, Func<Shape, object?>> PlacementMembers = new()
    {
        ["Placement"] = s => s.Placement,
        ["Position"] = s => s.Position,
        ["Orientation"] = s => s.Placement.ToEulerAngles() is var (a, b, c) ? new Vector3D(a.Degrees, b.Degrees, c.Degrees) : null,
        ["Located"] = s => s.Located(At(1, 2, 3)),
        ["Moved"] = s => s.Moved(At(1, 2, 3) * Placement.Rotation(D(10), D(20), D(30))),
        ["WithPosition"] = s => s.WithPosition(default),
        ["WithEulerAngles"] = s => s.WithEulerAngles(D(10), D(20), D(30)),
        ["Rotated"] = s => s.Rotated(Axis3D.ZAxis, D(35)),
        ["Rotated, the geometry"] = s => s.Rotated(Axis3D.ZAxis, D(35), transformGeometry: true),
        ["Translated"] = s => s.Translated(new Vector3D(3, 4, 5)),
        ["Translated, the geometry"] = s => s.Translated(new Vector3D(3, 4, 5), transformGeometry: true),
        ["Mirrored"] = s => s.Mirrored(Frame3D.YZ),
        ["Scaled"] = s => ShapeOperations.Scaled(s, 2),
        ["Scaled, each way"] = s => ShapeOperations.Scaled(s, new Vector3D(1, 2, 3)),
        ["TransformGeometry"] = s => ShapeOperations.TransformGeometry(s, new GeneralTransform3D()),
        ["TransformShape"] = s => ShapeOperations.TransformShape(s, new GeneralTransform3D()),
        ["Scale"] = s => Scale(ModelShape.For(s), 2).Shape,
        ["Mirror"] = s => Mirror(ModelShape.For(s), Frame3D.YZ).Shape,
        ["a model shape's Position"] = s => ModelShape.For(s).Position,
        ["a model shape's WithPosition"] = s => ModelShape.For(s).WithPosition(default).Shape,
        ["a model shape's WithEulerAngles"] = s => ModelShape.For(s).WithEulerAngles(D(10), D(20), D(30)).Shape,
        ["a model shape's Located"] = s => ModelShape.For(s).Located(At(1, 2, 3)).Shape,
        ["Transformed"] = s => s.Transformed(At(1, 2, 3).Transform).Value.Shape,
        ["Transformed, a copy"] = s => s.Transformed(At(1, 2, 3).Transform, copyGeometry: true).Value.Shape,
    };

    private static double[]? Figures(Func<Shape, object?> member, Shape s)
    {
        object? given;
        try
        {
            given = member(s);
        }
        catch (Exception e) when (e is not OutOfMemoryException)
        {
            return null; // One that refuses this kind of shape refuses it both ways
        }
        static double[] Of(Placement p)
        {
            var (o, x, z) = (p.Origin, p.Frame.XDirection, p.Frame.ZDirection);
            return [o.X, o.Y, o.Z, x.X, x.Y, x.Z, z.X, z.Y, z.Z];
        }
        static double[] Points(Shape shape)
        {
            var points = shape.Vertices().Select(v => v.Point).ToList();
            return points.Count == 0 ? [] : [points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z),
                points.Max(p => p.X), points.Max(p => p.Y), points.Max(p => p.Z), points.Min(p => p.X), points.Min(p => p.Y), points.Min(p => p.Z)];
        }
        return given switch
        {
            Placement p => Of(p),
            Point3D p => [p.X, p.Y, p.Z],
            Vector3D v => [v.X, v.Y, v.Z],
            Shape shape => [.. Of(shape.Placement), .. Points(shape)],
            _ => throw new InvalidOperationException("not read: " + given),
        };
    }

    // The same operation without the frame: none is opened inside another
    private static T WithoutFrame<T>(Func<T> work)
    {
        using var other = LocalFrame.For([((Part)new Box(1, 1, 1)).Shape.Moved(At(1e6, 0, 0))])!.Use();
        return work();
    }

    // The kernel copies a part far off for a radius that varies, and so far off, without the frame, its placements are all lost: those
    // of these are compared with the near result's below
    private static readonly string[] Varying = [.. Cases.Keys.Where(k => k.StartsWith("fillet, ", StringComparison.Ordinal))];

    public static TheoryData<string> CaseNames => [.. Cases.Keys.Except(Varying)];

    public static TheoryData<string> VaryingNames => [.. Varying];

    /// <summary>What a fillet of varying radii gives far off is placed as near the origin: what was the part's by the part's placement, and
    /// what was made by none.</summary>
    [Theory]
    [MemberData(nameof(VaryingNames))]
    public void A_varying_fillet_is_placed_as_near_the_origin(string name)
    {
        Placement home = At(5, 6, 7), far = World(2.5e5), there = far * home.Inverted();
        var (near, made) = (Cases[name](home).Shape, Cases[name](far).Shape);
        Assert.NotNull(LocalFrame.For([made]));
        static List<Shape> All(Shape s) => [s, .. s.Solids().Select(x => (Shape)x), .. s.Shells().Select(x => (Shape)x), .. s.Faces().Select(x => (Shape)x),
            .. s.Wires().Select(x => (Shape)x), .. s.Edges().Select(x => (Shape)x), .. s.Vertices().Select(x => (Shape)x)];
        var (ones, others) = (All(near), All(made));
        Assert.Equal(ones.Count, others.Count);
        foreach (var (one, other) in ones.Zip(others))
        {
            Assert.True((there.Transform * one.BoundsOrThrow().Center).DistanceTo(other.BoundsOrThrow().Center) < 20, "another order");
            var expected = one.Placement.IsIdentity ? Placement.Identity : there * one.Placement;
            Assert.Equal(one.Placement.IsIdentity, other.Placement.IsIdentity);
            Assert.True(expected.Origin.IsNear(other.Placement.Origin, 1e-6), $"{name}, {one.Type}: {other.Placement.Origin}, not {expected.Origin}");
        }
    }

    [Theory]
    [MemberData(nameof(CaseNames))]
    public void Every_shape_of_a_result_is_placed_as_without_the_frame(string name)
    {
        int compared = 0;
        var wrong = new List<string>();
        foreach (var world in (Placement[])[World(2.5e5), At(1.5e5, 0, 0), At(0, 3e5, 0)])
        {
            var made = Cases[name](world);
            Assert.NotNull(LocalFrame.For([made.Shape]));
            var expected = WithoutFrame(() => Cases[name](world));
            var differ = Differing(name, made.Shape, expected.Shape);
            // And of a further operation on it, moved about between
            if (differ is { Count: 0 } && made.Dim == 3)
                differ = Differing(name + ", cut again", Again(made, world), WithoutFrame(() => Again(expected, world))) ?? [];
            if (differ is null)
                continue;
            compared++;
            wrong.AddRange(differ);
            // Which way up a 2D fillet takes its plane, and with it where it puts its edges, turns on rounding, near the origin
            // too: one place where the two agree is enough
            if (differ.Count == 0 && name is "fillet a curve" or "fillet a sketch")
                wrong.Clear();
        }
        Assert.True(compared > 0 && wrong.Count == 0, $"{name}: compared at {compared}, {wrong.Count} differ: {string.Join("; ", wrong.Distinct().Take(4))}");

        static Shape Again(ModelShape s, Placement w)
        {
            var moved = new Part(s.Shape).Moved(At(5, 6, 7));
            return Get(moved.Subtract(At(5, 6, 7) * P(w, At(4, 3, 0) * (Part)new Cylinder(1, 90)))).Shape;
        }
    }

    // A further step on a part whose rounded uprights were made in a frame, so that the shift is in the place of their surfaces
    private static readonly Dictionary<string, Func<Placement, Part, ModelShape>> Further = new()
    {
        ["hollow, an opening"] = (w, p) => Get(Hollow(p, -1, new ModelOffsetOptions { Openings = [.. p.Faces().Where(f => Along(w, f, 0, 0, 1))] })),
        ["hollow"] = (w, p) => Get(Hollow(p, -1)),
        ["hollow, outward"] = (w, p) => Get(Hollow(p, 1, new ModelOffsetOptions { Openings = [.. p.Faces().Where(f => Along(w, f, 0, 0, 1))] })),
        ["offset"] = (w, p) => Get(Offset(p, 1)),
        ["offset inward"] = (w, p) => Get(Offset(p, -1)),
        ["offset faces"] = (w, p) => Get(OffsetFaces(p, p.Faces().Where(f => Along(w, f, 0, 0, 1)), 3)),
        ["chamfer"] = (w, p) => Get(Chamfer(p, p.Faces().Single(f => Along(w, f, 0, 0, 1)).Edges(), 0.5)),
        ["fillet"] = (w, p) => Get(Fillet(p, p.Faces().Single(f => Along(w, f, 0, 0, 1)).Edges(), 0.5)),
        ["cut"] = (w, p) => Get(p.Subtract(P(w, At(13, 8, 0) * (Part)new Cylinder(3, 30)))),
        ["split"] = (w, p) => Get(Split(p, F(w, new Frame3D(new Point3D(13.5, 1, 1), new Direction3D(1, 0.1, 0))), Keep.Bottom)),
        ["thicken a rounded face"] = (w, p) => Get(Thicken(p.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder), 1)),
    };

    public static TheoryData<string> FurtherNames => [.. Further.Keys];

    /// <summary>The second review's: an algorithm that takes the place of a face's surface for the face's own showed the shift of
    /// an earlier step's frame.</summary>
    [Theory]
    [MemberData(nameof(FurtherNames))]
    public void A_step_after_a_fillet_is_placed_as_without_the_frame(string name)
    {
        int compared = 0;
        var wrong = new List<string>();
        foreach (var world in (Placement[])[At(61000, -70000, 38000), At(1.5e5, 0, 0), World(2.5e5)])
        {
            ModelShape Made()
            {
                var plate = Get(P(world, new Box(30, 20, 10)).Subtract(P(world, new Cylinder(4, 30))));
                var up = world.Transform * new Vector3D(0, 0, 1);
                var uprights = plate.Edges().Where(e => e.GeometryKind == GeometryKind.Line
                    && Math.Abs(new Vector3D(e.Vertices()[0].Point, e.Vertices()[1].Point).Dot(up)) > 9 && e.Center().DistanceTo(world.Transform * default(Point3D)) > 15).ToList();
                Assert.Equal(4, uprights.Count);
                return Further[name](world, Get(Fillet(plate, uprights, 2)));
            }
            if (Differing(name, Made().Shape, WithoutFrame(Made).Shape) is not { } differ)
                continue;
            compared++;
            wrong.AddRange(differ);
        }
        Assert.True(compared > 0 && wrong.Count == 0, $"{name}: compared at {compared}, {wrong.Count} differ: {string.Join("; ", wrong.Distinct().Take(4))}");
    }

    private static string Said(Func<Shape, object?>? member, Shape s) =>
        member is null ? "" : string.Join(" ", (Figures(member, s) ?? []).Select(f => f.ToString("G9", System.Globalization.CultureInfo.InvariantCulture)));

    // Which of the shapes of the one are placed as none of the other's; null where the other has edges left in two, as without the
    // frame some have, so that there is no telling
    private static List<string>? Differing(string name, Shape made, Shape expected)
    {
        const double tolerance = 1e-5;
        if ((made.Faces().Count, made.Edges().Count, made.Vertices().Count) != (expected.Faces().Count, expected.Edges().Count, expected.Vertices().Count))
            return null;
        var wrong = new List<string>();
        foreach (var (kind, ours, theirs) in ((string, IEnumerable<Shape>, IEnumerable<Shape>)[])[
            ("the result", [made], [expected]),
            ("solid", made.Solids().Select(s => (Shape)s), expected.Solids().Select(s => (Shape)s)),
            ("shell", made.Shells().Select(s => (Shape)s), expected.Shells().Select(s => (Shape)s)),
            ("face", made.Faces().Select(s => (Shape)s), expected.Faces().Select(s => (Shape)s)),
            ("wire", made.Wires().Select(s => (Shape)s), expected.Wires().Select(s => (Shape)s)),
            ("edge", made.Edges().Select(s => (Shape)s), expected.Edges().Select(s => (Shape)s)),
            ("vertex", made.Vertices().Select(s => (Shape)s), expected.Vertices().Select(s => (Shape)s))])
        {
            var others = theirs.ToList();
            var figures = new Dictionary<(string, int), double[]?>();
            foreach (var shape in ours)
            {
                // The same one in the other: by its middle and size, then by what most members give
                string[] best = ["nothing there"];
                int nearest = 0;
                for (int i = 0; i < others.Count && best.Length > 0; i++)
                {
                    var differ = new List<string>();
                    foreach (var (member, read) in PlacementMembers)
                    {
                        if (!figures.TryGetValue((member, i), out var theirsRead))
                            figures[(member, i)] = theirsRead = Figures(read, others[i]);
                        var oursRead = Figures(read, shape);
                        if (oursRead?.Length != theirsRead?.Length || oursRead is not null && oursRead.Zip(theirsRead!).Any(p => !(Math.Abs(p.First - p.Second) <= tolerance)))
                            differ.Add(member);
                    }
                    if (i == 0 || differ.Count < best.Length)
                        (best, nearest) = ([.. differ], i);
                }
                if (best.Length > 0)
                    wrong.Add($"{kind}: {string.Join(", ", best)}; for its {best[0]} [{Said(PlacementMembers.GetValueOrDefault(best[0]), shape)}], without [{(others.Count == 0 ? "" : Said(PlacementMembers.GetValueOrDefault(best[0]), others[nearest]))}]");
            }
        }
        return [.. wrong.Select(w => name + ", " + w)];
    }

    /// <summary>A public member that reads or sets a placement, added, is compared above too, or is said here to work from the
    /// geometry alone.</summary>
    [Fact]
    public void Every_member_that_works_from_a_placement_is_compared()
    {
        string[] fromGeometry = ["CenterPlacement", "PlacementAt", "Placements", "DistributePlacements", "PositionAt", "Positions"];
        var name = new Regex("^(get_)?(Placement|Position|Located|Moved|With(Position|Euler)|Rotated|Translated|Mirrored?$|Scaled?$|Transform(Geometry|Shape|ed)$|CenterPlacement|DistributePlacements)");
        var found = typeof(Part).Assembly.GetExportedTypes().Concat(typeof(ShapeOperations).Assembly.GetExportedTypes()).Distinct()
            .Where(t => t.IsAbstract && t.IsSealed).SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => m.GetParameters() is [var first, ..] && (typeof(IShape).IsAssignableFrom(first.ParameterType) || first.ParameterType.IsGenericParameter))
            .Select(m => m.Name).Where(n => name.IsMatch(n)).Select(n => n.Replace("get_", "", StringComparison.Ordinal)).Distinct().Order(StringComparer.Ordinal).ToList();
        Assert.NotEmpty(found);
        string[] missed = [.. found.Except(fromGeometry).Where(n => !PlacementMembers.Keys.Any(k => k.Split(',')[0] == n))];
        Assert.True(missed.Length == 0, string.Join(", ", missed));
    }

    /// <summary>The review's own: a hollow box 39 m off, scaled, put at the origin and turned.</summary>
    [Fact]
    public void A_far_hollow_scales_and_turns_about_the_origin()
    {
        var made = Get(Hollow(P(At(39000, 0, 0), new Box(30, 20, 10)), -1));
        Assert.NotNull(LocalFrame.For([made.Shape]));
        Assert.True(made.Position.IsNear(default));
        Assert.Equal(78000, Scale(made, 2).Shape.BoundsOrThrow().Center.X, 1e-6);
        Assert.Equal(39000, made.WithPosition(default).Shape.BoundsOrThrow().Center.X, 1e-6);
        Assert.True(made.WithEulerAngles(D(0), D(0), D(90)).Shape.BoundsOrThrow().Center.IsNear(new Point3D(0, 39000, 0), 1e-6));
        Assert.All(made.Solids(), s => Assert.True(((Shape)s).Placement.IsIdentity));
    }

    /// <summary>Written and read, copied, and made from its text, a result is the same shape where it is.</summary>
    [Theory]
    [InlineData("cut")]
    [InlineData("fillet")]
    [InlineData("offset a part")]
    public void A_result_is_written_where_it_is(string name)
    {
        var made = Cases[name](World(1e5));
        var expected = WithoutFrame(() => Cases[name](World(1e5)));
        foreach (var through in (string[])["brep", "step", "a copy"])
        {
            using var stream = new MemoryStream();
            if (through == "brep")
                Assert.True(Exporters3D.ExportBrep(made, stream).IsSuccess);
            else if (through == "step")
                Assert.True(Exporters3D.ExportStep(made, stream).IsSuccess);
            stream.Position = 0;
            var read = through switch
            {
                "brep" => Get(Importers.ImportBrep(stream)).Shape,
                "step" => Get(Importers.ImportStep(stream)).Shape,
                _ => made.Shape.Transformed(Transform3D.Identity, copyGeometry: true).Value.Shape,
            };
            Assert.True(read.IsValid);
            Assert.True(read.BoundsOrThrow().Center.IsNear(expected.Shape.BoundsOrThrow().Center, 1e-6));
            Assert.Equal(expected.Volume, read.Volume, 1e-3);
            Assert.Equal(made.Vertices().Count, read.Vertices().Count);
        }
    }

    [Fact]
    public void Near_the_origin_and_drawn_far_off_nothing_is_moved()
    {
        foreach (var part in (Part[])[new Box(30, 20, 10), P(At(300, -200, 90), new Box(30, 20, 10)), new Part(((Part)new Box(30, 20, 10)).Shape.Transformed(World(1e6).Transform, copyGeometry: true).Value.Shape)])
        {
            var middle = part.Shape.BoundsOrThrow().Center;
            var cut = Get(part.Subtract(Placement.Translation(middle.ToVector()) * (Part)new Box(4, 5, 90)));
            // What the Boolean made has no placement of its own
            Assert.Contains(cut.Faces(), f => f.Placement.IsIdentity);
        }
    }

    // ---- what it was, it stays ----

    [Theory]
    [InlineData(0)]
    [InlineData(1e6)]
    [InlineData(1e8)]
    public void What_a_cut_leaves_alone_is_the_same(double far)
    {
        var w = World(far);
        // Two blocks sharing a face, of one making; a cylinder through the first, clear of the neighbour's
        var pair = new Part(BooleanOperations.Partition([Plate(w).Shape, P(w, At(0, 0, 10) * (Part)new Box(30, 20, 10)).Shape]).Value.Shape);
        var (part, neighbour) = (new Part(pair.Solids()[0]), new Part(pair.Solids()[1]));
        var side = part.Faces().Single(f => Along(w, f, 1, 0, 0));
        var end = part.Faces().Single(f => Along(w, f, 0, 0, -1));
        part = part.WithTag("side", side).WithTag("end", end);
        var cut = Get(part.Subtract(P(w, new Cylinder(4, 90))));

        Assert.Equal(4, cut.Faces().Count(f => part.Faces().Any(g => g.IsSame(f))));
        Assert.True(Get(cut.Tagged("side")).Single().IsSame(side));
        Assert.Single(Get(cut.Tagged("end")));
        Assert.Equal(4, cut.Edges().Count(e => neighbour.Edges().Any(g => g.IsSame(e))));
        // The record starts from the part, and names the faces it cut
        Assert.True(cut.History!.ExistingInputs.Single().IsSame(part.Shape.Solids()[0]) || cut.History!.ExistingInputs.Single().IsSame(part.Shape));
        Assert.Single(cut.History!.Modified(end));
        Assert.Contains(cut.Faces(), f => f.IsSame(cut.History!.Modified(end)[0]));
        // Only the bore is the cut's own
        Assert.Single(Get(cut.FacesMadeBy(cut)));
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e8)]
    public void A_hundred_steps_gather_nothing(double far)
    {
        var w = World(far);
        var part = P(w, new Box(220, 30, 10));
        var first = part.Faces().Single(f => Along(w, f, 0, 0, -1));
        var side = part.Faces().Single(f => Along(w, f, 0, 1, 0));
        int links = 0;
        for (int i = 0; i < 50; i++)
        {
            // There: a boss, and back: the boss taken off again
            var boss = P(w, At(-105 + 4.2 * i, 0, 7) * (Part)new Cylinder(1.5, 8));
            part = Get(part.Add(boss));
            part = Get(part.Subtract(P(w, At(-105 + 4.2 * i, 0, 10) * (Part)new Box(3.5, 3.5, 10))));
            if (i == 0)
                links = Most(part);
        }
        Assert.True(part.IsValid);
        Assert.Equal(6, part.Faces().Count);
        Assert.Equal(66000, part.Volume, 1e-3);
        Assert.Contains(part.Faces(), f => f.IsSame(first));
        Assert.Contains(part.Faces(), f => f.IsSame(side));
        Assert.True(part.Vertices().Max(v => v.Tolerance) <= 1e-7);
        // No placement of placements either: as few as after one step
        Assert.InRange(Most(part), 0, links);
        Assert.InRange(links, 0, 4);

        static int Most(Part part) => part.Faces().Select(f => (Shape)f).Concat(part.Edges().Select(e => (Shape)e)).Concat(part.Vertices().Select(v => (Shape)v))
            .Max(s => Links(s.Placement));
        static int Links(Placement p)
        {
            int n = 0;
            for (; !p.IsIdentity; p = p.NextLocation())
                n++;
            return n;
        }
    }

    // ---- a chamfer that can't be built near the origin (decision 95856) ----

    // Lofts whose top edge can be chamfered where they are and not near the origin. The volume is the loft's less what
    // the chamfer takes, integrated from the loft's walls: at each angle, the corner cut by the straight line between its two edges
    [Theory]
    [InlineData(30, 20, 25, 8, 3, 150e3, 9441.44533)]
    [InlineData(24, 24, 30, 7, 2, 50e3, 10245.05122)]
    public void A_chamfer_that_fails_near_the_origin_is_made_where_the_part_is(double length, double width, double height, double radius, double size, double far, double volume)
    {
        var part = At(far, 0, 0) * Loft([new Rectangle(length, width), At(0, 0, height) * (Sketch)new Circle(radius)]).Value.Part;
        Assert.NotNull(LocalFrame.For([part.Shape]));
        var made = Chamfer(part, TopEdges(part, height), size);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        // Said of the chamfer made, once: not of the first try as well
        Assert.Equal([ModelingDiagnostics.ToleranceApplied], made.Diagnostics.Select(d => d.Code));
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume, made.Value.Volume, 1e-3);
        Assert.Equal(12, made.Value.Faces().Count);
    }

    // Near the origin, at (16, 16, 16), the fuse of its faces looks for where two edges side by side meet for minutes, which its work budget now
    // stops (decision 95857); a part of the budget here, to be quick
    [Fact]
    public void A_chamfer_whose_work_is_spent_near_the_origin_is_made_where_the_part_is()
    {
        // A limit no other test has, as the trace hears them all
        const int limit = 1_013;
        var budgets = new System.Collections.Concurrent.ConcurrentQueue<(bool Spent, long Steps, long Reported)>();
        void Heard(ChamferMeet.Budget budget)
        {
            if (budget.Limit == limit)
                budgets.Enqueue((budget.Spent, budget.Steps, budget.Reported));
        }
        var part = At(170e3, 170e3, 170e3) * Loft([new Rectangle(30, 20), At(0, 0, 25) * (Sketch)new Circle(8)]).Value.Part;
        Result<Part> made;
        ChamferMeet.s_budgetTrace += Heard;
        try
        {
            made = Chamfer(part, TopEdges(part, 170e3 + 25), 3, new ChamferOptions { WorkLimitScale = limit / 100_000.0 });
        }
        finally
        {
            ChamferMeet.s_budgetTrace -= Heard;
        }
        // Spent by one search, whose worth is what the failure says
        Assert.True(budgets.TryPeek(out var first) && first.Spent && first.Steps < limit && first.Reported > limit, $"{budgets.Count} constructions, {first}");
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Assert.Equal([ModelingDiagnostics.ToleranceApplied], made.Diagnostics.Select(d => d.Code));
        Assert.True(made.Value.IsValid);
        Assert.Equal(9441.44533, made.Value.Volume, 1e-3);
    }

    [Fact]
    public void A_chamfer_that_fails_in_both_places_is_refused_as_near_the_origin()
    {
        var part = At(170e3, 170e3, 170e3) * Loft([new Rectangle(20, 14), At(0, 0, 18) * (Sketch)new Circle(12)]).Value.Part;
        Assert.NotNull(LocalFrame.For([part.Shape]));
        var made = Chamfer(part, TopEdges(part, 170e3 + 18), 1);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.ChamferFailed, made.Error!.Code);
        Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.ChamferFailed);
    }

    private static Edge[] TopEdges(Part part, double z) => [.. part.Edges().Where(e => new[] { 0, 0.37, 0.5, 0.81, 1 }.All(u => Math.Abs(e.PositionAt(u).Z - z) < 1e-5))];

    private static readonly DiagnosticCode Near = new("test.near"), Here = new("test.here");

    // What OrInPlace gives, each try raising a warning first, and how often the second was made
    private static (Result<Part> Made, int Again) Tried(Func<Exception>? near, Func<Exception>? here)
    {
        int again = 0;
        Made Try(DiagnosticCode code, Func<Exception>? fails)
        {
            WarningLog.Raise(code, code.Value);
            return fails is null ? new Made([new Box(1, 2, 3).Shape], static s => new Part(s), null, CreditRule.Carry, "Chamfer") : throw fails();
        }
        var made = Failures.Try(() => (Part)Kerf.Modeling.Operations.OrInPlace(() => Try(Near, near), () => { again++; return Try(Here, here); }).Object());
        return (made, again);
    }

    [Fact]
    public void Only_what_was_said_of_the_chamfer_given_is_kept()
    {
        static Func<Exception> Fails(string message) => () => Failures.Expected(ModelingDiagnostics.ChamferFailed, message);
        var (made, again) = Tried(null, null);
        Assert.Equal((0, true), (again, made.IsSuccess));
        Assert.Equal([Near], made.Diagnostics.Select(d => d.Code));

        (made, again) = Tried(Fails("near"), null);
        Assert.Equal((1, true), (again, made.IsSuccess));
        Assert.Equal([Here], made.Diagnostics.Select(d => d.Code));
        Assert.Equal([Here], made.Value.Warnings.Select(d => d.Code));

        (made, again) = Tried(Fails("near"), Fails("here"));
        Assert.Equal((1, true), (again, made.IsFailure));
        Assert.Equal([Near, ModelingDiagnostics.ChamferFailed], made.Diagnostics.Select(d => d.Code));
        Assert.Equal("near", made.Error!.Message);
    }

    [Fact]
    public void A_chamfer_no_place_would_change_is_not_tried_twice()
    {
        foreach (var code in new[] { FilletDiagnostics.TooLarge, FilletDiagnostics.ReachesFeature, FilletDiagnostics.TangentEnd,
                                     FilletDiagnostics.SelfIntersecting, FilletDiagnostics.OffDistance, FilletDiagnostics.OffRound, FilletDiagnostics.NotRounded })
        {
            var (made, again) = Tried(() => Failures.Expected(ModelingDiagnostics.ChamferFailed, "near", [Diagnostic.Error(code, "why")]), null);
            Assert.Equal((0, true), (again, made.IsFailure));
            Assert.Equal([Near, ModelingDiagnostics.ChamferFailed, code], made.Diagnostics.Select(d => d.Code));
        }
        foreach (var code in new[] { ModelingDiagnostics.ForeignSelection, ModelingDiagnostics.NoSolution })
            Assert.Equal(0, Tried(() => Failures.Expected(code, "near"), null).Again);
        foreach (var code in new[] { FilletDiagnostics.Failed, DiagnosticCode.InvalidResult, FilletDiagnostics.WorkLimitReached })
            Assert.Equal(1, Tried(() => Failures.Expected(ModelingDiagnostics.ChamferFailed, "near", [Diagnostic.Error(code, "why")]), null).Again);
        Assert.Throws<OperationCanceledException>(() => Tried(() => new OperationCanceledException(), null));
        Assert.Throws<ArgumentException>(() => Tried(() => new ArgumentException("near"), null));
        Assert.Throws<OperationCanceledException>(() => Tried(() => Failures.Expected(ModelingDiagnostics.ChamferFailed, "near"), () => new OperationCanceledException()));
    }

    // ---- what it says ----

    [Fact]
    public void A_failure_says_where_and_names_the_parts_own_shapes()
    {
        // 40 m off, where a coordinate is still said to a tenth
        var w = At(40000, 0, -300);
        var part = Plate(w);
        Assert.NotNull(LocalFrame.For([part.Shape]));
        var corner = part.Vertices().Single(v => v.Point.IsNear(new Point3D(40015, 10, -295)));
        var made = Chamfer(part, [corner], 40);
        Assert.True(made.IsFailure);
        Assert.Contains("(40015, 10, -295)", made.Error!.Message, StringComparison.Ordinal);
        Assert.True(made.Error.Shapes[0].IsSame(corner));
        Assert.Contains(part.Edges(), e => e.IsSame(made.Error.Shapes[1]));

        // One the kernel words, and one whose shape is what was made
        var rounded = Fillet(part, part.Edges(), 30);
        Assert.True(rounded.IsFailure);
        foreach (var shape in rounded.Error!.Shapes.Where(s => s.Type == ShapeKind.Edge))
            Assert.Contains(part.Edges(), e => e.IsSame(shape));
    }

    [Fact]
    public void A_warning_names_the_shapes_where_they_are()
    {
        // A face of two closes up, and is left out
        ModelShape Made(Placement w) => Get(Fused(w));
        static Result<Sketch> Fused(Placement w) => Offset(K(w, new Sketch([(Shape)((Sketch)new Rectangle(30, 20)).Faces()[0], (Shape)(At(40, 0, 0) * (Sketch)new Rectangle(2, 2)).Faces()[0]])), -3);
        var (near, far) = (Made(Placement.Identity), Made(World(1e6)));
        Assert.NotEmpty(near.Warnings);
        Assert.Equal(near.Warnings.Select(w => (w.Code, w.Message, w.Shapes.Length)), far.Warnings.Select(w => (w.Code, w.Message, w.Shapes.Length)));
        // The same are the result's
        var result = Fused(World(1e6));
        Assert.Same(result.Value.Warnings[0], result.Diagnostics[0]);
    }

    [Fact]
    public void What_it_stated_of_faces_is_of_its_own_faces()
    {
        var made = Cases["extrude, tapered, a corner rounded"](World(1e6));
        Assert.All(made.Assurance.Faces, f => Assert.Contains(made.Faces(), g => g.IsSame(f.Face)));
    }

    [Fact]
    public void A_cancel_comes_through()
    {
        var part = Plate(World(1e6));
        using var source = new CancellationTokenSource();
        source.Cancel();
        using (Cancellation.Use(source.Token))
            Assert.ThrowsAny<OperationCanceledException>(() => Fillet(part, part.Edges(), 2));
        // And leaves no frame behind
        Assert.NotNull(LocalFrame.For([part.Shape]));
        Assert.True(Fillet(part, part.Edges(), 2).IsSuccess);
    }

    // ---- points in messages ----

    /// <summary>
    /// No point is written in a message by hand, coordinate by coordinate, where an operation may run in a frame: it would say
    /// where the point is inside it. The kernel's go through LocalFrame.Said, the layer's through Formatting.Point.
    /// </summary>
    [Fact]
    public void Points_in_messages_are_written_by_one_member()
    {
        // Lofts, sweeps and holes don't run in one of these frames, and drawings are 2D
        string[] elsewhere = ["ControlledLoft", "Sweep", "PathCorners", "QuietChecks", "OperationsHoles", "Selector", "Sheet", "PatchPoint", "LocalFrame", "Relocation.cs", "BoundingBoxExtensions", "Shape.Transforms.cs"];
        var byHand = new Regex(@"\{[^{}]*\.X\b[^{}]*\}\s*,\s*\{[^{}]*\.Y\b[^{}]*\}\s*,\s*\{[^{}]*\.Z\b");
        var direction = new Regex(@"\bdirection\.X");
        var root = Root();
        var found = new[] { "kernel/src/Kerf.Kernel.ModelingAlgorithms", "modeling/src/Kerf.Modeling" }
            .SelectMany(d => Directory.EnumerateFiles(Path.Combine(root, d), "*.cs", SearchOption.AllDirectories))
            .Where(f => !Regex.IsMatch(f, @"[\\/](obj|bin)[\\/]") && !elsewhere.Any(e => Path.GetFileName(f).StartsWith(e, StringComparison.Ordinal)))
            .SelectMany(f => File.ReadLines(f).Select((line, i) => (f, line, i)))
            .Where(l => byHand.IsMatch(l.line) && !direction.IsMatch(l.line) && !l.line.TrimStart().StartsWith("//", StringComparison.Ordinal))
            .Select(l => $"{Path.GetFileName(l.f)}:{l.i + 1}").ToList();
        Assert.Empty(found);
    }

    private static string Root([System.Runtime.CompilerServices.CallerFilePath] string here = "") =>
        Path.GetFullPath(Path.Combine(Path.GetDirectoryName(here)!, "..", "..", "..", ".."));
}
