using System.Reflection;
using Kerf.Construction;
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

/// <summary>
/// Decision 2008: an object's constructor that fails on values a caller would think valid throws one exception type,
/// <see cref="ModelingException"/>, with the error a <see cref="Result{T}"/> would carry. Decision 3037: each object makes
/// itself, a <c>public static Result&lt;X&gt; Make(…)</c> on its own class for each public constructor, with the same parameters,
/// returning that result. Every public constructor of every object is walked by reflection: each must have a case here,
/// with values that fail and values that don't, and its <c>Make</c>.
/// </summary>
public class ConstructorFailureTests
{
    private static readonly object D = Type.Missing;   // the parameter's default

    private static Edge LineEdge(double x0, double y0, double x1, double y1) => global::Kerf.Construction.ShapeFactory.Line(new Point3D(x0, y0, 0), new Point3D(x1, y1, 0)).Value;

    // The square -1 to 1 in x and y at height z, and the square -1 to 1 in x and z standing on the x axis
    private static Face Square(double z) =>
        Face.FromSurface(new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))), (new Interval(-1, 1), new Interval(-1, 1))).Value;

    private static Face Upright() =>
        Face.FromSurface(new PlaneSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0))), (new Interval(-1, 1), new Interval(-1, 1))).Value;

    private static readonly Point3D O = new(0, 0, 0);
    private static readonly Point3D X1 = new(1, 0, 0);
    private static readonly Point3D X2 = new(2, 0, 0);
    private static readonly Point3D X4 = new(4, 0, 0);
    private static readonly Point3D Y1 = new(0, 1, 0);
    private static readonly Point3D XY1 = new(1, 1, 0);
    private static readonly Vector3D Along = new(1, 0, 0);

    /// <summary>
    /// A constructor's case: values that fail as a modelling failure, with its code, and values that make the object. No
    /// failing values means none were found that look valid (a Bézier curve of points alone builds from any two or more).
    /// </summary>
    public sealed record Case(Type Type, string Code, object?[]? Failing, object?[] Valid)
    {
        public override string ToString() => $"{Type.Name}({string.Join(", ", Valid.Select(v => v == Type.Missing ? "default" : v?.GetType().Name ?? "null"))})";
    }

    private static Angle A(double degrees) => Angle.FromDegrees(degrees);

    private static Case C<T>(string code, object?[]? failing, object?[] valid) => new(typeof(T), code, failing, valid);

    private const string NoSolution = "modeling.no-solution";
    private const string NotReached = "modeling.extent-not-reached";
    private const string ObjectFailed = "modeling.construction-failed";
    private const string Any = "";   // the kernel's code, whatever it is

    public static readonly Case[] Cases =
    [
        // Parts
        C<Box>(Any, [0.0, 1.0, 1.0, D, D], [1.0, 2.0, 3.0, D, D]),
        C<Cone>(Any, [0.0, 0.0, 1.0, D, D, D], [2.0, 1.0, 3.0, D, D, D]),
        C<Cylinder>(Any, [1.0, 0.0, D, D, D], [1.0, 2.0, D, D, D]),
        C<Sphere>(Any, [1.0, (Angle?)A(10), (Angle?)A(10), D, D, D], [1.0, D, D, D, D, D]),
        C<Torus>(Any, [1.0, 1.0, D, D, D, D, D], [3.0, 1.0, D, D, D, D, D]),
        C<Wedge>(Any, [10.0, 10.0, 10.0, (8.0, 2.0), (2.0, 8.0), D, D], [10.0, 10.0, 10.0, (2.0, 2.0), (8.0, 8.0), D, D]),
        C<ConvexPolyhedron>("modeling.hull-failed", [new Point3D[] { O, X1, Y1, XY1 }, D, D], [new Point3D[] { O, X1, Y1, new(0, 0, 1) }, D, D]),
        C<CounterBoreHole>(Any, [0.0, 2.0, 1.0, (double?)5], [1.0, 2.0, 1.0, (double?)5]),
        C<CounterSinkHole>(Any, [1.0, 2.0, (double?)5, (Angle?)A(180)], [1.0, 2.0, (double?)5, D]),
        C<Hole>(Any, [0.0, (double?)1], [1.0, (double?)1]),

        // Sketches
        C<Circle>(Any, [1.0, (Angle?)A(0), D], [1.0, D, D]),
        C<Ellipse>(Any, [1.0, 0.0, D, D], [2.0, 1.0, D, D]),
        C<Polygon>(Any, [new List<Point3D> { O, X1, X2 }, D, D], [new List<Point3D> { O, X1, Y1 }, D, D]),
        C<Polygon>(Any, [new Point3D[] { O, X1, X2 }], [new Point3D[] { O, X1, Y1 }]),
        C<Rectangle>(Any, [0.0, 1.0, D, D], [2.0, 1.0, D, D]),
        C<RectangleRounded>(NoSolution, [10.0, 4.0, 2.0, D, D], [10.0, 4.0, 1.0, D, D]),
        C<RegularPolygon>(Any, [1e-8, 6, D, D, D], [1.0, 6, D, D, D]),
        C<SlotCurve>(Any, [(IShape1D)new Line(O, new Point3D(5, 0, 0)), 0.0, D], [(IShape1D)new Line(O, new Point3D(5, 0, 0)), 1.0, D]),
        C<SlotCenterPoint>(NoSolution, [O, O, 1.0, D], [O, X1, 1.0, D]),
        C<SlotCenterToCenter>(Any, [1e-9, 1.0, D], [2.0, 1.0, D]),
        C<SlotOverall>(NoSolution, [1.0, 2.0, D, D], [3.0, 1.0, D, D]),
        C<Superellipse>(Any, [10.0, 5.0, 0.5, D, D, D], [10.0, 5.0, D, D, D, D]),
        C<Patch>("modeling.patch-not-closed", [new IShape[] { LineEdge(0, 0, 1, 0), LineEdge(1, 0, 1, 1) }, D],
                 [new IShape[] { LineEdge(0, 0, 1, 0), LineEdge(1, 0, 1, 1), LineEdge(1, 1, 0, 0) }, D]),
        C<NetworkSurface>("modeling.network-curves-miss", [new IShape[] { LineEdge(0, 0, 2, 0), LineEdge(0, 2, 2, 2) }, new IShape[] { LineEdge(0, 0, 0, 2), LineEdge(2.5, 0, 2.5, 2) }, D],
                          [new IShape[] { LineEdge(0, 0, 2, 0), LineEdge(0, 2, 2, 2) }, new IShape[] { LineEdge(0, 0, 0, 2), LineEdge(2, 0, 2, 2) }, D]),
        C<Trapezoid>(NoSolution, [10.0, 5.0, A(45), D, D, D], [10.0, 2.0, A(45), D, D, D]),
        C<Triangle>(NoSolution, [(double?)1, (double?)1, (double?)3, D, D, D, D, D], [(double?)3, (double?)4, (double?)5, D, D, D, D, D]),

        C<Text>(Any, ["Rate 中", 10.0, D], ["Rate", 10.0, D]),

        // Curves
        C<Airfoil>(Any, ["2412", 0, D], ["2412", D, D]),
        C<Bezier>(Any, [new List<Point3D> { O, X1, X2 }, new double[] { 1, -1, 1 }], [new List<Point3D> { O, XY1, X2 }, D]),
        C<Bezier>(Any, null, [new Point3D[] { O, XY1, X2 }]),
        C<BridgeCurve>("modeling.point-not-on-curve", [new BridgeEnd(LineEdge(0, 0, 1, 0), new Point3D(1 + 2e-6, 0, 0)), new BridgeEnd(LineEdge(2, 1, 3, 1), 0.0)],
                                  [new BridgeEnd(LineEdge(0, 0, 1, 0), 1.0), new BridgeEnd(LineEdge(2, 1, 3, 1), 0.0)]),
        C<ProjectedCurve>("modeling.projection-misses", [LineEdge(5, 5, 6, 5), new[] { Square(0) }, new ProjectionOptions { Direction = new Vector3D(0, 0, -1) }],
                                     [LineEdge(0, 0, 0.5, 0), new[] { Square(-1) }, new ProjectionOptions { Direction = new Vector3D(0, 0, -1) }]),
        C<SectionCurve>("modeling.intersection-count", [Square(0), Square(1), D], [Square(0), Upright(), D]),
        C<BSpline>(Any, [new Point3D[] { O, XY1, X2 }, new double[] { 0, 0, 0, 1, 1 }, 2, D, D], [new Point3D[] { O, XY1, X2 }, new double[] { 0, 0, 0, 1, 1, 1 }, 2, D, D]),
        C<CenterArc>(Any, [O, -1.0, A(0), A(90)], [O, 1.0, A(0), A(90)]),
        C<CenterArc>(NotReached, [O, 1.0, A(0), (CurveExtent)new Point3D(5, 5, 0)], [O, 1.0, A(0), (CurveExtent)Axis3D.YAxis]),
        C<ConstrainedArcs>(NoSolution, [(Tangent)O, (Tangent)X4, 1.0, D, D], [(Tangent)O, (Tangent)X4, 3.0, D, D]),
        C<ConstrainedArcs>(NoSolution, [(Tangent)LineEdge(-5, 0, 5, 0), (Tangent)LineEdge(-5, 1, 5, 1), (Tangent)LineEdge(-5, 2, 5, 2), D, D],
                                       [(Tangent)LineEdge(-5, 0, 5, 0), (Tangent)LineEdge(-5, 2, 5, 2), (Tangent)LineEdge(0, -5, 0, 5), D, D]),
        C<ConstrainedArcs>(NoSolution, [(Tangent)O, O, D], [(Tangent)X1, O, D]),
        C<ConstrainedArcs>(NoSolution, [(Tangent)new Point3D(0, 10, 0), 1.0, (Tangent)Axis3D.XAxis, D], [(Tangent)new Point3D(0, 1, 0), 1.0, (Tangent)Axis3D.XAxis, D]),
        C<ConstrainedLines>(NoSolution, [(Tangent)new CenterArc(O, 2, Angle.FromDegrees(0), Angle.FromDegrees(360)), (Tangent)O, D], [(Tangent)new CenterArc(O, 2, Angle.FromDegrees(0), Angle.FromDegrees(360)), (Tangent)new Point3D(5, 0, 0), D]),
        C<ConstrainedLines>(NoSolution, [(Tangent)LineEdge(0, 0, 1, 0), Axis3D.XAxis, A(0), D], [(Tangent)global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1.0)).Value, Axis3D.XAxis, A(30), D]),
        C<ConstrainedLines>(NoSolution, [(Tangent)LineEdge(0, 0, 1, 0), Axis3D.XAxis, Along, D], [(Tangent)global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1.0)).Value, Axis3D.XAxis, new Vector3D(1, 1, 0), D]),
        C<DoubleTangentArc>(NoSolution, [O, Along, (IShape1D)new Line(X1, X2), D], [O, new Vector3D(0, 1, 0), (IShape1D)new Line(new Point3D(3, -1, 0), new Point3D(3, 5, 0)), D]),
        C<EllipticalCenterArc>(Any, [O, -1.0, 1.0, D, D, D], [O, 2.0, 1.0, D, D, D]),
        C<EllipticalCenterArc>(NotReached, [O, 2.0, 1.0, A(0), (CurveExtent)new Point3D(9, 9, 0), D], [O, 2.0, 1.0, A(0), (CurveExtent)Axis3D.YAxis, D]),
        C<EllipticalStartArc>(Any, [O, new Vector3D(0, 0, 1), 2.0, 1.0, A(90), (Angle?)A(0), D], [O, Along, 2.0, 1.0, A(90), (Angle?)A(0), D]),
        C<ParabolicCenterArc>(Any, [O, 1.0, A(0), (Angle?)A(0), D], [O, 1.0, D, D, D]),
        C<ParabolicCenterArc>(NotReached, [O, 0.5, A(0), (CurveExtent)new Point3D(0, 5, 0), D], [O, 0.5, A(0), (CurveExtent)LineEdge(0, 1, 5, 1), D]),
        C<HyperbolicCenterArc>(Any, [O, -1.0, 1.0, D, D, D], [O, 2.0, 1.0, D, D, D]),
        C<HyperbolicCenterArc>(NotReached, [O, 2.0, 1.0, A(0), (CurveExtent)new Point3D(0, 5, 0), D], [O, 2.0, 1.0, A(0), (CurveExtent)LineEdge(0, 1, 10, 1), D]),
        C<Helix>(Any, [0.0, 10.0, 1.0, D, D, D, D], [1.0, 10.0, 1.0, D, D, D, D]),
        C<FilletPolyline>(Any, [new Point3D[] { O, X1, XY1 }, 5.0, D], [new Point3D[] { O, X2, new(2, 2, 0) }, 0.5, D]),
        C<FilletPolyline>(Any, [new Point3D[] { O, X1, XY1 }, new double[] { 5 }, D], [new Point3D[] { O, X2, new(2, 2, 0) }, new double[] { 0.5 }, D]),
        C<TangentRadiusArc>(Any, [O, Along, 1.0, A(0)], [O, Along, 1.0, A(90)]),
        C<TangentRadiusArc>(NotReached, [O, Along, 1.0, (CurveExtent)new Point3D(9, 9, 0)], [O, Along, 1.0, (CurveExtent)Axis3D.YAxis]),
        C<Line>(Any, [O, O], [O, X1]),
        C<Line>(Any, [new Point3D[] { O, O }], [new Point3D[] { O, X1 }]),
        C<IntersectingLine>(NotReached, [O, Along, (Shape)LineEdge(0, 1, 1, 1)], [O, Along, (Shape)LineEdge(3, -1, 3, 1)]),
        C<PolarLine>(Any, [O, 0.0, (Angle?)A(0), D, D], [O, 2.0, (Angle?)A(30), D, D]),
        C<PolarLine>(NotReached, [O, (CurveExtent)LineEdge(0, 1, 1, 1), (Angle?)A(0), D], [O, (CurveExtent)LineEdge(3, -1, 3, 1), (Angle?)A(0), D]),
        C<Polyline>(Any, [new Point3D[] { O, X1, X1, XY1 }, D], [new Point3D[] { O, X1, XY1 }, D]),
        C<Polyline>(Any, [new Point3D[] { O, O }], [new Point3D[] { O, X1 }]),
        C<RadiusArc>(NoSolution, [O, X4, 1.0, D], [O, X4, 3.0, D]),
        C<SagittaArc>(Any, [O, X4, 0.0], [O, X4, 1.0]),
        C<Spline>(Any, [new Point3D[] { O, X1, new(1 + 1e-7, 0, 0), new(2, 1, 0) }, D], [new Point3D[] { O, X1, new(2, 1, 0) }, D]),
        C<Spline>(Any, [new SplinePoint[] { O, X1, new Point3D(1 + 1e-7, 0, 0), new Point3D(2, 1, 0) }, D], [new SplinePoint[] { O, X1, new Point3D(2, 1, 0) }, D]),
        C<Spline>(Any, [new Point3D[] { O, O }], [new Point3D[] { O, X1, new(2, 1, 0) }]),
        C<TangentArc>(Any, [O, X1, Along, D], [O, X1, new Vector3D(0, 1, 0), D]),
        C<TangentArc>(Any, [new Point3D[] { O, X1 }, Along, D], [new Point3D[] { O, X1 }, new Vector3D(0, 1, 0), D]),
        C<ThreePointArc>(Any, [O, X1, X2], [O, XY1, X2]),
        C<ThreePointArc>(Any, [new Point3D[] { O, X1, X2 }], [new Point3D[] { O, XY1, X2 }]),
    ];

    public static TheoryData<int> CaseIndices() => [.. Enumerable.Range(0, Cases.Length)];

    // The constructor a case's values fit: one, or the case is wrong
    private static ConstructorInfo ConstructorOf(Case c)
    {
        var fits = c.Type.GetConstructors().Where(k => Fits(k.GetParameters(), c.Valid) && (c.Failing is null || Fits(k.GetParameters(), c.Failing))).ToList();
        Assert.True(fits.Count == 1, $"{c}: {fits.Count} constructors fit");
        return fits[0];
    }

    private static bool Fits(ParameterInfo[] parameters, object?[] values) =>
        parameters.Length == values.Length && parameters.Zip(values).All(pair => pair.Second switch
        {
            null => !pair.First.ParameterType.IsValueType || Nullable.GetUnderlyingType(pair.First.ParameterType) is not null,
            var v when v == Type.Missing => pair.First.HasDefaultValue,
            var v => pair.First.ParameterType.IsInstanceOfType(v),
        });

    private static object Construct(ConstructorInfo constructor, object?[] values)
    {
        try
        {
            return constructor.Invoke(values);
        }
        catch (TargetInvocationException e) when (e.InnerException is not null)
        {
            throw e.InnerException;
        }
    }

    // The object's own Make beside a constructor (decision 3037): declared on the type, returning Result of the type, with
    // the constructor's parameters (names, types, order, defaults, params and nullability)
    private static MethodInfo MakeOf(ConstructorInfo constructor) => TwinOf(constructor, constructor.DeclaringType!, "Make");

    private static MethodInfo TwinOf(MethodBase original, Type made, string name)
    {
        var type = original.DeclaringType!;
        var types = original.GetParameters().Select(p => p.ParameterType).ToArray();
        var make = type.GetMethod(name, BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly, types);
        Assert.True(make is not null, $"No {type.Name}.{name} with the parameters of {original}");
        Assert.Equal(typeof(Result<>).MakeGenericType(made), make!.ReturnType);
        Assert.Equal(original.GetParameters().Select(Signature), make.GetParameters().Select(Signature));
        return make;
    }

    private static readonly NullabilityInfoContext Nullability = new();

    private static string Signature(ParameterInfo p) =>
        $"{p.Name} {p.ParameterType} {Nullability.Create(p).WriteState} optional={p.IsOptional} default={(p.HasDefaultValue ? p.DefaultValue ?? "null" : "none")} "
        + $"params={p.IsDefined(typeof(ParamArrayAttribute)) || p.GetCustomAttributes().Any(a => a.GetType().Name == "ParamCollectionAttribute")}";

    // The concrete objects: the public classes deriving from Part, Sketch or Curve, not those three themselves nor Assembly
    // (which hold a shape they are given, and build nothing; decision 3037 gives them no Make, since every object derives
    // from one and Box.Make(shape) would find Part.Make(Shape), silently a Part)
    private static readonly Type[] Containers = [typeof(Part), typeof(Sketch), typeof(Curve), typeof(Assembly)];

    private static List<Type> Objects() => typeof(ModelShape).Assembly.GetExportedTypes()
        .Where(t => t.IsClass && !t.IsAbstract && typeof(ModelShape).IsAssignableFrom(t) && !Containers.Contains(t))
        .ToList();

    // A result's parts by reflection: Result<Part>, Result<Sketch> or Result<Curve>
    private static (bool IsSuccess, Diagnostic? Error, ModelShape? Value) Read(object result)
    {
        var type = result.GetType();
        var success = (bool)type.GetProperty("IsSuccess")!.GetValue(result)!;
        var error = (Diagnostic?)type.GetProperty("Error")!.GetValue(result);
        return (success, error, success ? (ModelShape)type.GetProperty("Value")!.GetValue(result)! : null);
    }

    // Two diagnostics alike: a diagnostic's shapes are compared by reference, so not by Equals
    private static (Severity, string, string) Said(Diagnostic d) => (d.Severity, d.Code.Value, d.Message);

    private static double Size(ModelShape shape) => shape switch
    {
        Part part => part.Volume,
        Sketch sketch => sketch.Faces().Sum(f => f.Area),
        _ => shape.Edges().Sum(e => e.Length),
    };

    [Fact]
    public void Every_public_constructor_of_an_object_has_a_case()
    {
        var objects = Objects();
        var covered = Cases.Select(ConstructorOf).ToHashSet();
        var missing = objects.SelectMany(t => t.GetConstructors()).Where(k => !covered.Contains(k)).Select(k => $"{k.DeclaringType!.Name}{k}").ToList();
        Assert.True(missing.Count == 0, "No case for: " + string.Join("; ", missing));
        Assert.Equal(72, covered.Count);

        // Every Make an object declares is one of these constructors' twins, and there are 72 of them
        var makes = objects.SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly)).Where(m => m.Name == "Make").ToHashSet();
        Assert.Equal(makes.OrderBy(m => m.DeclaringType!.Name + m), covered.Select(MakeOf).OrderBy(m => m.DeclaringType!.Name + m));
        Assert.Equal(72, makes.Count);
    }

    [Fact]
    public void A_named_static_factory_of_an_object_has_its_Make_twin()
    {
        // ConstrainedArcs.CenteredOn: it can't overload Make (its parameter types are a constructor's), so MakeCenteredOn
        var named = Objects().SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => m.ReturnType == m.DeclaringType && !m.IsSpecialName).ToList();
        Assert.Equal(["ConstrainedArcs.CenteredOn"], named.Select(m => $"{m.DeclaringType!.Name}.{m.Name}"));
        foreach (var factory in named)
            TwinOf(factory, factory.DeclaringType!, "Make" + factory.Name);

        // And nothing else on an object is named Make…
        var others = Objects().SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => m.Name.StartsWith("Make", StringComparison.Ordinal) && m.Name != "Make" && !named.Any(n => "Make" + n.Name == m.Name))
            .Select(m => $"{m.DeclaringType!.Name}.{m.Name}");
        Assert.Empty(others);
    }

    [Fact]
    public void The_containers_have_no_Make()
    {
        // Decision 3037: Part, Sketch, Curve and Assembly are what the objects derive from; a static Make on them would be
        // found through every object's name
        foreach (var container in Containers)
            Assert.DoesNotContain(container.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly), m => m.Name.StartsWith("Make", StringComparison.Ordinal));
    }

    [Fact]
    public void Operations_holds_operations_only()
    {
        // Decision 3038: no Make… in Operations; "Make" names only an object's own factory
        var makes = typeof(Kerf.Modeling.Operations).GetMembers(BindingFlags.Public | BindingFlags.Static)
            .Where(m => m.Name.StartsWith("Make", StringComparison.Ordinal)).Select(m => m.Name).Distinct();
        Assert.Empty(makes);
    }

    [Theory]
    [MemberData(nameof(CaseIndices))]
    public void A_constructor_throws_a_ModelingException_or_the_callers_argument_error_and_its_Make_the_same(int index)
    {
        var c = Cases[index];
        var constructor = ConstructorOf(c);
        if (c.Failing is null)
            return;
        var thrown = Record.Exception(() => Construct(constructor, c.Failing));
        Assert.True(thrown is not null, $"{c}: the failing values made an object");
        var make = MakeOf(constructor);
        if (thrown is ArgumentException)
        {
            // Decision 3034: an argument the kernel refuses, or one the object refuses up front (a helix's pitch of 0, review
            // 1's finding 9), is the caller's broken precondition, thrown as it is by the constructor and Make alike, never a
            // failure
            Assert.Equal(Whose.Caller, Diagnostic.Whose(thrown));
            var again = Assert.Throws<TargetInvocationException>(() => make.Invoke(null, BindingFlags.OptionalParamBinding, null, c.Failing, null)).InnerException!;
            Assert.Equal(thrown.GetType(), again.GetType());
            Assert.Equal(thrown.Message, again.Message);
            return;
        }
        Assert.True(thrown.GetType() == typeof(ModelingException), $"{c}: {thrown.GetType().Name}: {thrown.Message}");
        var failure = (ModelingException)thrown;
        Assert.True(failure.Error.IsError);
        Assert.StartsWith(failure.Error.Message, failure.Message, StringComparison.Ordinal);
        if (c.Code != Any)
            Assert.Equal(c.Code, failure.Error.Code.Value);

        // The Make… version: the same error, as a result
        var result = Read(make.Invoke(null, BindingFlags.OptionalParamBinding, null, c.Failing, null)!);
        Assert.False(result.IsSuccess);
        Assert.Equal(Said(failure.Error), Said(result.Error!));
    }

    [Theory]
    [MemberData(nameof(CaseIndices))]
    public void A_constructor_and_its_Make_build_the_same_object(int index)
    {
        var c = Cases[index];
        var constructor = ConstructorOf(c);
        var made = (ModelShape)Construct(constructor, c.Valid);
        Assert.True(made.IsValid, $"{c}: not valid");
        var result = Read(MakeOf(constructor).Invoke(null, BindingFlags.OptionalParamBinding, null, c.Valid, null)!);
        Assert.True(result.IsSuccess, $"{c}: {result.Error}");
        Assert.Equal(constructor.DeclaringType, result.Value!.GetType());
        Assert.Equal(Size(made), Size(result.Value), 9);
    }

    [Fact]
    public void ConstrainedArcs_CenteredOn_fails_as_its_constructors_do()
    {
        var failure = Assert.Throws<ModelingException>(() => ConstrainedArcs.CenteredOn(new Point3D(0, 1, 0), new Point3D(0, 1, 0), Axis3D.XAxis));
        Assert.Equal(NoSolution, failure.Error.Code.Value);
        var result = ConstrainedArcs.MakeCenteredOn(new Point3D(0, 1, 0), new Point3D(0, 1, 0), Axis3D.XAxis);
        Assert.Equal(Said(failure.Error), Said(result.Error!));
        var made = ConstrainedArcs.MakeCenteredOn(LineEdge(-5, 0, 5, 0), new Point3D(0, 2, 0), Axis3D.YAxis);
        Assert.Equal(ConstrainedArcs.CenteredOn(LineEdge(-5, 0, 5, 0), new Point3D(0, 2, 0), Axis3D.YAxis).Edges().Count, made.Value.Edges().Count);
    }

    [Fact]
    public void Arguments_wrong_on_their_own_are_still_argument_errors()
    {
        // Where the line is drawn (decision 2008): what the constructor checks before building, on the arguments alone
        KerfAssert.Throws<ArgumentException>(() => new Wedge(-1, 10, 10, (2, 2), (8, 8)));
        KerfAssert.Throws<ArgumentException>(() => new RegularPolygon(1, 2));
        KerfAssert.Throws<ArgumentException>(() => new Triangle(sideA: 1));
        KerfAssert.Throws<ArgumentException>(() => new Polyline(new Point3D(0, 0, 0)));
        KerfAssert.Throws<ArgumentException>(() => new Spline(new Point3D(0, 0, 0)));
        KerfAssert.Throws<ArgumentException>(() => new Bezier(new Point3D(0, 0, 0)));
        KerfAssert.Throws<ArgumentException>(() => new FilletPolyline([new Point3D(0, 0, 0), new Point3D(1, 0, 0), new Point3D(1, 1, 0)], [1.0, 2.0]));
        KerfAssert.Throws<ArgumentException>(() => new PolarLine(new Point3D(0, 0, 0), 1.0));
        KerfAssert.Throws<ArgumentException>(() => new EllipticalStartArc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), 2, 1, Angle.FromDegrees(90)));
        KerfAssert.Throws<ArgumentException>(() => new RectangleRounded(10, 4, -1));
        KerfAssert.Throws<ArgumentException>(() => new ConstrainedArcs(new Point3D(0, 0, 0), new Point3D(4, 0, 0), -1));
        KerfAssert.Throws<ArgumentException>(() => new ConstrainedArcs(new Point3D(0, 0, 0), new Point3D(4, 0, 0), 3, selector: _ => []));
        KerfAssert.Throws<ArgumentNullException>(() => new ConvexPolyhedron(null!));
        KerfAssert.Throws<ArgumentException>(() => Wedge.Make(-1, 10, 10, (2, 2), (8, 8)));
    }

    [Fact]
    public void The_exception_carries_what_a_result_would()
    {
        Point3D[] flat = [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0)];
        var failure = Assert.Throws<ModelingException>(() => new ConvexPolyhedron(flat));
        var result = ConvexPolyhedron.Make(flat);
        Assert.Equal(result.Diagnostics.Select(Said), failure.Diagnostics.Select(Said));
        Assert.Equal(Said(result.Error!), Said(failure.Error));
        Assert.False(failure.TryGetInvalid(out _));
        Assert.IsAssignableFrom<InvalidOperationException>(failure);

    }

    [Fact]
    public void A_rounded_rectangle_of_radius_0_is_the_rectangle()
    {
        // Decision 1999 found it threw: the 2D fillet refuses a radius of 0
        var rounded = new RectangleRounded(10, 4, 0);
        Assert.Equal(40, rounded.Faces().Sum(f => f.Area), 9);
        Assert.Equal(4, rounded.Edges().Count);
    }

    [Fact]
    public void A_large_triangle_finds_its_sides()
    {
        // Decision 1999: its sides were found by length to 1e-6, which a triangle this size misses
        var triangle = new Triangle(sideA: 3e10, sideB: 4e10, sideC: 5e10);
        Assert.Equal(3e10, triangle.EdgeA.Length, 3e10 * 1e-12);
        Assert.Equal(4e10, triangle.EdgeB.Length, 4e10 * 1e-12);
        Assert.Equal(5e10, triangle.EdgeC.Length, 5e10 * 1e-12);
    }
}
