namespace Kerf.Modeling;

// The operations whose result follows the dimension of what they are given, typed for the algebra's classes: a mirrored
// Part is a Part, a scaled Sketch a Sketch. The forms that take any shapes (and a mix of dimensions) return a Compound,
// which is a Part, Sketch or Curve at run time when the shapes share a dimension. Each takes its object in inside its step,
// never converted to a kernel shape before it, so what it makes carries the object's earlier warnings (decision 60002).
public static partial class Operations
{
    /// <summary>The part mirrored about a plane.</summary>
    public static Part Mirror(Part shape, Frame3D about) => Failures.Step(() => MirrorCore([(Shape)shape], [shape], about).As<Part>());

    /// <summary>The parts mirrored about a plane, as one Part.</summary>
    public static Part Mirror(IEnumerable<Part> shapes, Frame3D about) => Failures.Step(() => MirrorCore(Shapes(shapes), Given(shapes), about).As<Part>());

    /// <summary>The sketch mirrored about a plane.</summary>
    public static Sketch Mirror(Sketch shape, Frame3D about) => Failures.Step(() => MirrorCore([(Shape)shape], [shape], about).As<Sketch>());

    /// <summary>The sketchs mirrored about a plane, as one Sketch.</summary>
    public static Sketch Mirror(IEnumerable<Sketch> shapes, Frame3D about) => Failures.Step(() => MirrorCore(Shapes(shapes), Given(shapes), about).As<Sketch>());

    /// <summary>The curve mirrored about a plane.</summary>
    public static Curve Mirror(Curve shape, Frame3D about) => Failures.Step(() => MirrorCore([(Shape)shape], [shape], about).As<Curve>());

    /// <summary>The curves mirrored about a plane, as one Curve.</summary>
    public static Curve Mirror(IEnumerable<Curve> shapes, Frame3D about) => Failures.Step(() => MirrorCore(Shapes(shapes), Given(shapes), about).As<Curve>());

    /// <summary>The part scaled by a factor about <paramref name="center"/> or, by default, its placement.</summary>
    public static Part Scale(Part shape, double by, Point3D? center = null) => Failures.Step(() => ScaleOf([(Shape)shape], by, center).As<Part>());

    /// <summary>The parts scaled by a factor about <paramref name="center"/> or, by default, each one's placement, as one Part.</summary>
    public static Part Scale(IEnumerable<Part> shapes, double by, Point3D? center = null) => Failures.Step(() => ScaleOf(Shapes(shapes), by, center).As<Part>());

    /// <summary>The sketch scaled by a factor about <paramref name="center"/> or, by default, its placement.</summary>
    public static Sketch Scale(Sketch shape, double by, Point3D? center = null) => Failures.Step(() => ScaleOf([(Shape)shape], by, center).As<Sketch>());

    /// <summary>The sketchs scaled by a factor about <paramref name="center"/> or, by default, each one's placement, as one Sketch.</summary>
    public static Sketch Scale(IEnumerable<Sketch> shapes, double by, Point3D? center = null) => Failures.Step(() => ScaleOf(Shapes(shapes), by, center).As<Sketch>());

    /// <summary>The curve scaled by a factor about <paramref name="center"/> or, by default, its placement.</summary>
    public static Curve Scale(Curve shape, double by, Point3D? center = null) => Failures.Step(() => ScaleOf([(Shape)shape], by, center).As<Curve>());

    /// <summary>The curves scaled by a factor about <paramref name="center"/> or, by default, each one's placement, as one Curve.</summary>
    public static Curve Scale(IEnumerable<Curve> shapes, double by, Point3D? center = null) => Failures.Step(() => ScaleOf(Shapes(shapes), by, center).As<Curve>());

    /// <summary>The part scaled by a factor along each axis.</summary>
    public static Part Scale(Part shape, Vector3D by, Point3D? center = null) => Failures.Step(() => ScaleOf([(Shape)shape], by, center).As<Part>());

    /// <summary>The parts scaled by a factor along each axis, as one Part.</summary>
    public static Part Scale(IEnumerable<Part> shapes, Vector3D by, Point3D? center = null) => Failures.Step(() => ScaleOf(Shapes(shapes), by, center).As<Part>());

    /// <summary>The sketch scaled by a factor along each axis.</summary>
    public static Sketch Scale(Sketch shape, Vector3D by, Point3D? center = null) => Failures.Step(() => ScaleOf([(Shape)shape], by, center).As<Sketch>());

    /// <summary>The sketchs scaled by a factor along each axis, as one Sketch.</summary>
    public static Sketch Scale(IEnumerable<Sketch> shapes, Vector3D by, Point3D? center = null) => Failures.Step(() => ScaleOf(Shapes(shapes), by, center).As<Sketch>());

    /// <summary>The curve scaled by a factor along each axis.</summary>
    public static Curve Scale(Curve shape, Vector3D by, Point3D? center = null) => Failures.Step(() => ScaleOf([(Shape)shape], by, center).As<Curve>());

    /// <summary>The curves scaled by a factor along each axis, as one Curve.</summary>
    public static Curve Scale(IEnumerable<Curve> shapes, Vector3D by, Point3D? center = null) => Failures.Step(() => ScaleOf(Shapes(shapes), by, center).As<Curve>());

    /// <summary>The part split by a plane, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Part> Split(Part shape, Frame3D plane, Keep keep = Keep.Top) => SplitOf(Shapes<Part>([shape]), plane, keep).Narrowed<Part>();

    /// <summary>The parts split by a plane, keeping the pieces <paramref name="keep"/> says, as one Part.</summary>
    public static Result<Part> Split(IEnumerable<Part> shapes, Frame3D plane, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), plane, keep).Narrowed<Part>();

    /// <summary>The sketch split by a plane, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Sketch> Split(Sketch shape, Frame3D plane, Keep keep = Keep.Top) => SplitOf(Shapes<Sketch>([shape]), plane, keep).Narrowed<Sketch>();

    /// <summary>The sketchs split by a plane, keeping the pieces <paramref name="keep"/> says, as one Sketch.</summary>
    public static Result<Sketch> Split(IEnumerable<Sketch> shapes, Frame3D plane, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), plane, keep).Narrowed<Sketch>();

    /// <summary>The curve split by a plane, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Curve> Split(Curve shape, Frame3D plane, Keep keep = Keep.Top) => SplitOf(Shapes<Curve>([shape]), plane, keep).Narrowed<Curve>();

    /// <summary>The curves split by a plane, keeping the pieces <paramref name="keep"/> says, as one Curve.</summary>
    public static Result<Curve> Split(IEnumerable<Curve> shapes, Frame3D plane, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), plane, keep).Narrowed<Curve>();

    /// <summary>The part split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Part> Split(Part shape, IShape2D tool, Keep keep = Keep.Top) => SplitOf(Shapes<Part>([shape]), tool, keep).Narrowed<Part>();

    /// <summary>The parts split by a face or shell, keeping the pieces <paramref name="keep"/> says, as one Part.</summary>
    public static Result<Part> Split(IEnumerable<Part> shapes, IShape2D tool, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), tool, keep).Narrowed<Part>();

    /// <summary>The sketch split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Sketch> Split(Sketch shape, IShape2D tool, Keep keep = Keep.Top) => SplitOf(Shapes<Sketch>([shape]), tool, keep).Narrowed<Sketch>();

    /// <summary>The sketchs split by a face or shell, keeping the pieces <paramref name="keep"/> says, as one Sketch.</summary>
    public static Result<Sketch> Split(IEnumerable<Sketch> shapes, IShape2D tool, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), tool, keep).Narrowed<Sketch>();

    /// <summary>The curve split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Curve> Split(Curve shape, IShape2D tool, Keep keep = Keep.Top) => SplitOf(Shapes<Curve>([shape]), tool, keep).Narrowed<Curve>();

    /// <summary>The curves split by a face or shell, keeping the pieces <paramref name="keep"/> says, as one Curve.</summary>
    public static Result<Curve> Split(IEnumerable<Curve> shapes, IShape2D tool, Keep keep = Keep.Top) => SplitOf(Shapes(shapes), tool, keep).Narrowed<Curve>();

    /// <summary>The parts offset, as one Part.</summary>
    public static Result<Part> Offset(IEnumerable<Part> shapes, double amount, ModelOffsetOptions? options = null) => Failures.Try(() => OffsetOrThrow(Shapes(shapes), amount, options, Given(shapes))).Narrowed<Part>();

    /// <summary>The sketchs offset, as one Sketch.</summary>
    public static Result<Sketch> Offset(IEnumerable<Sketch> shapes, double amount, ModelOffsetOptions? options = null) => Failures.Try(() => OffsetOrThrow(Shapes(shapes), amount, options, Given(shapes))).Narrowed<Sketch>();

    /// <summary>The curves offset, as one Curve.</summary>
    public static Result<Curve> Offset(IEnumerable<Curve> shapes, double amount, ModelOffsetOptions? options = null) => Failures.Try(() => OffsetOrThrow(Shapes(shapes), amount, options, Given(shapes))).Narrowed<Curve>();
}
