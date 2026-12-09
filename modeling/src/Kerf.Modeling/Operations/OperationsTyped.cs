namespace Kerf.Modeling;

// The operations whose result follows the dimension of what they are given, typed for the algebra's classes: a mirrored
// Part is a Part, a scaled Sketch a Sketch. The forms that take any shapes (and a mix of dimensions) return a Compound,
// which is a Part, Sketch or Curve at run time when the shapes share a dimension. Each takes its object in inside its step,
// never converted to a kernel shape before it, so what it makes carries the object's earlier warnings (decision 60002).
public static partial class Operations
{
    /// <summary>The part mirrored about a plane (by default Frame3D.XZ).</summary>
    public static Part Mirror(Part shape, Frame3D? about = null) => Failures.Step(() => MirrorCore([(Shape)shape], [shape], about).As<Part>());

    /// <summary>The sketch mirrored about a plane (by default Frame3D.XZ).</summary>
    public static Sketch Mirror(Sketch shape, Frame3D? about = null) => Failures.Step(() => MirrorCore([(Shape)shape], [shape], about).As<Sketch>());

    /// <summary>The curve mirrored about a plane (by default Frame3D.XZ).</summary>
    public static Curve Mirror(Curve shape, Frame3D? about = null) => Failures.Step(() => MirrorCore([(Shape)shape], [shape], about).As<Curve>());

    /// <summary>The part scaled by a factor about <paramref name="center"/> or, by default, its placement.</summary>
    public static Part Scale(Part shape, double by, Point3D? center = null) => Failures.Step(() => Scale([(Shape)shape], by, center).As<Part>());

    /// <summary>The sketch scaled by a factor about <paramref name="center"/> or, by default, its placement.</summary>
    public static Sketch Scale(Sketch shape, double by, Point3D? center = null) => Failures.Step(() => Scale([(Shape)shape], by, center).As<Sketch>());

    /// <summary>The curve scaled by a factor about <paramref name="center"/> or, by default, its placement.</summary>
    public static Curve Scale(Curve shape, double by, Point3D? center = null) => Failures.Step(() => Scale([(Shape)shape], by, center).As<Curve>());

    /// <summary>The part scaled by a factor along each axis.</summary>
    public static Part Scale(Part shape, Vector3D by, Point3D? center = null) => Failures.Step(() => Scale([(Shape)shape], by, center).As<Part>());

    /// <summary>The sketch scaled by a factor along each axis.</summary>
    public static Sketch Scale(Sketch shape, Vector3D by, Point3D? center = null) => Failures.Step(() => Scale([(Shape)shape], by, center).As<Sketch>());

    /// <summary>The curve scaled by a factor along each axis.</summary>
    public static Curve Scale(Curve shape, Vector3D by, Point3D? center = null) => Failures.Step(() => Scale([(Shape)shape], by, center).As<Curve>());

    /// <summary>The part split by a plane (by default Frame3D.XZ), keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Part> Split(Part shape, Frame3D? bisectBy = null, Keep keep = Keep.Top) => Split<Part>([shape], bisectBy, keep).Narrowed<Part>();

    /// <summary>The sketch split by a plane (by default Frame3D.XZ), keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Sketch> Split(Sketch shape, Frame3D? bisectBy = null, Keep keep = Keep.Top) => Split<Sketch>([shape], bisectBy, keep).Narrowed<Sketch>();

    /// <summary>The curve split by a plane (by default Frame3D.XZ), keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Curve> Split(Curve shape, Frame3D? bisectBy = null, Keep keep = Keep.Top) => Split<Curve>([shape], bisectBy, keep).Narrowed<Curve>();

    /// <summary>The part split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Part> Split(Part shape, IShape2D bisectBy, Keep keep = Keep.Top) => Split<Part>([shape], bisectBy, keep).Narrowed<Part>();

    /// <summary>The sketch split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Sketch> Split(Sketch shape, IShape2D bisectBy, Keep keep = Keep.Top) => Split<Sketch>([shape], bisectBy, keep).Narrowed<Sketch>();

    /// <summary>The curve split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Curve> Split(Curve shape, IShape2D bisectBy, Keep keep = Keep.Top) => Split<Curve>([shape], bisectBy, keep).Narrowed<Curve>();
}
