namespace Kerf.Modeling;

// The operations whose result follows the dimension of what they are given, typed for the algebra's classes: a mirrored
// Part is a Part, a scaled Sketch a Sketch. The forms that take any shapes (and a mix of dimensions) return a Compound,
// which is a Part, Sketch or Curve at run time when the shapes share a dimension.
public static partial class Operations
{
    /// <summary>The part mirrored about a plane (by default Plane.XZ).</summary>
    public static Part Mirror(Part obj, Plane? about = null) => MirrorCore([(Shape)obj], [obj], about).As<Part>();

    /// <summary>The sketch mirrored about a plane (by default Plane.XZ).</summary>
    public static Sketch Mirror(Sketch obj, Plane? about = null) => MirrorCore([(Shape)obj], [obj], about).As<Sketch>();

    /// <summary>The curve mirrored about a plane (by default Plane.XZ).</summary>
    public static Curve Mirror(Curve obj, Plane? about = null) => MirrorCore([(Shape)obj], [obj], about).As<Curve>();

    /// <summary>The part scaled by a factor about <paramref name="about"/> or, by default, its location.</summary>
    public static Part Scale(Part obj, double by, Point3D? about = null) => Scale([(Shape)obj], by, about).As<Part>();

    /// <summary>The sketch scaled by a factor about <paramref name="about"/> or, by default, its location.</summary>
    public static Sketch Scale(Sketch obj, double by, Point3D? about = null) => Scale([(Shape)obj], by, about).As<Sketch>();

    /// <summary>The curve scaled by a factor about <paramref name="about"/> or, by default, its location.</summary>
    public static Curve Scale(Curve obj, double by, Point3D? about = null) => Scale([(Shape)obj], by, about).As<Curve>();

    /// <summary>The part scaled by a factor along each axis.</summary>
    public static Part Scale(Part obj, Vector3D by, Point3D? about = null) => Scale([(Shape)obj], by, about).As<Part>();

    /// <summary>The sketch scaled by a factor along each axis.</summary>
    public static Sketch Scale(Sketch obj, Vector3D by, Point3D? about = null) => Scale([(Shape)obj], by, about).As<Sketch>();

    /// <summary>The curve scaled by a factor along each axis.</summary>
    public static Curve Scale(Curve obj, Vector3D by, Point3D? about = null) => Scale([(Shape)obj], by, about).As<Curve>();

    /// <summary>The part split by a plane (by default Plane.XZ), keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Part> Split(Part obj, Plane? bisectBy = null, Keep keep = Keep.Top) => Split([(Shape)obj], bisectBy, keep).Narrowed<Part>();

    /// <summary>The sketch split by a plane (by default Plane.XZ), keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Sketch> Split(Sketch obj, Plane? bisectBy = null, Keep keep = Keep.Top) => Split([(Shape)obj], bisectBy, keep).Narrowed<Sketch>();

    /// <summary>The curve split by a plane (by default Plane.XZ), keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Curve> Split(Curve obj, Plane? bisectBy = null, Keep keep = Keep.Top) => Split([(Shape)obj], bisectBy, keep).Narrowed<Curve>();

    /// <summary>The part split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Part> Split(Part obj, IShape2D bisectBy, Keep keep = Keep.Top) => Split([(Shape)obj], bisectBy, keep).Narrowed<Part>();

    /// <summary>The sketch split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Sketch> Split(Sketch obj, IShape2D bisectBy, Keep keep = Keep.Top) => Split([(Shape)obj], bisectBy, keep).Narrowed<Sketch>();

    /// <summary>The curve split by a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
    public static Result<Curve> Split(Curve obj, IShape2D bisectBy, Keep keep = Keep.Top) => Split([(Shape)obj], bisectBy, keep).Narrowed<Curve>();
}
