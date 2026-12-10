using Kerf.Modeling;

namespace Kerf.Modeling.Tests;

/// <summary>
/// build123d's operators on the kernel's shapes, for the tests that check their rules: the library's are named methods
/// since OPS-A (decision 66010), as an internal extension operator was still bound by a consumer's compiler, which then
/// failed at run time. These are the test assembly's own, over the same methods.
/// </summary>
internal static class TestShapeOperators
{
    extension<T>(T) where T : struct, IShape<T>
    {
        public static Shape operator +(T a, Shape b) => a.AlgebraAdd(b);

        public static Shape operator +(T a, IEnumerable<Shape> b) => a.AlgebraAdd(b);

        public static Shape operator +(T a, IEnumerable<T> b) => a.AlgebraAdd(b);

        public static Shape operator -(T a, Shape b) => a.AlgebraSubtract(b);

        public static Shape operator -(T a, IEnumerable<Shape> b) => a.AlgebraSubtract(b);

        public static Shape operator -(T a, IEnumerable<T> b) => a.AlgebraSubtract(b);

        public static Shape operator &(T a, Shape b) => a.AlgebraCommon(b);

        public static Shape operator &(T a, IEnumerable<Shape> b) => a.AlgebraCommon(b);
    }
}
