// SCRATCH (lane KMU): not to be committed. Runs corpus cases and audits named variables' edges.
using System.Globalization;
using System.Text;
using Kerf.Measurement;
using Kerf.Topology;
using Kerf.Kernel.DrawLite;

namespace Kerf.Kernel.DrawLite.Tests;

public sealed class KmuProbe
{
    [Fact]
    public void Probe()
    {
        if (Environment.GetEnvironmentVariable("KMU_SCRIPT") is { Length: > 0 } script)
        {
            var di = SharedCorpus.NewInterpreter();
            di.SetVariable("env(CSF_TestDataPath)", DrawCorpusTests.DataPath);
            string res;
            var firsts = new System.Collections.Concurrent.ConcurrentQueue<string>();
            AppDomain.CurrentDomain.FirstChanceException += (_, e) => { if (e.Exception is NullReferenceException) firsts.Enqueue(e.Exception.StackTrace ?? ""); };
            try { res = di.Eval(File.ReadAllText(script)); }
            catch (Exception ex) { res = ex.ToString() + "\nINNER: " + ex.InnerException?.ToString(); }
            File.WriteAllText(Environment.GetEnvironmentVariable("KMU_OUT")!, res + "\nFIRST:\n" + string.Join("\n---\n", firsts.Take(3)));
            return;
        }

        string? spec = Environment.GetEnvironmentVariable("KMU_CASES");
        if (string.IsNullOrEmpty(spec))
        {
            return;
        }

        string outPath = Environment.GetEnvironmentVariable("KMU_OUT") ?? Path.Combine(Path.GetTempPath(), "kmu-probe.txt");
        var sb = new StringBuilder();
        bool all = Environment.GetEnvironmentVariable("KMU_ALL") == "1";
        foreach (string item in spec.Split(';', StringSplitOptions.RemoveEmptyEntries))
        {
            string[] parts = item.Split(':');
            string id = parts[0];
            string[] vars = parts.Length > 1 ? parts[1].Split(',') : [];
            DrawTestCase? c = SharedCorpus.Corpus.Cases().FirstOrDefault(x => x.Id == id);
            if (c is null)
            {
                sb.AppendLine($"== {id}: no such case");
                continue;
            }

            DrawInterpreter? interp = null;
            var clock = System.Diagnostics.Stopwatch.StartNew();
            DrawCaseRun run = SharedCorpus.Corpus.RunAndCheck(c, DrawResourcesTests.ResourcesDirectory, DrawCorpusTests.DataPath,
                TimeSpan.FromSeconds(DrawCorpusTests.CorpusTimeLimitSeconds), i => interp = i);
            sb.AppendLine($"== {id}: {run.Status} ({clock.ElapsedMilliseconds} ms)");
            if (Environment.GetEnvironmentVariable("KMU_LOG") == "1")
            {
                sb.AppendLine(run.Log);
            }

            if (Environment.GetEnvironmentVariable("KMU_EVAL") is { Length: > 0 } ev)
            {
                foreach (string cmd in ev.Split('|'))
                {
                    try { sb.AppendLine("> " + cmd); sb.AppendLine(interp!.Eval(cmd)); }
                    catch (Exception ex) { sb.AppendLine("  threw " + ex.Message); }
                }
            }

            foreach (string v in vars)
            {
                Shape s = interp!.GetShape(v);
                if (s.IsDefault)
                {
                    sb.AppendLine($"  {v}: no shape");
                    continue;
                }

                var byEdge = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
                var order = new List<Edge>();
                foreach (Face f in s.SubShapes<Face>())
                {
                    foreach (Edge e in f.SubShapes<Edge>())
                    {
                        if (!byEdge.TryGetValue(e.AsShape(), out List<Face>? l))
                        {
                            byEdge[e.AsShape()] = l = [];
                            order.Add(e);
                        }

                        if (!l.Any(x => x.IsSame(f.AsShape())))
                        {
                            l.Add(f);
                        }
                    }
                }

                sb.AppendLine($"  {v}: {order.Count} edges on faces");
                if (Environment.GetEnvironmentVariable("KMU_CHECK") == "1")
                {
                    try { sb.AppendLine("  checkshape: " + interp.Eval($"checkshape {v}").Replace("\n", " | ")); }
                    catch (Exception ex) { sb.AppendLine("  checkshape threw " + ex.Message); }
                }
                for (int i = 0; i < order.Count; i++)
                {
                    Edge e = order[i];
                    if (e.IsDegenerate)
                    {
                        continue;
                    }

                    double tol = Kerf.Engine.Topology.Brep.Tool.Tolerance(e);
                    double meas = 0;
                    foreach (Face f in byEdge[e.AsShape()])
                    {
                        meas = Math.Max(meas, Kerf.Engine.Healing.Analysis.EdgeAnalysis.MeasuredSameParameterDeviation(e, f));
                    }

                    string fig = "";
                    if (meas > tol * (1 + 1e-6) || all)
                    {
                        var r = EdgeFigures.Of(e, byEdge[e.AsShape()]);
                        fig = r.IsSuccess ? $"{r.Value.Distance.Basis} {r.Value.Distance.Value:G6} {r.Value.Reason}" : "fail";
                    }

                    if ((meas > tol * (1 + 1e-6) || Environment.GetEnvironmentVariable("KMU_EDGE") == (i + 1).ToString(CultureInfo.InvariantCulture)) && Environment.GetEnvironmentVariable("KMU_PTS") == "1")
                    {
                        var c3 = Kerf.Engine.Topology.Brep.Tool.Curve(e, out double a, out double b);
                        sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"      curve {c3?.GetType().Name} [{a:G6},{b:G6}] tolV {string.Join(",", e.SubShapes<Vertex>().Select(x => Kerf.Engine.Topology.Brep.Tool.Tolerance(x).ToString("G3", CultureInfo.InvariantCulture)))}"));
                        for (int rep = 1; ; rep++)
                        {
                            Kerf.Geometry.Curve2D? rpc = null; Kerf.Geometry.Surface? rs = null; Kerf.Topology.Placement rl = default; double rf = 0, rlast = 0;
                            Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(e, ref rpc, ref rs, ref rl, ref rf, ref rlast, rep);
                            if (rpc is null) break;
                            int fi = byEdge[e.AsShape()].FindIndex(ff => ReferenceEquals(Kerf.Engine.Topology.Brep.Tool.Surface(ff, out var fl), rs) && fl.IsEqual(rl));
                            double worst = 0, wt = 0;
                            var rsc = rl.IsIdentity ? rs! : (Kerf.Geometry.Surface)rs!.Transformed(rl.Transform);
                            for (int k = 0; k <= 4000; k++) { double t = a + (b - a) * k / 4000; var q = rpc.Evaluate(Math.Clamp(t, Math.Min(rf, rlast), Math.Max(rf, rlast))); double dd = c3!.Evaluate(t).DistanceTo(rsc.Evaluate(q.X, q.Y)); if (dd > worst) { worst = dd; wt = t; } }
                            var ad2 = new Kerf.Engine.Geometry.Adaptors.CurveAdaptor2D(rpc, rf, rlast);
                            double mm = Kerf.Engine.Approximation.SameParameterDeviation.Of(new Kerf.Engine.Geometry.Adaptors.CurveAdaptor(c3!, a, b), ad2, new Kerf.Engine.Geometry.Adaptors.SurfaceAdaptor(rsc), a, b, out double mat);
                            var q2 = ad2.Value(mat); var q3 = rpc.Evaluate(mat);
                            sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"      rep {rep}: {rpc.GetType().Name} [{rf:G6},{rlast:G6}] surf of face #{fi} worst {worst:G4} at {wt:G6}; measure {mm:G4} at {mat:G8} adaptor uv ({q2.X:G8},{q2.Y:G8}) curve uv ({q3.X:G8},{q3.Y:G8}) adaptor range [{ad2.FirstParameter():G8},{ad2.LastParameter():G8}] S={rsc.Evaluate(q2.X, q2.Y)} C={c3!.Evaluate(mat)}"));
                        }
                        foreach (Face f in byEdge[e.AsShape()])
                        {
                            var srf = Kerf.Engine.Topology.Brep.Tool.Surface(f);
                            bool closedOn = Kerf.Engine.Topology.Brep.Tool.IsClosed(e, f);
                            var pc = Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(Environment.GetEnvironmentVariable("KMU_REV") == "1" ? e.Reversed() : e, f, out double pa, out double pb);
                            sb.AppendLine($"      closed on face: {closedOn}");
                            sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"      face {srf?.GetType().Name} pc {pc?.GetType().Name} [{pa:G6},{pb:G6}]"));
                            if (c3 is null || srf is null || pc is null) continue;
                            int nk = int.TryParse(Environment.GetEnvironmentVariable("KMU_N"), out int nn) ? nn : 8;
                            double ta = double.TryParse(Environment.GetEnvironmentVariable("KMU_TA"), CultureInfo.InvariantCulture, out double x1) ? x1 : a;
                            double tb = double.TryParse(Environment.GetEnvironmentVariable("KMU_TB"), CultureInfo.InvariantCulture, out double x2) ? x2 : b;
                            for (int k = 0; k <= nk; k++)
                            {
                                double t = ta + (tb - ta) * k / nk;
                                var cl = Kerf.Engine.Topology.Brep.Tool.Curve(e, out Kerf.Topology.Placement lc, out _, out _)!;
                                var pw = lc.IsIdentity ? cl.Evaluate(t) : cl.Evaluate(t).Transformed(lc.Transform);
                                sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"        pointwise C=({pw.X:G7},{pw.Y:G7},{pw.Z:G7}) scale {(lc.IsIdentity ? 1 : lc.Transform.ScaleFactor)}"));
                                var p3 = c3.Evaluate(t); var uv = pc.Evaluate(t); var ps = srf.Evaluate(uv.X, uv.Y);
                                sb.AppendLine(string.Create(CultureInfo.InvariantCulture, $"        t={t:G6} C=({p3.X:G7},{p3.Y:G7},{p3.Z:G7}) uv=({uv.X:G6},{uv.Y:G6}) S=({ps.X:G7},{ps.Y:G7},{ps.Z:G7}) d={p3.DistanceTo(ps):G4}"));
                            }
                        }
                    }

                    if (meas > tol * (1 + 1e-6) || all)
                    {
                        sb.AppendLine(string.Create(CultureInfo.InvariantCulture,
                            $"    e{i + 1} tol {tol:G6} meas {meas:G6} x{meas / tol:G4} | {fig} | sp={Kerf.Engine.Topology.Brep.Tool.SameParameter(e)} faces {byEdge[e.AsShape()].Count}"));
                    }
                }
            }
        }

        File.WriteAllText(outPath, sb.ToString());
    }
}
