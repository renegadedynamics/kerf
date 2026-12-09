#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
using Kerf.Fonts;   // FontStyle, TextAlign

Part plate = new Box(80, 30, 4);
Sketch label = new Text("KERF 0.5", 10, font: "Liberation Sans", fontStyle: FontStyle.Bold);
Sketch onTop = label.Moved(Placement.Translation(0, 0, 2));   // on the plate's top face
Part embossed = plate + Extrude(onTop, 1).Value;                   // 9600 + 129.622 = 9729.622
Part engraved = plate - Extrude(onTop, -0.5).Value;                // 9600 - 129.622 / 2 = 9535.189

// A note in lines, its box's top left at the origin
Sketch note = new Text("Line one\nLine two", 5, "Liberation Sans", textAlign: (TextAlign.Left, TextAlign.Top),
                       align: new Alignment(Align.Minimum, Align.Maximum));

// Along a path: each character upright on the curve
Sketch arc = new Text("ROUND THE ARC", 6, "Liberation Sans", textAlign: (TextAlign.Left, TextAlign.Bottom),
                      path: new CenterArc(new Point3D(0, 0, 0), 30, Angle.FromDegrees(0), Angle.FromDegrees(180)), positionOnPath: 0.05);
Console.WriteLine($"label area {label.Area:F3} faces {label.Faces().Count}; embossed {embossed.Volume:F3} valid {embossed.IsValid}; engraved {engraved.Volume:F3} valid {engraved.IsValid}");
Console.WriteLine($"note bbox {note.Bounds()} ; arc faces {arc.Faces().Count} bbox {arc.Bounds()}");
var H1 = new Text("H", 10, "Liberation Sans").Bounds();
Console.WriteLine($"capital H height at size 10: {H1.Maximum.Y - H1.Minimum.Y:F3}");
using (var w = Warnings.Capture()) { var t = new Text("Hi", 10, font: "No Such Family"); Console.WriteLine($"missing family warnings: [{string.Join("; ", w.Messages)}] area {t.Area:F3}"); }
var mt = Text.Make("Hi", 10, font: "No Such Family"); Console.WriteLine($"Text.Make diag: {string.Join("; ", mt.Diagnostics.Select(d => d.Code))}");
using (var w = Warnings.Capture()) { var t = new Text("Hi", 10); Console.WriteLine($"default (Arial) warnings: [{string.Join("; ", w.Messages)}] area {t.Area:F3}"); }
var mg = Text.Make("A\u4E2DB", 10, "Liberation Sans"); Console.WriteLine($"missing glyph: {mg.Error}");
var me = Text.Make("", 10, "Liberation Sans"); Console.WriteLine($"empty: {me.Error}");
