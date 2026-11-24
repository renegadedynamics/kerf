- **Set `TieredCompilationQuickJitForLoops` to false in your own program until .NET fixes its JIT** (the kernel's
  decision 10101): .NET 10.0.11's on-stack replacement on arm64 can quietly miscompile a method part way through a long
  loop. The kernel's CHANGELOG and README say why and what it costs. Kerf.Sketching's tests now set it.
