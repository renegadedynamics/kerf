- **Set `TieredCompilationQuickJitForLoops` to false in your own program until .NET fixes its JIT** (the kernel's
  decision 10101): .NET 10.0.11's on-stack replacement on arm64 can quietly miscompile a method part way through a long
  loop. A library can't set it for its callers; the kernel's CHANGELOG and README say why, what it costs and how to
  reproduce the fault (`kernel/tools/jit-osr-repro`). Kerf.Modeling's tests now set it.
