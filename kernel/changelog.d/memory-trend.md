- **Draw-lite's `meminfo h`, in a corpus case's own process, is the collector's own count of what survived its full
  collection, where it was `GC.GetTotalMemory` read afterwards** (decision 9701). That read more than survived: on
  macOS twice the growth, and on Windows some readings 8 to 10 kB high, which once let a kept box pass a leak check
  (`DrawCaseProcessTests.A_cycle_that_holds_on_to_what_it_made_fails`). `checktrend` and the 1 kB resolution are
  unchanged, and the OCCT cases that read the heap pass as before. Draw-lite only: no public API changes.
