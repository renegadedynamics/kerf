### Fixed: a corner where an outside edge and an inside edge are blended is said to be a patch (lane MXC)

- **New warning where an outside and an inside edge end at one corner and another edge there is left sharp**
  (`fillet.corner-patched`, now of chamfers too; kernel decision 95101). The corner is filled with a smooth patch that isn't
  the exact shape, and nothing said so: a bracket's inner corner and one front edge rounded 2 take 7.929 where one after the
  other they take 8.207. The message names the corner and says how to have the exact one. The results themselves are unchanged.
