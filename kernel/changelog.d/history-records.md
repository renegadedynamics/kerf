- **The records of `ThickSolid`, `Hollow`, `Thicken` and `Sweeps.Sweep` name what they keep** (Swarf's request 27(a);
  decision 32710). A thick solid's walls, a thickened face's own side and their edges and vertices are in the result
  as new shapes the kernel wrote into; each is now modified into what stands for it, where the record named it
  nowhere and so called it new. A sweep's first profile's edges and vertices are modified into their copies at the
  start of the result, and the last profile's generate their copies at the end. A face's offset still there past its
  centre is still found (`offset.too-large`), a face kept as a wall not mistaken for it.
- **A thick solid's record names the pieces of an edge between two openings** (decision 32712). With two faces side by
  side left open, the edge between them is cut where the walls meet it, and the pieces left under those walls are
  now named as it, modified, where the record called it removed.
