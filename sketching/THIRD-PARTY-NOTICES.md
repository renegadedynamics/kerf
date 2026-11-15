# Third-party notices

Kerf.Sketching is written for Kerf. It contains no code ported from another constraint solver: its equations, its
Levenberg–Marquardt iteration and its QR factorisation are written from the published methods (sketching/docs/solver.md
cites them). No GPL or LGPL code was read for it (decision 31001's clean-room rule). Its package ships no native
libraries.

## Kerf.Modeling and Kerf.Kernel

- **What:** the packages this package depends on: Kerf.Modeling (the repository's `modeling` folder) for `Plane` and the
  edges it makes, and through it Kerf.Kernel. They aren't shipped in this package.
- **Licences:** Kerf.Modeling is under the Apache License 2.0 (derived from build123d, Apache 2.0); Kerf.Kernel is under
  the GNU Lesser General Public License 2.1 with the Open CASCADE exception, as Open CASCADE Technology's. Each
  package carries its own licence texts and notices.
