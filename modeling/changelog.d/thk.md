### Fixed (lane THK)

- **Fixed: `Hollow`, and `Offset` with openings, failed on a solid whose side is one closed B-spline face with a seam
  ("The thick solid isn't valid: Intersecting wires")**, where the same shape cut into two faces shelled, and outwards
  could return the solid itself grown (7891 where the wall is 850) as the shell (kernel decision 95501). Such faces come
  from files (a closed surface whose weights or rows meet only within a tolerance) and from lofts joined into one face
  (lane LOC's joined loops, still held back by default). They now shell as the cut shape does, to within 1e-6 of
  its volume. Shapes that shelled before give the same results.
