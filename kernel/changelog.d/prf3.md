### Faster: Booleans on many-faced parts (lane PRF3)

- **A Boolean's volume proof finds a result's planes parallel to a face once for each normal** (decision 94103), not
  once for each face. Results, diagnostics and the faces' order are the same, bit for bit.
- **The validity check no longer searches a planar face's edges for seams once per wire** (decision 94104): a plane
  with no triangulation has none. A face with 81 holes searched its 328 edges 82 times on every check. The statuses are
  the same.
