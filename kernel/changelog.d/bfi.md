### Faster: edges against rational B-spline faces (lane BFI)

- **The edge/face intersection on a rational B-spline face drops pairs of samples proved apart by the convex hull of
  the face's poles** (decision 95301). A Boolean between a box and a loft through ellipses spent most of its time on
  thousands of extrema whose answer was "nothing here": twelve box edges against one such face took 640 ms and now take
  15 ms. Results are the same: the same faces, edges and vertices, volumes to rounding.
