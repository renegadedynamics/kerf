- **A chamfer's time limit holds with the thread pool busy** (decision 2662). `ChamferOptions.TimeLimit` was kept by a
  timer, whose callback needs a free thread-pool thread: with every one busy (other parallel work in the same process),
  the construction ran seconds past its limit, or finished and was returned as a success where the option says it fails
  with `fillet.time-limit`. Kerf's own construction now also reads the clock at each of its steps, and stops at the first
  past the limit. Chamfers that finish within their limit are unchanged.
