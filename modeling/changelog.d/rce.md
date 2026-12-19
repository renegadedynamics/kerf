### Fixed (lane RCE)

- **Fixed: a Boolean, run in parallel as by default, could rarely give a vertex a smaller tolerance than run serially**
  (kernel decision 95201), when two of its parallel steps raised the same vertex at the same moment. Results no longer
  depend on the threads' timing. No Boolean in the tests was seen to change.
