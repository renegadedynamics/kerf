- **Checked Booleans are quicker, with the same results** (the kernel's decisions 47001 and 47002): the check of a
  Boolean's result builds the work it does for each face once for the check, where the inputs' and the result's
  classifiers each built it for a face they share. Each result, warning and error is the same, bit for bit, and a held
  result keeps no more memory.
