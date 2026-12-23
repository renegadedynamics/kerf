- **The check that a chamfer is on its distance costs far less round a rim with rounded corners; no result changes**
  (decision 82501). Chamfering the 20 edges round a housing's end took 5.2 ms and 6.4 MB in 0.12.1, 16.8 ms and 52 MB with
  the check, and takes 6.5 ms and 6.9 MB now.
