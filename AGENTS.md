# ns3sionna development workspace

- Work in this checkout of the official ns3sionna repository. Use topic branches.
- Keep the separate TGax workspace and its test trees out of this project.
- Read `README.md`, `doc/mimo-phy.md`, and the relevant implementation and
  tests before changing protocol or PHY behavior.
- For RT recovery, read `doc/rt-worker-recovery.md`. Record the exact source
  commit, backend, seed and outcome for each failure-injection run.
- Run CPU-only checks before live integration tests. Describe the checks that
  were actually run and distinguish synthetic worker failures from GPU failures.
- Use `/scratch/zubow/ns3sionna-2.0` on ai1 for builds, caches and results.
  Show exact build and environment commands and installed versions, and wait
  for user approval before executing them. Keep logs under the scratch tree.
