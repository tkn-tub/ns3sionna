# ns3sionna Intelligent Reflecting Surface (IRS) development workspace

- Work in this checkout of the official ns3sionna repository. Use topic branches.
- Read `README.md`, `doc/mimo-phy.md`, and the relevant implementation and
  tests before changing protocol or PHY behavior.
- Keep code maintainable and easy for humans to understand. Use descriptive
  names, straightforward control flow, and focused functions. Document the
  physical assumptions, units, and coordinate and phase conventions that
  callers need to understand or verify the model.
- Test and validate the IRS model at each development stage. Put repeatable
  regression checks in the automatic CPU suite. Compare physical outputs
  with analytical references or measurements where available, and record
  the scenario, software versions, and results.
- Use `/scratch/zubow/ns3sionna-2.0-irs` on ai1 for builds, caches and results.
  Show exact build and environment commands and installed versions, and wait
  for user approval before executing them. Keep logs under the scratch tree.
