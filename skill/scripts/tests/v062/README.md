# Versions of v0.6.2

Created 2027-01-01. `test_b2_foundation.py` reads them to prove that a later release still opens what v0.6.2 published, and
makes the same model of it, byte for byte.

Each folder holds `files/scene.npz` as `t3build build` of v0.6.2 wrote it, `files/report.json` of schema 1 with only the keys
that describe the scene, and `robot.xml`, the MJCF that v0.6.2 made of the two. `gears`, `slide`, `spindle`, `rack` and `yoke`
are the examples of `assets/examples`. `arm`, `humanoid` and `fourbar` are the robots of `test_robot_e2e.py`, whose motors are
a preset and `dict(volts=, stall_nm=, rpm=)`.

Never write them again with a newer release: they would then prove nothing.
