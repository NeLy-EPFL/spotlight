"""Default IK prior weights. Plain numbers only, no flexik import, so the
CLI can read them for its own default values without requiring flexik
installed just to parse `--help` or run with `--inverse-kinematics.enabled`
off. See `invkin.neuromechfly.solve_period_ik` for how each one is used.
"""

# Swept 0.01 (FlexIK's own NeuroMechFly example, 10x its library default)
# through 0.5 against this project's rendered 3D reconstructions (mismatch
# rejection off, so a bad fit shows up instead of being dropped): 0.5/0.25
# stay stable and plausible throughout; 0.1 shows occasional single-frame
# outliers; 0.05 bends a mid-leg unrealistically in every frame; 0.01
# collapses into tangled poses (the underconstrained-observation failure
# mode FlexIK's own docs warn about). 0.2 is tighter than 0.25 while
# staying clear of the 0.1 cutoff. (Swept with FlexIK's old
# `SequenceSolver(neutral_weight=...)`, whose neutral prior is the same as
# the current `SolverConfig.add_dof_neutral_prior`.)
NEUTRAL_WEIGHT = 0.2

# Pull of each DOF toward its value in the previous frame
# (`SolverConfig.add_dof_smoothness_prior`); 0 disables it. Swept 0.5 and 2
# (with `UPRIGHT_WEIGHT` 3): 0.5 cuts frame-to-frame joint-angle jitter by
# ~8% at no cost in fit; 2 starts rejecting more frames.
SMOOTHNESS_WEIGHT = 0.5

# Pull of the root's up axis toward world up
# (`SolverConfig.add_root_upright_prior`); 0 disables it. A top-down 2D view
# barely constrains the body's pitch and roll, so without it the DOF neutral
# prior tilts the body ~20 deg nose-down instead of bending the legs. Swept
# 0.3 through 10: the 2D fit is unaffected throughout; 3 keeps the median
# pitch within ~2 deg of level while still letting the body pitch a little.
UPRIGHT_WEIGHT = 3.0
