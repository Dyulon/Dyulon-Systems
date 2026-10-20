DYULON: Combined Step 1 + Step 2 (corrected joint convention)

Motor order: FL FR RL RR. Body FRD axes.
Front physical assemblies tilt UP toward forward flight: joint +90 deg.
Rear physical assemblies tilt DOWN toward forward flight: joint -90 deg.
Both groups generate upward thrust in hover (joint 0 deg), forward thrust
in cruise. Rear pusher mounting is not a reversal of thrust in hover.

Mechanical joint-to-thrust mapping:
  theta = p.joint_sign .* (beta_joint - p.joint_zero)
  p.joint_sign = [+1 +1 -1 -1]
  F_i = T_i * [sin(theta_i); 0; -cos(theta_i)]

This is a modeling convention. Verify physical mounting, servo axis signs,
rotor rotation signs, and mechanical limits against CATIA/hardware.

Run in MATLAB R2024b:
  dyulon_smoke_test
  dyulon_step2_run             % needs Optimization Toolbox (fmincon)
  results = dyulon_hover_sweep();

Step 1 files: params, wrench, aero, hover_check, smoke_test.
Step 2 files: hover_trim, control_authority, hover_sweep, step2_run.

The hover solver optimizes four RPMs and four mechanical joint angles.
No elevon dynamics, inflow-dependent propeller model, battery model, or
6-DOF Simulink plant yet. Coefficients and RPM/tilt limits are assumed.
The local linearized moment bounds are COUPLED, not isolated authority.
