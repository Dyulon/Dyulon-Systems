function p = dyulon_params()
% DYULON_PARAMS  Preliminary aircraft model. Assumed data are NOT validated.
p.mass = 35;
p.g = 9.81;
p.rho = 1.225;
p.V_cruise = 125/3.6;
p.S = 2*p.mass*p.g/(p.rho*20^2*1.05); % sizing estimate, not CAD area
p.AR = 7.5;
p.b = sqrt(p.AR*p.S);
p.cbar = p.S/p.b;
p.I = diag([0.030,0.018,0.048]*p.mass*p.b^2); % provisional
p.r_motor = [0.60,-0.28*p.b/2,0.03;
             0.60, 0.28*p.b/2,0.03;
            -0.80,-0.18*p.b/2,0.03;
            -0.80, 0.18*p.b/2,0.03];
p.D = [22 22 18 18]*0.0254;
p.Ct0 = [0.105 0.105 0.092 0.092];
p.Cq0 = [0.0065 0.0065 0.0055 0.0055];
p.Kt0 = p.Ct0.*p.rho.*p.D.^4/(4*pi^2);
p.Kq0 = p.Cq0.*p.rho.*p.D.^5/(4*pi^2);
% +1 means reaction moment along thrust direction; verify spin convention.
p.spin = [-1 1 1 -1];
% Motor order: FL FR RL RR. Body axes FRD (x forward, y right, z down).
% Mechanical joint coordinates: FRONT positive = tilts UP toward forward;
% REAR negative = tilts DOWN toward forward (opposite joint rotation).
% Both propeller groups produce UPWARD THRUST at joint=0 and FORWARD
% THRUST at their respective cruise stops. Rear pusher blade orientation
% is accounted for in thrust direction; it must not reverse hover thrust.
% Joint-to-thrust mapping: theta = joint_sign .* (beta_joint - joint_zero).
% theta=0 upward thrust; theta=+90 deg forward thrust.
p.joint_sign = [1 1 -1 -1];
p.joint_zero = deg2rad([0 0 0 0]);
% These limits are provisional mechanical stops, NOT measured from CAD.
% Front: -5..100 degrees. Rear: -100..5 degrees.
p.joint_min = deg2rad([-5 -5 -100 -100]);
p.joint_max = deg2rad([100 100 5 5]);
p.joint_hover = p.joint_zero;
p.joint_cruise = deg2rad([90 90 -90 -90]);
% Derived PHYSICAL thrust angle limits (used only for diagnostics).
p.tilt_min = min(p.joint_sign.*(p.joint_min-p.joint_zero), ...
                 p.joint_sign.*(p.joint_max-p.joint_zero));
p.tilt_max = max(p.joint_sign.*(p.joint_min-p.joint_zero), ...
                 p.joint_sign.*(p.joint_max-p.joint_zero));
% Provisional RPM upper bounds ONLY; replace with hardware limits.
p.rpm_max = [9000 9000 9000 9000];
p.omega_max = p.rpm_max*2*pi/60;
% Placeholder aerodynamic lookup tables from original project.
p.alpha_deg = [-8 -6 -4 -2 0 2 4 6 8 10 12 14 16 18];
p.CL = [-.61 -.40 -.19 0 .20 .40 .59 .76 .90 1.01 1.07 1.00 .80 .55];
p.CD = [.058 .038 .025 .018 .015 .016 .020 .028 .042 .060 .086 .124 .178 .245];
p.Cm = [-.008 -.010 -.012 -.013 -.014 -.016 -.018 -.020 -.023 -.027 -.031 -.037 -.040 -.042];
p.Cm_q = -8; p.Cl_p = -.45; p.Cn_r = -.12;
p.Cl_beta = -.08; p.Cn_beta = .005; p.Cy_beta = -.15;
p.Cl_da = .17;
% No credible elevon pitching effectiveness yet: intentionally not invented.
p.Cm_de = NaN;
p.prop_model = 'static_only';
p.note = 'All prop/aero/inertia/limits values provisional; no feasibility proof.';
end
