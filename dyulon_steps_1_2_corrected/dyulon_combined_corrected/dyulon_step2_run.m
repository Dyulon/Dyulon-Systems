% DYULON STEP 2: constrained hover trim and local control effectiveness.
p=dyulon_params();
r=dyulon_hover_trim(p);
a=dyulon_control_authority(p,r);
% Optional design sweep (takes longer):
% results=dyulon_hover_sweep();
