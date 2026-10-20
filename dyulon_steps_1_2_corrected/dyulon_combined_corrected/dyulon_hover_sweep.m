function results=dyulon_hover_sweep()
% Sweep MTOW and front/rear CG offset. Writes CSV and feasibility heatmap.
p0=dyulon_params();
masses=25:2.5:45; cg_offsets=-0.25:0.05:0.25;
N=numel(masses)*numel(cg_offsets);
rows=zeros(N,6); k=0;
for im=1:numel(masses)
 for ic=1:numel(cg_offsets)
  p=p0;p.mass=masses(im);
  % Positive CG shift forward means motor coordinates shift backward.
  p.r_motor(:,1)=p0.r_motor(:,1)-cg_offsets(ic);
  try
   r=dyulon_hover_trim(p,false);
   ok=r.success; rpm_peak=max(r.rpm); tilt_peak=max(abs(r.beta_joint_deg));
   residual=r.residual_norm;
  catch ME
   warning('Trim failed at mass %.1f kg, CG %.2f m: %s',p.mass,cg_offsets(ic),ME.message);
   ok=false;rpm_peak=NaN;tilt_peak=NaN;residual=NaN;
  end
  k=k+1;rows(k,:)=[p.mass,cg_offsets(ic),ok,rpm_peak,tilt_peak,residual];
 end
end
results=array2table(rows,'VariableNames',{'mass_kg','cg_forward_m','trim_feasible','max_rpm','max_abs_joint_deg','normalized_residual'});
writetable(results,'dyulon_hover_sweep.csv');
figure('Name','Hover feasibility vs mass and CG');
imagesc(cg_offsets,masses,reshape(rows(:,3),numel(cg_offsets),numel(masses))');
set(gca,'YDir','normal');colorbar;caxis([0 1]);
xlabel('CG forward shift (m)');ylabel('Mass (kg)');title('Hover trim feasible (1) / infeasible (0)');
end
