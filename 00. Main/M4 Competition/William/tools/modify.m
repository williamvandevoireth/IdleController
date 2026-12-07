function c = modify(c0,du,gt,gi,k,id,amb)
% small change of a bench-proven controller: nominal retard du, throttle-channel gain gt, ignition-channel gain gi.
% The ignition gain in degCA per rad/s is kept (times gi) when du changes; u_alpha_nom is moved by the model.
c = c0; du0 = c0.ISCS_Tu(2,2);
X0 = linplant(id,k,amb,c0.ISCS_Ty,du0,0); X1 = linplant(id,k,amb,c0.ISCS_Ty,du,0);
c.ISCS_Tu = diag([c0.ISCS_Tu(1,1) + (X1.u_alpha - X0.u_alpha), du]);
s1 = gt*c0.ISCS_Tu(1,1)/c.ISCS_Tu(1,1);  s2 = gi*du0/du;
c.ISCS_Cd = [s1*c0.ISCS_Cd(1,:); s2*c0.ISCS_Cd(2,:)];  c.ISCS_Dd = [s1*c0.ISCS_Dd(1); s2*c0.ISCS_Dd(2)];
end
