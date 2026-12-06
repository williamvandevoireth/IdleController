function T = run_info()
%RUN_INFO  Which controller was driven in which test-bench run of 2026-11-30 (results3011).
%
% The mapping was reconstructed (2026-12-06) by feeding the measured omega_e and omega_e_desired of every run
% through the discrete controller of each candidate (e = (w_ref - w)/Ty, x+ = Ad x + Bd e, y = Cd x + Dd e,
% du = Tu(2,2)*(1+y2)) and comparing with the recorded du_ign. The matching controller reproduces du_ign with an RMS
% error below 1 deg CA (median error 0), every other candidate is off by 2 to 20 deg CA. It is NOT taken from a log book.
% NOTE: Controller_Matrixvergleich.txt (Leon) labels run 0013 as controller 8 and 0014 as controller 12; the data
% say run 0013 = controller 12 and run 0014 = controller 3.
%
% Columns: run, controller, file (relative to this folder), Tu_alpha, Tu_ign, Ty, comment

here = fileparts(mfilename('fullpath'));

run        = [10; 11; 12; 13; 14];
controller = [ 9;  2;  8; 12;  3];
comment    = ["constant reference 104.7 rad/s, 19 s; engine stalled after the load switched on (at about 10 s)"
              "full profile 120 s, load steps"
              "constant reference 104.7 rad/s, 16 s; engine stalled after the load switched on (at about 10 s)"
              "full profile 120 s, load steps"
              "full profile 120 s, load steps"];

file  = compose("ctrltest_%04d.mat", run);
Tu_a  = zeros(5,1);  Tu_i = zeros(5,1);  Ty = zeros(5,1);
for k = 1:numel(run)
    c = load(fullfile(here, sprintf('controller%d.mat', controller(k))), 'ISCS_Tu', 'ISCS_Ty');
    Tu_a(k) = c.ISCS_Tu(1,1);
    Tu_i(k) = c.ISCS_Tu(2,2);
    Ty(k)   = c.ISCS_Ty;
end

T = table(run, controller, file, Tu_a, Tu_i, Ty, comment);
end
