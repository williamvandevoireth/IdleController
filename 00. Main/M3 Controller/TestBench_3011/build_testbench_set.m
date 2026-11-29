%% build_testbench_set.m  -  the five controllers for the test bench session of 2026-11-30
% Rebuilds controller1-4.mat and controller6.mat in this folder (controller5.mat is Leon's file and is not rebuilt).
% controller1, 2, 6: LQGI of the manual (p. 33-36), design model = equilibrium linearization (linplant.m) plus the linearized
%                    constant-power load of P watt in the speed equation. Parameters from a search on the nonlinear model
%                    (cost J on random profiles with recorded noise, stall limits on perturbed plants), checked on other profiles.
% controller3: copy of Jeremie/controller1_Jeremie.mat
% controller4: copy of William/controller2_William.mat
% controller6 is the spare.
here = fileparts(mfilename('fullpath'));   m3 = fileparts(here);   main0 = fileparts(m3);
addpath(here, fullfile(m3,'_Testing'), m3, fullfile(m3,'_Models'), fullfile(main0,'M1 Model'), fullfile(main0,'M1 Model','models'), fullfile(main0,'M2 Identification'));

%        w_design  du_nom  P_design  log10(r1) log10(r2) log10(qw) log10(qobs)
zJer = [  90       -30      900      log10(0.045)  0      log10(52)  log10(2e-3) ];     % Jeremie's parameters
zA   = [  79.46    -27     1905      0.162     1.122      2.38      -5.098      ];     % lowest J with only one stress stall
zB   = [  78.95    -27.75  1288     -0.9453    0.4876     1.765     -4.276      ];     % also survives a dead ignition path
zC   = 0.75*zJer + 0.25*zA;   zC(2) = round(4*zC(2))/4;                                % between Jeremie's and A
Z = {zA, zB, zC};

env = designEnv();
numbers = [1 2 6];
for i = 1:3
    z = Z{i};
    c = lqgi_design(env, struct('w',z(1), 'du',z(2), 'P',z(3), 'r1',10^z(4), 'r2',10^z(5), 'qw',10^z(6), 'qobs',10^z(7)));
    save(fullfile(here, sprintf('controller%d.mat', numbers(i))), '-struct', 'c');
end
copyfile(fullfile(m3,'Jeremie','controller1_Jeremie.mat'), fullfile(here,'controller3.mat'));
copyfile(fullfile(m3,'William','controller2_William.mat'), fullfile(here,'controller4.mat'));
fprintf('controller1-4 and controller6 written to %s\n', here);

function env = designEnv()
S = load('LinModels_bench.mat');   Lm = load('LinModel_bench.mat');
env.ident = S.ident;
env.amb = struct('theta_a',Lm.theta_a_nom, 'p_a',Lm.p_a_nom, 'theta_m',Lm.theta_m_nom, 'p_e',Lm.p_e_nom);
env.k = constantsFromMain();
end

function k = constantsFromMain()
main                    % main.m starts with clear; run inside this function
k = constants;
end
