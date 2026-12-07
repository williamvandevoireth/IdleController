function [meas,ign,tq] = noisegen(ref,nz,seed)
% nz = [sigma_torque Nm, sigma_speed rad/s, sigma_ign degCA, torque correlation in revolutions]; one new value per crank revolution
s = RandStream('mt19937ar','Seed',seed);
rv = floor(cumsum(ref)*1e-3/(2*pi)) + 1;  n = max(rv);
a = exp(-1/max(nz(4),1e-3));
x = filter(sqrt(1-a^2),[1 -a],randn(s,n,1));
tq = nz(1)*x(rv);
m = nz(2)*randn(s,n,1);  meas = m(rv);
g = nz(3)*randn(s,n,1);  ign = g(rv);
end
