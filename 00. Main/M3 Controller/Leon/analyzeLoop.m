
function D = analyzeMISO(L,w)
% ANALYZEMISO
% Frequency-domain analysis of a MISO open-loop system.
%
% L: Open-loop system (1 output, multiple inputs)
% w: Frequency vector [rad/s]

    if nargin < 2 || isempty(w)
        w = logspace(-2,4,10000);
    end

    [ny,nu] = size(L);

    if ny ~= 1
        error('This function expects one output.');
    end

    fprintf('\n============================================\n');
    fprintf('          MISO CONTROLLER ANALYSIS          \n');
    fprintf('============================================\n');

    %% Closed loop

    T = feedback(L,1);
    S = feedback(1,L);

    D.Stable = isstable(T);

    D.ClosedLoopPoles = pole(T);

    fprintf('\n--- CLOSED LOOP ---\n');
    fprintf('Number of inputs: %d\n',nu);
    fprintf('Number of outputs: %d\n',ny);
    fprintf('Closed loop stable: %d\n',D.Stable);

    %% Frequency response

    H = freqresp(L,w);

    sigmaMax = zeros(size(w));
    sigmaMin = zeros(size(w));

    for k = 1:length(w)

        Hk = H(:,:,k);
        s = svd(Hk);

        sigmaMax(k) = max(s);
        sigmaMin(k) = min(s);

    end

    D.SigmaMax = sigmaMax;
    D.SigmaMin = sigmaMin;
    D.Frequency = w;

    [D.PeakSigmaMax,idx] = max(sigmaMax);
    D.PeakSigmaMaxFrequency = w(idx);

    %% Sensitivity functions

    Sw = squeeze(freqresp(S,w));
    Tw = squeeze(freqresp(T,w));

    D.Sensitivity = Sw(:);
    D.ComplementarySensitivity = Tw(:);

    [D.Ms,idx] = max(abs(D.Sensitivity));
    D.MsFrequency = w(idx);

    [D.Mt,idx] = max(abs(D.ComplementarySensitivity));
    D.MtFrequency = w(idx);

    %% Individual input channels

    D.Channels = cell(nu,1);

    fprintf('\n--- INDIVIDUAL CHANNELS ---\n');

    for i = 1:nu

        Li = L(:,i);

        AM = allmargin(Li);

        wc = AM.PMFrequency(:);
        pm = AM.PhaseMargin(:);

        valid = isfinite(wc) & wc > 0 & isfinite(pm);

        wc = wc(valid);
        pm = pm(valid);

        D.Channels{i}.Crossover = wc;
        D.Channels{i}.PhaseMargin = pm;

        fprintf('\nInput channel %d:\n',i);

        if ~isempty(wc)

            for j = 1:length(wc)

                fprintf('Crossover: %.4f rad/s\n',wc(j));
                fprintf('Phase margin: %.2f deg\n',pm(j));

            end

        else

            fprintf('No gain crossover found.\n');

        end

    end

    %% Closed-loop performance

    if D.Stable

        D.Bandwidth = bandwidth(T);

        info = stepinfo(T);

        D.SettlingTime = info.SettlingTime;
        D.RiseTime = info.RiseTime;
        D.Overshoot = info.Overshoot;

    else

        D.Bandwidth = NaN;
        D.SettlingTime = NaN;
        D.RiseTime = NaN;
        D.Overshoot = NaN;

    end

    fprintf('\n--- PERFORMANCE ---\n');
    fprintf('Maximum singular value: %.4f\n',D.PeakSigmaMax);
    fprintf('Peak frequency: %.4f rad/s\n',D.PeakSigmaMaxFrequency);
    fprintf('Sensitivity Ms: %.4f\n',D.Ms);
    fprintf('Complementary Mt: %.4f\n',D.Mt);
    fprintf('Bandwidth: %.4f rad/s\n',D.Bandwidth);
    fprintf('Settling time: %.5f s\n',D.SettlingTime);
    fprintf('Rise time: %.5f s\n',D.RiseTime);
    fprintf('Overshoot: %.3f %%\n',D.Overshoot);

    %% Plots

    figure('Name','MISO Controller Analysis');

    tiledlayout(2,2);

    nexttile;
    semilogx(w,20*log10(sigmaMax));
    grid on;
    title('Maximum Singular Value');
    ylabel('Magnitude [dB]');

    nexttile;
    semilogx(w,20*log10(max(sigmaMin,eps)));
    grid on;
    title('Minimum Singular Value');
    ylabel('Magnitude [dB]');

    nexttile;
    semilogx(w,20*log10(abs(D.Sensitivity)));
    grid on;
    title('Sensitivity');
    ylabel('Magnitude [dB]');

    nexttile;
    semilogx(w,20*log10(abs(D.ComplementarySensitivity)));
    grid on;
    title('Complementary Sensitivity');
    ylabel('Magnitude [dB]');

    fprintf('\n============================================\n');

end
