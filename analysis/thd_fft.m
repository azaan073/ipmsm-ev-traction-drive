% Get current and time

t = out.Ip.time;
i = out.Ip.signals.values;

% Remove startup transient
idx = t > 0.1;
t = t(idx);
i = i(idx);

% Remove DC component
i = i - mean(i);

% Sampling frequency
Fs = 1/mean(diff(t));

% Total RMS current
Irms = rms(i);

% FFT
N = length(i);

Y = fft(i);

P2 = abs(Y/N);

P1 = P2(1:floor(N/2)+1);

P1(2:end-1) = 2*P1(2:end-1);

f = Fs*(0:floor(N/2))/N;

% Find fundamental near 50 Hz
fund_band = find(f >= 45 & f <= 55);

[~,k] = max(P1(fund_band));

idxFund = fund_band(k);

FundamentalFreq = f(idxFund);

% Fundamental RMS
I1_peak = P1(idxFund);

I1_rms = I1_peak/sqrt(2);

% Harmonic RMS
Iharm_rms = sqrt(Irms^2 - I1_rms^2);

% THD
THD = (Iharm_rms/I1_rms)*100;

% Distortion Factor
DF = I1_rms/Irms;

% Display results
fprintf('\n');
fprintf('Fundamental Frequency = %.2f Hz\n', FundamentalFreq);
fprintf('Total RMS Current     = %.4f A\n', Irms);
fprintf('Fundamental RMS       = %.4f A\n', I1_rms);
fprintf('Harmonic RMS          = %.4f A\n', Iharm_rms);
fprintf('THD                   = %.2f %%\n', THD);
fprintf('Distortion Factor     = %.4f\n', DF);

% FFT Plot
figure;
plot(f,P1);
grid on;
xlim([0 2000]);
xlabel('Frequency (Hz)');
ylabel('Amplitude');
title('Current Harmonic Spectrum');
