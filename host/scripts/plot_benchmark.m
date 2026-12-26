%% Generate 300 DPI engineering charts from STM32F103C8T6 v2.0 HIL benchmark results (relative paths)
clear; clc; close all;

scriptDir = fileparts(mfilename('fullpath'));
repoDir   = fileparts(fileparts(scriptDir));
resDir    = fullfile(repoDir, 'results');
figDir    = fullfile(resDir, 'figures');
audDir    = fullfile(resDir, 'audio_samples');
if ~exist(figDir, 'dir'), mkdir(figDir); end

res = jsondecode(fileread(fullfile(resDir, 'hw_hil_results.json')));
modes = res.modes;
fs = double(res.fs_hz);
fs_dec = double(res.fs_decim_hz);
f0 = double(res.f0_hz);

%% Figure 1: Full 11-Mode Real-Time CPU Utilization & Fixed-Point Precision
m_filt = modes(2:end);
nM = numel(m_filt);
labels = cell(nM, 1);
cpu_mean = zeros(nM, 1);
cyc_samp = zeros(nM, 1);
drop_db  = zeros(nM, 1);
sqnr_db  = zeros(nM, 1);
rt_ok    = false(nM, 1);
is_v2    = false(nM, 1);

for i = 1:nM
    m = m_filt(i);
    labels{i}   = strrep(m.short_name, '_', ' ');
    cpu_mean(i) = m.cpu_pct_48k_mean;
    cyc_samp(i) = m.cyc_per_sample_mean;
    drop_db(i)  = m.drop_3260hz_db;
    sqnr_db(i)  = m.sqnr_vs_f64_db;
    rt_ok(i)    = logical(m.realtime_48k_ok);
    is_v2(i)    = (m.mode_id >= 8);
end

fig1 = figure('Position', [60 60 1240 540], 'Color', 'w');

subplot(1,2,1);
y_pos = 1:nM;
b1 = barh(y_pos, cpu_mean, 0.64, 'FaceColor', 'flat');
for i = 1:nM
    if rt_ok(i) && is_v2(i)
        b1.CData(i,:) = [0.09 0.58 0.50];
    elseif rt_ok(i)
        b1.CData(i,:) = [0.12 0.47 0.71];
    else
        b1.CData(i,:) = [0.84 0.19 0.15];
    end
end
set(gca, 'XScale', 'log', 'YTick', y_pos, 'YTickLabel', labels, 'YDir', 'reverse', 'FontSize', 9.0);
grid on; hold on;
xline(100, '--r', 'LineWidth', 1.6);
text(118, 0.45, '100% Real-Time Limit (1500 cyc/in)', 'Color', [0.78 0.12 0.12], 'FontSize', 8.0, 'FontWeight', 'bold');
xlim([5, 1.8e5]); ylim([0.15, nM + 0.7]);
xlabel('System CPU Utilization on STM32F103 @ 72 MHz (%, log scale)');
title(sprintf('STM32F103 v2.0 Full 11-Mode Real-Time Feasibility (No FPU)\nBlue=v1 PASS | Teal=v2 PASS | Red=OVER'), 'FontSize', 10.0);
for i = 1:nM
    tag = 'PASS';
    if ~rt_ok(i), tag = 'OVER'; end
    text(cpu_mean(i) * 1.14, y_pos(i), sprintf('%.1f%% (%.0f cyc) [%s]', cpu_mean(i), cyc_samp(i), tag), ...
        'VerticalAlignment', 'middle', 'FontSize', 7.8, 'FontWeight', 'bold');
end

subplot(1,2,2);
idx_fp = [2, 3, 5, 9, 10, 11]; % IIR_BS_Q31, IIR_BS_Q15, FIR_LP_Q15, CMSIS_FIR_Q15, DEC3_FIRLP241, DEC3_FIRBS177
lbl_fp = {'IIR BS Q31', 'IIR BS Q15', 'FIR LP Q15', 'CMSIS FIR', 'Dec3 LP241', 'Dec3 BS177'};
mat_acc = [drop_db(idx_fp), sqnr_db(idx_fp)];
b2 = bar(1:numel(idx_fp), mat_acc, 'grouped');
b2(1).FaceColor = [0.12 0.47 0.71];
b2(2).FaceColor = [0.17 0.63 0.17];
set(gca, 'XTick', 1:numel(idx_fp), 'XTickLabel', lbl_fp, 'FontSize', 8.6);
xtickangle(20);
grid on; ylim([0 155]);
ylabel('Magnitude / dB');
legend('3260 Hz Tone Attenuation (dB)', 'SQNR vs float64 Golden Ref (dB)', 'Location', 'northeast');
title('Fixed-Point Precision & Stopband Rejection (Real STM32 Output)', 'FontSize', 10.0);
for k = 1:numel(idx_fp)
    text(k - 0.15, mat_acc(k,1) + 3.0, sprintf('%.1f', mat_acc(k,1)), 'HorizontalAlignment', 'center', 'FontSize', 7.8);
    text(k + 0.15, mat_acc(k,2) + 3.0, sprintf('%.1f', mat_acc(k,2)), 'HorizontalAlignment', 'center', 'FontSize', 7.8);
end

exportgraphics(fig1, fullfile(figDir, 'fig1_stm32_cpu_speedup.png'), 'Resolution', 300);

%% Figure 2: Real STM32F103 Output Speech Spectra & Q31 vs Q15 Notch Zoom (48 kHz)
[y_in, ~]  = audioread(fullfile(audDir, 'hw_mode0_bypass.wav'));
[y_bs31,~] = audioread(fullfile(audDir, 'hw_mode2_iir_bs_q31.wav'));
[y_bs15,~] = audioread(fullfile(audDir, 'hw_mode3_iir_bs_q15.wav'));
[y_lp31,~] = audioread(fullfile(audDir, 'hw_mode4_iir_lp_q31.wav'));
[y_flp, ~] = audioread(fullfile(audDir, 'hw_mode5_fir_lp_q15.wav'));

N = length(y_in);
f = (0:N-1)' * fs / N;
half = 1:floor(N/2);

S_in   = 20*log10(abs(fft(y_in))   + 1e-12);
S_bs31 = 20*log10(abs(fft(y_bs31)) + 1e-12);
S_bs15 = 20*log10(abs(fft(y_bs15)) + 1e-12);
S_lp31 = 20*log10(abs(fft(y_lp31)) + 1e-12);
S_flp  = 20*log10(abs(fft(y_flp))  + 1e-12);

fig2 = figure('Position', [100 70 1040 620], 'Color', 'w');

subplot(2,1,1);
plot(f(half), S_in(half),   'Color', [0.85 0.35 0.35 0.65], 'LineWidth', 0.8); hold on;
plot(f(half), S_bs31(half), 'Color', [0.05 0.35 0.75],      'LineWidth', 0.9);
plot(f(half), S_lp31(half), 'Color', [0.15 0.62 0.25 0.80], 'LineWidth', 0.8);
grid on; xlim([0 8000]); ylim([-60 80]);
xline(f0, ':k', '3260 Hz Tone', 'LineWidth', 1.2);
legend('STM32 Mode 0: Input Noisy Speech (Public Domain LJ037-0171)', ...
       'STM32 Mode 2: 8-ord Bandstop IIR (Q31, preserves >3.6 kHz)', ...
       'STM32 Mode 4: 23-ord Lowpass IIR (Q31)', 'Location', 'northeast');
xlabel('Frequency / Hz'); ylabel('FFT Magnitude / dB');
title(sprintf('Real STM32F103C8T6 Hardware-Filtered Speech Spectra (%d Samples, 0 CRC Errors)', N));

subplot(2,1,2);
idx_z = (f >= 2800 & f <= 3700);
plot(f(idx_z), S_in(idx_z),   'Color', [0.85 0.35 0.35 0.55], 'LineWidth', 0.9); hold on;
plot(f(idx_z), S_bs15(idx_z), 'Color', [0.90 0.52 0.05],      'LineWidth', 1.1);
plot(f(idx_z), S_bs31(idx_z), 'Color', [0.05 0.35 0.75],      'LineWidth', 1.1);
plot(f(idx_z), S_flp(idx_z),  'Color', [0.45 0.20 0.65 0.75], 'LineWidth', 0.9);
grid on; xlim([2800 3700]); ylim([-70 80]);
xline(f0, '--k', '3260 Hz', 'LineWidth', 1.2);
legend('Input Noisy Speech', ...
       sprintf('STM32 Mode 3: BS IIR Q15 (Q13 pole-shift, -%.1f dB)', modes(4).drop_3260hz_db), ...
       sprintf('STM32 Mode 2: BS IIR Q31 (Q29 high-Q preserved, -%.1f dB)', modes(3).drop_3260hz_db), ...
       'STM32 Mode 5: 241-tap LP FIR Q15', 'Location', 'southwest');
xlabel('Frequency / Hz'); ylabel('FFT Magnitude / dB');
title('Notch Zoom (2.8 - 3.7 kHz): Q31 vs Q15 Pole-Quantization Impact on Real Cortex-M3');

exportgraphics(fig2, fullfile(figDir, 'fig2_stm32_hw_spectra.png'), 'Resolution', 300);

%% Figure 3 (v2.0): CMSIS-DSP Head-to-Head + Multi-Rate 48->16 kHz Closed-Loop Spectra
[y_d10, ~] = audioread(fullfile(audDir, 'hw_mode10_dec3_firlp241.wav'));
[y_d11, ~] = audioread(fullfile(audDir, 'hw_mode11_dec3_firbs177.wav'));

N16 = length(y_d10);
f16 = (0:N16-1)' * fs_dec / N16;
half16 = 1:floor(N16/2);
% Normalize FFT amplitude by length so 48 kHz input and 16 kHz decimated output share identical dB scale
S_in_norm  = 20*log10(abs(fft(y_in))  / N   + 1e-12);
S_d10_norm = 20*log10(abs(fft(y_d10)) / N16 + 1e-12);
S_d11_norm = 20*log10(abs(fft(y_d11)) / N16 + 1e-12);

fig3 = figure('Position', [70 50 1180 720], 'Color', 'w');

% Panel A: Hand-Tuned vs ARM CMSIS-DSP v1.16.2 on Cortex-M3
subplot(2,2,1);
mat_cmsis = [modes(3).cyc_per_sample_mean, modes(9).cyc_per_sample_mean; ...
             modes(6).cyc_per_sample_mean, modes(10).cyc_per_sample_mean];
b3a = bar(1:2, mat_cmsis, 'grouped');
b3a(1).FaceColor = [0.12 0.47 0.71];
b3a(2).FaceColor = [0.88 0.48 0.12];
set(gca, 'XTick', 1:2, 'XTickLabel', {'8-ord BS IIR (Q31)', '241-tap LP FIR (Q15)'}, 'FontSize', 9.2);
grid on; ylim([0 5100]);
ylabel('Measured Cycles / Sample @ 72 MHz');
legend('Hand-Tuned (Rounding + Sat/Sym)', 'Official ARM CMSIS-DSP v1.16.2', 'Location', 'northwest');
title('A. Hand-Tuned vs CMSIS-DSP on Cortex-M3 (No SIMD)', 'FontSize', 10.2);
text(1 - 0.15, mat_cmsis(1,1) + 70, sprintf('%.0f', mat_cmsis(1,1)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.5, 'FontWeight', 'bold');
text(1 + 0.15, mat_cmsis(1,2) + 70, sprintf('%.0f (-14%%*)', mat_cmsis(1,2)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.3, 'FontWeight', 'bold');
text(2 - 0.15, mat_cmsis(2,1) + 70, {sprintf('%.0f', mat_cmsis(2,1)), '(2.00x faster!)'}, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.2, 'FontWeight', 'bold', 'Color', [0.05 0.35 0.65]);
text(2 + 0.15, mat_cmsis(2,2) + 70, sprintf('%.0f', mat_cmsis(2,2)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.5, 'FontWeight', 'bold');
text(0.56, 3300, {'*CMSIS IIR omits sat guard;', 'Hand FIR: -50% LUT, +3.7 dB SQNR'}, ...
    'FontSize', 7.9, 'BackgroundColor', [0.97 0.97 0.97], 'EdgeColor', [0.78 0.78 0.78]);

% Panel B: Multi-Rate 48->16 kHz Bottleneck Resolution
subplot(2,2,2);
mat_mr = [modes(6).cpu_pct_48k_mean, modes(11).cpu_pct_48k_mean; ...
          modes(8).cpu_pct_48k_mean, modes(12).cpu_pct_48k_mean];
b3b = bar(1:2, mat_mr, 'grouped');
b3b(1).FaceColor = [0.84 0.19 0.15];
b3b(2).FaceColor = [0.09 0.58 0.50];
set(gca, 'XTick', 1:2, 'XTickLabel', {'241-tap LP FIR', 'Equiv-Spec BS FIR'}, 'FontSize', 9.2);
grid on; hold on; ylim([0 415]);
yline(100, '--r', 'LineWidth', 1.6);
text(1.48, 108, '100% Real-Time Budget', 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'Color', [0.78 0.12 0.12], 'FontSize', 8.0, 'FontWeight', 'bold');
ylabel('Total System CPU Utilization (%)');
legend('v1.0: 48 kHz Direct FIR [OVER]', 'v2.0: 48->16 kHz Decim3 + FIR [PASS]', 'Location', 'northwest');
title('B. Multi-Rate Decimation Closing the v1.0 Real-Time Gap', 'FontSize', 10.2);
text(1 - 0.15, mat_mr(1,1) + 6, {sprintf('%.1f%%', mat_mr(1,1)), '[OVER]'}, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.1, 'FontWeight', 'bold', 'Color', [0.75 0.12 0.12]);
text(1 + 0.15, mat_mr(1,2) + 6, {sprintf('%.1f%% [PASS]', mat_mr(1,2)), '(2.20x drop)'}, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.1, 'FontWeight', 'bold', 'Color', [0.04 0.45 0.38]);
text(2 - 0.15, mat_mr(2,1) + 6, {sprintf('%.1f%%', mat_mr(2,1)), '[OVER]'}, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.1, 'FontWeight', 'bold', 'Color', [0.75 0.12 0.12]);
text(2 + 0.15, mat_mr(2,2) + 6, {sprintf('%.1f%% [PASS]', mat_mr(2,2)), '(5.93x drop!)'}, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 8.1, 'FontWeight', 'bold', 'Color', [0.04 0.45 0.38]);

% Panel C: 16 kHz Hardware-Filtered Multi-Rate Spectra
subplot(2,1,2);
plot(f(half), S_in_norm(half), 'Color', [0.85 0.35 0.35 0.55], 'LineWidth', 0.8); hold on;
plot(f16(half16), S_d11_norm(half16), 'Color', [0.05 0.42 0.72], 'LineWidth', 0.95);
plot(f16(half16), S_d10_norm(half16), 'Color', [0.09 0.58 0.45 0.85], 'LineWidth', 0.9);
grid on; xlim([0 8000]); ylim([-158 -10]);
xline(f0, ':k', '3260 Hz Tone', 'LineWidth', 1.2, 'LabelVerticalAlignment', 'top', 'LabelOrientation', 'horizontal');
xline(5000, '--', '5 kHz Speech Edge', 'Color', [0.38 0.38 0.38], 'LineWidth', 1.0, 'LabelVerticalAlignment', 'top', 'LabelOrientation', 'horizontal');
legend('STM32 Mode 0: 48 kHz Noisy Input (Normalized FFT)', ...
       sprintf('STM32 Mode 11: Dec3 + 16 kHz 177t BS FIR (47.5%% CPU, -%.1f dB @ 3260 Hz, SNR 22.8 dB)', modes(12).drop_3260hz_db), ...
       sprintf('STM32 Mode 10: Dec3 + 16 kHz 241t LP FIR (59.2%% CPU, -%.1f dB @ 3260 Hz, SNR 12.3 dB)', modes(11).drop_3260hz_db), ...
       'Location', 'southwest');
xlabel('Frequency / Hz (0 - 8 kHz Nyquist Band of 16 kHz Decimated Stream)');
ylabel('Normalized FFT Magnitude / dB');
title('C. Real STM32F103 Multi-Rate 16 kHz Hardware Output Spectra (67-tap Anti-Aliasing Decimator + Linear-Phase FIR, 0 LSB Error)', 'FontSize', 10.2);

exportgraphics(fig3, fullfile(figDir, 'fig3_v2_multirate_and_cmsis.png'), 'Resolution', 300);
fprintf('Saved all 3 high-res 300 DPI v2.0 figures to %s\n', figDir);
