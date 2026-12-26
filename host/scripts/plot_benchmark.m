%% Generate 300 DPI engineering charts from STM32F103C8T6 HIL benchmark results (relative paths)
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
f0 = double(res.f0_hz);

%% Figure 1: 48 kHz Real-Time CPU Utilization & Speedup + Accuracy Trade-off
m_filt = modes(2:end);
nM = numel(m_filt);
labels = cell(nM, 1);
cpu_mean = zeros(nM, 1);
cyc_samp = zeros(nM, 1);
drop_db  = zeros(nM, 1);
sqnr_db  = zeros(nM, 1);
rt_ok    = false(nM, 1);

for i = 1:nM
    m = m_filt(i);
    labels{i}   = strrep(m.short_name, '_', ' ');
    cpu_mean(i) = m.cpu_pct_48k_mean;
    cyc_samp(i) = m.cyc_per_sample_mean;
    drop_db(i)  = m.drop_3260hz_db;
    sqnr_db(i)  = m.sqnr_vs_f64_db;
    rt_ok(i)    = logical(m.realtime_48k_ok);
end

fig1 = figure('Position', [80 80 1120 480], 'Color', 'w');

subplot(1,2,1);
y_pos = 1:nM;
b1 = barh(y_pos, cpu_mean, 0.62, 'FaceColor', 'flat');
for i = 1:nM
    if rt_ok(i)
        b1.CData(i,:) = [0.12 0.47 0.71];
    else
        b1.CData(i,:) = [0.84 0.19 0.15];
    end
end
set(gca, 'XScale', 'log', 'YTick', y_pos, 'YTickLabel', labels, 'YDir', 'reverse', 'FontSize', 9.5);
grid on; hold on;
xline(100, '--r', 'LineWidth', 1.6);
text(115, 0.52, '100% Real-Time Limit (1500 cyc/s)', 'Color', [0.78 0.12 0.12], 'FontSize', 8.2, 'FontWeight', 'bold');
xlim([1, 1.5e5]); ylim([0.2, nM + 0.65]);
xlabel('48 kHz CPU Utilization on STM32F103 @ 72 MHz (%, log scale)');
title(sprintf('TIM2->TIM3 72 MHz Real-Time Feasibility (No FPU)\nBS IIR Q31 vs F32: %.2fx | LP FIR Q15 vs F32: %.2fx', ...
    res.speedup_iir_bs_q31_vs_f32, res.speedup_fir_lp_q15_vs_f32), 'FontSize', 10.2);
for i = 1:nM
    tag = 'PASS';
    if ~rt_ok(i), tag = 'OVER'; end
    text(cpu_mean(i) * 1.15, y_pos(i), sprintf('%.1f%% (%.0f cyc) [%s]', cpu_mean(i), cyc_samp(i), tag), ...
        'VerticalAlignment', 'middle', 'FontSize', 8.3, 'FontWeight', 'bold');
end

subplot(1,2,2);
idx_fp = [2, 3, 4, 5, 7];
lbl_fp = labels(idx_fp);
mat_acc = [drop_db(idx_fp), sqnr_db(idx_fp)];
b2 = bar(1:numel(idx_fp), mat_acc, 'grouped');
b2(1).FaceColor = [0.12 0.47 0.71];
b2(2).FaceColor = [0.17 0.63 0.17];
set(gca, 'XTick', 1:numel(idx_fp), 'XTickLabel', lbl_fp, 'FontSize', 8.8);
xtickangle(18);
grid on; ylim([0 165]);
ylabel('Magnitude / dB');
legend('3260 Hz Tone Attenuation (dB)', 'SQNR vs MATLAB float64 (dB)', 'Location', 'northeast');
title('Fixed-Point Precision vs Double Reference (Real STM32 Output)', 'FontSize', 10.2);
for k = 1:numel(idx_fp)
    text(k - 0.15, mat_acc(k,1) + 3.5, sprintf('%.1f', mat_acc(k,1)), 'HorizontalAlignment', 'center', 'FontSize', 8);
    text(k + 0.15, mat_acc(k,2) + 3.5, sprintf('%.1f', mat_acc(k,2)), 'HorizontalAlignment', 'center', 'FontSize', 8);
end

exportgraphics(fig1, fullfile(figDir, 'fig1_stm32_cpu_speedup.png'), 'Resolution', 300);

%% Figure 2: Real STM32F103 Output Speech Spectra & Q31 vs Q15 Notch Zoom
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
fprintf('Saved 300 DPI hardware benchmark figures to %s\n', figDir);
