%% Prepare Public Domain 48 kHz test speech (LJ Speech LJ037-0171) + filter specifications & float64 golden refs
% Usage:
%   matlab -batch "run('host/scripts/prepare_public_audio.m')"
clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
repoDir   = fileparts(fileparts(scriptDir));
projDir   = fileparts(repoDir);

rawWavPath = fullfile(projDir, 'tmp', 'LJ037-0171.wav');
workDir    = fullfile(projDir, 'tmp', 'public_data');
audioDir   = fullfile(repoDir, 'results', 'audio_samples');
specPath   = fullfile(repoDir, 'host', 'filter_specs.json');

if ~exist(workDir, 'dir'), mkdir(workDir); end
if ~exist(audioDir, 'dir'), mkdir(audioDir); end
assert(exist(rawWavPath, 'file') == 2, 'Public domain WAV not found: %s', rawWavPath);

[x_raw, fs_raw] = audioread(rawWavPath);
if size(x_raw, 2) > 1, x_raw = mean(x_raw, 2); end
fs = 48000;
f0 = 3260;

% High-precision polyphase anti-aliasing resample from 22,050 Hz -> 48,000 Hz (ratio 320 / 147)
[p_rs, q_rs] = rat(fs / fs_raw);
x_48k = resample(x_raw, p_rs, q_rs);

% Trim to exact multiple of 128 samples (frame size) for zero-padding-free full-length HIL
frame_len = 128;
N = floor(length(x_48k) / frame_len) * frame_len;
x = x_48k(1:N);
x = x(:);

% Inject 3260 Hz single-tone interference at exact 16.00 dB input SNR
target_snr_db = 16.0;
t = (0:N-1)' / fs;
tone_unit = sin(2 * pi * f0 * t);
p_speech = mean(x.^2);
p_tone_target = p_speech / (10^(target_snr_db / 10));
A = sqrt(2 * p_tone_target);
xn = x + A * tone_unit;

% Scale both clean & noisy speech together so max|xn| = 0.85 (1.4 dB headroom against filter overshoot)
pcm_scale = 0.85 / max(abs(xn));
x_q15  = int16(round(x  * pcm_scale * 32768));
xn_q15 = int16(round(xn * pcm_scale * 32768));

% Save public domain 48 kHz clean reference WAV
audiowrite(fullfile(audioDir, 'clean_ljspeech_48k.wav'), x_q15, fs);

xn_in_d = double(xn_q15) / 32768.0;
x_ref_d = double(x_q15)  / 32768.0;
snr_in_actual = 10 * log10(sum(x_ref_d.^2) / sum((xn_in_d - x_ref_d).^2));
fprintf('Public Domain LJ037-0171 resampled %d -> %d Hz: N=%d (%d frames, %.2f s), actual SNR_in=%.2f dB\n', ...
    fs_raw, fs, N, N / frame_len, N / fs, snr_in_actual);

%% Filter Design Specifications (48 kHz voice anti-interference benchmark)
Rp = 1; As = 45;
fp_lp = 2500; fst_lp = 3160;
fp_bs = [2880, 3640]; fst_bs = [3180, 3340];

% 1. 23-order Butterworth Lowpass IIR (balanced per-section DC-gain=1 SOS)
[Nord_lp, Wn_lp] = buttord(fp_lp / (fs / 2), fst_lp / (fs / 2), Rp, As);
[z_lp, p_lp, k_lp] = butter(Nord_lp, Wn_lp, 'low');
[sos_lp_bal, ~] = zp2sos(z_lp, p_lp, k_lp);
S_lp = size(sos_lp_bal, 1);
for i = 1:S_lp
    dc_g = sum(sos_lp_bal(i, 1:3)) / sum(sos_lp_bal(i, 4:6));
    sos_lp_bal(i, 1:3) = sos_lp_bal(i, 1:3) / dc_g;
end

% 2. 8-order Butterworth Bandstop IIR (balanced per-section DC-gain=1 SOS)
[Nord_bs_p, Wn_bs] = buttord(fp_bs / (fs / 2), fst_bs / (fs / 2), Rp, As);
[z_bs, p_bs, k_bs] = butter(Nord_bs_p, Wn_bs, 'stop');
[sos_bs_bal, ~] = zp2sos(z_bs, p_bs, k_bs);
S_bs = size(sos_bs_bal, 1);
for i = 1:S_bs
    dc_g = sum(sos_bs_bal(i, 1:3)) / sum(sos_bs_bal(i, 4:6));
    sos_bs_bal(i, 1:3) = sos_bs_bal(i, 1:3) / dc_g;
end
Nord_bs_total = 2 * Nord_bs_p;

% 3. 241-tap Hamming Window Linear-Phase Lowpass FIR
L_fir_lp = 241; D_fir_lp = (L_fir_lp - 1) / 2;
fc_lp = (fp_lp + fst_lp) / 2;
h_fir_lp = fir1(L_fir_lp - 1, fc_lp / (fs / 2), 'low', hamming(L_fir_lp));

% 4. 529-tap Hamming Window Linear-Phase Bandstop FIR
L_fir_bs = 529; D_fir_bs = (L_fir_bs - 1) / 2;
fc_bs = [(fp_bs(1) + fst_bs(1)) / 2, (fst_bs(2) + fp_bs(2)) / 2];
h_fir_bs = fir1(L_fir_bs - 1, fc_bs / (fs / 2), 'stop', hamming(L_fir_bs));

%% Float64 golden outputs on exact quantized input xn_q15 / 32768
y_iir_lp_ref = xn_in_d;
lp_stage_peaks = zeros(1, S_lp);
for i = 1:S_lp
    y_iir_lp_ref = filter(sos_lp_bal(i, 1:3), sos_lp_bal(i, 4:6), y_iir_lp_ref);
    lp_stage_peaks(i) = max(abs(y_iir_lp_ref));
end

y_iir_bs_ref = xn_in_d;
bs_stage_peaks = zeros(1, S_bs);
for i = 1:S_bs
    y_iir_bs_ref = filter(sos_bs_bal(i, 1:3), sos_bs_bal(i, 4:6), y_iir_bs_ref);
    bs_stage_peaks(i) = max(abs(y_iir_bs_ref));
end

y_fir_lp_ref = filter(h_fir_lp, 1, xn_in_d);
y_fir_bs_ref = filter(h_fir_bs, 1, xn_in_d);

[xc_lp, lags_lp] = xcorr(y_iir_lp_ref, x_ref_d, 200);
[~, idx_xc_lp] = max(xc_lp);
D_iir_lp = lags_lp(idx_xc_lp);

fprintf('Stage peaks: LP SOS max=%.4f, BS SOS max=%.4f, FIR LP=%.4f, FIR BS=%.4f, D_iir_lp=%d\n', ...
    max(lp_stage_peaks), max(bs_stage_peaks), max(abs(y_fir_lp_ref)), max(abs(y_fir_bs_ref)), D_iir_lp);

%% Save clean filter_specs.json (committed to repo, zero MATLAB dependency for downstream Python/CI)
spec = struct();
spec.audio_source = 'LJ Speech Dataset v1.1 (LJ037-0171.wav, Public Domain), resampled 22050 -> 48000 Hz';
spec.fs = fs;
spec.f0 = f0;
spec.N = N;
spec.snr_in_db = round(snr_in_actual, 3);
spec.fp_lp = fp_lp; spec.fst_lp = fst_lp; spec.Nord_lp = Nord_lp;
spec.fp_bs = fp_bs; spec.fst_bs = fst_bs; spec.Nord_bs = Nord_bs_total;
spec.L_fir_lp = L_fir_lp; spec.D_fir_lp = D_fir_lp;
spec.L_fir_bs = L_fir_bs; spec.D_fir_bs = D_fir_bs;
spec.D_iir_lp = D_iir_lp;
spec.sos_lp_bal = sos_lp_bal;
spec.sos_bs_bal = sos_bs_bal;
spec.h_fir_lp = h_fir_lp(:)';
spec.h_fir_bs = h_fir_bs(:)';
spec.lp_stage_peaks = lp_stage_peaks;
spec.bs_stage_peaks = bs_stage_peaks;

fid = fopen(specPath, 'w');
fwrite(fid, jsonencode(spec, 'PrettyPrint', true), 'char');
fclose(fid);

% Save working binary files to tmp/public_data/ (used by HIL benchmark, not committed to git)
write_raw(fullfile(workDir, 'x_clean_q15.bin'),  x_q15,        'int16');
write_raw(fullfile(workDir, 'xn_noisy_q15.bin'), xn_q15,       'int16');
write_raw(fullfile(workDir, 'ref_iir_lp.f64'),   y_iir_lp_ref, 'double');
write_raw(fullfile(workDir, 'ref_iir_bs.f64'),   y_iir_bs_ref, 'double');
write_raw(fullfile(workDir, 'ref_fir_lp.f64'),   y_fir_lp_ref, 'double');
write_raw(fullfile(workDir, 'ref_fir_bs.f64'),   y_fir_bs_ref, 'double');

fprintf('Saved filter_specs.json -> %s\n', specPath);
fprintf('Saved working binaries  -> %s\n', workDir);

function write_raw(path, arr, prec)
    f = fopen(path, 'wb');
    fwrite(f, arr, prec);
    fclose(f);
end
