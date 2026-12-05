"""解析 ONELAB 的 ICL1122 双 RX 1D FFT 录制，输出距离谱和慢时间诊断图。"""
import argparse
from collections import Counter
import configparser
import json
from pathlib import Path
import struct
import warnings

import numpy as np
import matplotlib
# 用非交互式后端直接写 PNG，PowerShell 批处理时无需打开绘图窗口。
matplotlib.use("Agg")
import matplotlib.pyplot as plt


# 每次测试改这里。相对路径以本脚本所在目录为基准，也可以填绝对路径。
SCRIPT_DIR = Path(__file__).resolve().parent
INPUT_FILE = SCRIPT_DIR / "RadarData/2026_11_29_15_23_53\RadarData_1.dat"
OUTPUT_DIR = SCRIPT_DIR / "result_process/22026_11_29_15_23_53_new"


# EEMD 参数。频带单位为 Hz；按需要调整，且不得超过实际 Nyquist 频率。
EEMD_TRIALS = 100
EEMD_NOISE_RATIO = 0.1
EEMD_MAX_IMF = 10
EEMD_RANDOM_SEED = 12345
BREATH_BAND_HZ = (0.1, 0.5)
HEART_BAND_HZ = (0.8, 2.0)

# 对解缠相位的一阶差分做居中滑动平均，窗口与 MATLAB 示例一致。
PHASE_DIFF_MOVMEAN_WINDOW = 5

# 自动选择距离 bin 时使用的搜索范围（单位：米）。
# 若目标不在此区间，可修改这两个常量；显式传入 --bin 时不受此范围限制。
RANGE_MIN_M = 0.2
RANGE_MAX_M = 1.5


def settings(path):
    # ONELAB 文件中包含 Encode 等独立行和编码寄存器段。允许无等号的行，
    # 避免把这些段误当成常规键值对；本函数只读取三个参数区。
    cfg = configparser.ConfigParser(allow_no_value=True, interpolation=None, strict=False)
    cfg.read_string(path.read_bytes().decode("utf-8-sig", errors="replace"))
    chip, wave, frame = (cfg[s] for s in ("CHIPCONFIGINFO", "WAVE_INFO_0", "MULTI_WAVE_INFO"))
    # 当前组帧方式需要 MCU 封装、双 RX、不跳采，并从第 0 行和第 0 列输出。
    if (chip["DataType"], chip["MCUDataWrapper"], chip["RxChannelBit"]) != ("1dfft", "1", "3"):
        raise ValueError("Expected MCU-wrapped 1D FFT with both RX enabled")
    if chip.getint("MCUDSRate") != 1 or wave.getint("1DFFTOutputStartRow") != 0 or wave.getint("1DFFTOutputStartCol") != 0:
        raise ValueError("This reader expects no MCU decimation and zero output offsets")
    if frame.getint("ChirpsPerFrame") != wave.getint("1DFFTOutputRows"):
        raise ValueError("Expected every chirp to be output")
    # 用扫频端点和上升段时间求斜率（Hz/s）。输出列数决定收到多少个 bin，
    # FFT 计算点数用于换算每个 bin 的间隔。因此要同时读取这两个值。
    slope = (wave.getfloat("TopFreq") - wave.getfloat("IdleFreq")) / (wave.getfloat("ChirpUpTimeUS") * 1e-6)
    return (wave.getint("1DFFTOutputCols"), frame.getint("ChirpsPerFrame"),
            frame.getfloat("FrameTimeUS") * 1e-6, slope, wave.getint("RawSampleRate"), wave.getint("1DFFTCalcSize"))


def decode(data, bins, chirps):
    # 按文件顺序读取包。每个雷达帧预留 [RX, chirp, bin]，无数据的位置保留复数 NaN。
    frames, ids = [], []
    kinds = Counter()
    pos = duplicates = packets = 0
    previous = None
    while pos < len(data):
        # MCU 外包为 ICLH + 2 字节小端长度 + 类型 + 通道 + 负载 + ICLT。
        # 用长度确定下一包边界，避免把负载中恰好出现的标记字符当作包头。
        if data[pos:pos+4] != b"ICLH" or len(data)-pos < 12:
            raise ValueError(f"Invalid MCU header at byte {pos}")
        size, kind, lane = struct.unpack_from("<HBB", data, pos+4)
        end = pos+8+size
        packet = data[pos+8:end]
        if data[end:end+4] != b"ICLT":
            raise ValueError(f"Invalid MCU length/tail at byte {pos}")
        pos = end+4
        kinds[kind] += 1
        # 类型 0 承载 FFT。其他类型仍计数，供质量报告核对总包数。
        if kind != 0:
            continue
        if size != 8+4*bins or packet[0] != 0xAA or packet[-1] != 0x55:
            raise ValueError(f"Invalid FFT packet ending at {pos}")
        # 芯片内包为 AA + 3 字节包头 + 交错 I/Q + 2 字节校验 + 帧号字节 + 55。
        # 位布局取自厂家 PARSE CODE.zip 中的 python/parse_ICL1122_1dfft.py。
        h1, h2, h3 = packet[1:4]
        # h1 的最高位区分 RX，h1 的低四位和 h2 的若干位拼出 9 位 chirp 号。
        # 倒数第 2 字节的高四位是雷达帧号，按 0~15 循环。
        rx = h1 >> 7
        chirp = ((h2 & 8) << 5) | ((h1 & 15) << 4) | (h2 >> 4)
        fid = packet[-2] >> 4
        # 检查芯片数据类型、头部编码的长度、内外通道和 chirp 范围。
        if (h1 >> 4) & 7 != 3 or ((h2 & 7) << 8 | h3) != bins+1 or rx != lane or chirp >= chirps:
            raise ValueError(f"Invalid FFT header ending at {pos}")
        # 校验先按 16 位大端无符号字求和，取低 16 位与包内校验字段比较。
        words = np.frombuffer(packet[4:-4], dtype=">u2")
        if int(words.sum()) % 65536 != int.from_bytes(packet[-4:-2], "big"):
            raise ValueError(f"FFT checksum mismatch ending at {pos}")
        if previous != fid:
            # 例如帧号 15 → 0 表示正常前进一帧。跨过帧号时预留对应的空帧，
            # 让后续时间轴保留缺口。4 位帧号只能表示模 16 的步长。
            step = 1 if previous is None else (fid-previous) % 16
            for _ in range(step):
                frames.append(np.full((2, chirps, bins), complex(np.nan,np.nan), dtype=np.complex64))
                ids.append(fid)
            for j in range(step):
                ids[-1-j] = (fid-j) % 16
            previous = fid
        # 同一串字节按有符号大端 int16 解释，依次配成 I0/Q0、I1/Q1 等复数。
        row = words.view(">i2").reshape(bins, 2)
        z = row[:,0].astype(np.float32) + 1j*row[:,1]
        dst = frames[-1][rx, chirp]
        # 同一帧同一路同一 chirp 重复出现时，检查内容一致性并记录重复包数。
        if np.isfinite(dst[0]):
            if not np.array_equal(dst,z):
                raise ValueError(f"Conflicting duplicate in frame {len(frames)-1}")
            duplicates += 1
        dst[:] = z
        packets += 1
    if not frames:
        raise ValueError("No FFT data")
    return np.stack(frames), np.array(ids), dict(kinds), packets, duplicates


def longest_paired_run(present, chirp):
    # 固定 chirp，找出两路包都存在的连续帧区间。原脚本使用等间隔时间轴，
    # 因此导出时保留最长一段，避免把缺帧两侧的相位接在一起。
    frames = np.flatnonzero(present[:, :, chirp].all(axis=1))
    runs = np.split(frames, np.flatnonzero(np.diff(frames) != 1) + 1)
    run = max(runs, key=len)
    if len(run) < 8:
        raise ValueError("Insufficient contiguous slow-time samples")
    return run


def moving_average_shrink(values: np.ndarray, window: int) -> np.ndarray:
    """居中移动平均；两端用实际可用点数求平均（MATLAB movmean 的 shrink 行为）。"""
    if window < 1:
        raise ValueError("moving-average window must be positive")
    values = np.asarray(values, dtype=np.float64)
    if values.size == 0:
        return values.copy()
    left = (window - 1) // 2
    right = window // 2
    prefix = np.concatenate(([0.0], np.cumsum(values)))
    positions = np.arange(values.size)
    starts = np.maximum(0, positions - left)
    stops = np.minimum(values.size, positions + right + 1)
    return (prefix[stops] - prefix[starts]) / (stops - starts)


def evaluate_range_bins(iq, candidate_bins, alpha=0.4, beta=0.6):
    """
    评价候选 Range Bin，并利用相邻 Bin 的评分进行空间平滑。
    iq: [nframes, nbins] 复数 IQ 矩阵
    candidate_bins: 候选距离单元
    """

    eps = 1e-12

    amp_cv_list = []
    valid_ratio_list = []
    no_jump_list = []
    roughness_list = []
    activity_list = []

    for r in candidate_bins:
        x = iq[:, r]
        amp = np.abs(x)

        # 1. 幅度变化程度：变异系数
        amp_cv = np.std(amp) / (np.mean(amp) + eps)
        amp_cv_list.append(amp_cv)

        if len(x) < 3:
            valid_ratio_list.append(0.0)
            no_jump_list.append(0.0)
            roughness_list.append(np.pi)
            activity_list.append(0.0)
            continue

        # 2. 相邻帧相位差
        dphi = np.angle(x[1:] * np.conj(x[:-1]))

        # 3. IQ 幅度有效性
        threshold = max(eps, 0.1 * np.median(amp))
        valid = amp > threshold
        valid_pair = valid[1:] & valid[:-1]

        valid_ratio = np.mean(valid_pair)
        valid_ratio_list.append(valid_ratio)

        if not np.any(valid_pair):
            no_jump_list.append(0.0)
            roughness_list.append(np.pi)
            activity_list.append(0.0)
            continue

        # 4. 相位差跳变比例
        no_jump = np.mean(
            np.abs(dphi[valid_pair]) < 0.8 * np.pi
        )
        no_jump_list.append(no_jump)

        # 5. 相位活动程度
        activity = np.median(np.abs(dphi[valid_pair]))
        activity_list.append(activity)

        # 6. 相位连续性
        # 只有原始时间序列中相邻的两个有效相位差才参与计算
        adjacent_valid = valid_pair[1:] & valid_pair[:-1]

        dphi_change = np.diff(dphi)

        if np.any(adjacent_valid):
            roughness = np.median(
                np.abs(dphi_change[adjacent_valid])
            )
        else:
            roughness = np.pi

        roughness_list.append(roughness)

    amp_cv = np.asarray(amp_cv_list)
    valid_ratio = np.asarray(valid_ratio_list)
    no_jump = np.asarray(no_jump_list)
    roughness = np.asarray(roughness_list)
    activity = np.asarray(activity_list)

    # 7. 将不同量纲的指标映射到 0~1
    def robust_normalize(values):
        low = np.percentile(values, 10)
        high = np.percentile(values, 90)

        if high - low < eps:
            return np.zeros_like(values)

        return np.clip(
            (values - low) / (high - low),
            0.0, 1.0
        )

    amp_score = robust_normalize(amp_cv)
    activity_score = robust_normalize(activity)

    # 8. 相位连续性评分
    roughness_ref = np.median(roughness) + eps
    smooth_score = 1.0 / (
        1.0 + roughness / roughness_ref
    )

    # 9. 相位质量评分
    phase_score = (
        valid_ratio
        * no_jump
        * smooth_score
        * activity_score
    )

    # 10. 幅度与相位综合评分
    total_score = (
        alpha * amp_score
        + beta * phase_score
    )

    # 11. 只有两格时，两边的中值窗口会包含同样的分数，因此直接使用原始分数。
    spatial_score = total_score.copy()
    if len(candidate_bins) >= 3:
        # 候选格按距离递增排列，用当前格及其相邻格的中值做空间平滑。
        for i in range(len(candidate_bins)):
            left = max(0, i - 1)
            right = min(len(candidate_bins), i + 2)
            spatial_score[i] = np.median(total_score[left:right])

    # 先找平滑分最高的格，并列时比较原始分。两项都相同则保留第一个候选格。
    tied_indices = np.flatnonzero(spatial_score == spatial_score.max())
    best_index = int(tied_indices[np.argmax(total_score[tied_indices])])
    best_bin = int(candidate_bins[best_index])

    metrics = {
        "candidate_bins": np.asarray(candidate_bins),
        "amp_cv": amp_cv,
        "amp_score": amp_score,
        "valid_ratio": valid_ratio,
        "no_jump": no_jump,
        "roughness": roughness,
        "activity": activity,
        "activity_score": activity_score,
        "smooth_score": smooth_score,
        "phase_score": phase_score,
        "total_score": total_score,
        "spatial_score": spatial_score,
    }

    return best_bin, metrics


def make_eemd_plots(phi: np.ndarray, t: np.ndarray, time_label: str,
                    outdir: Path, note: str) -> bool:
    """对平滑差分相位做 EEMD，分类并绘制 IMF、重构波形和频谱。"""
    if time_label == "frame index":
        warnings.warn("EEMD frequency classification needs real timestamps or --frame-rate; skipping EEMD plots")
        return False
    if len(phi) < 8 or len(t) != len(phi):
        warnings.warn("Not enough time-aligned samples for EEMD; skipping EEMD plots")
        return False

    try:
        from PyEMD import EEMD
    except ImportError as exc:
        raise RuntimeError(
            "EEMD requires the 'EMD-signal' package in the selected Python environment. "
            "Install it with: python -m pip install EMD-signal"
        ) from exc

    dt_values = np.diff(t)
    if np.any(dt_values <= 0):
        warnings.warn("Timestamps are not strictly increasing; skipping EEMD plots")
        return False
    dt = float(np.median(dt_values))
    fs = 1.0 / dt
    nyquist = fs / 2.0
    jitter = float(np.max(np.abs(dt_values - dt)) / dt)
    if jitter > 0.01:
        warnings.warn(f"EEMD input timing jitter is {jitter:.1%}; FFT uses median dt={dt:.6g} s")
    if max(BREATH_BAND_HZ[1], HEART_BAND_HZ[1]) >= nyquist:
        raise ValueError(
            f"Configured EEMD bands exceed Nyquist ({nyquist:.3f} Hz); "
            "adjust BREATH_BAND_HZ/HEART_BAND_HZ or use a higher frame rate"
        )

    signal = np.asarray(phi, dtype=np.float64)
    if not np.all(np.isfinite(signal)) or float(np.std(signal)) <= np.finfo(float).eps:
        warnings.warn("EEMD input is constant or non-finite; skipping EEMD plots")
        return False
    signal_span = float(np.ptp(signal))
    noise_amplitude = EEMD_NOISE_RATIO * float(np.std(signal))
    # PyEMD noise_width 是相对于输入峰峰值的比例；换算后与 MATLAB
    # noise_amp = ratio * std(signal) 的加噪标准差定义对应。
    noise_width = noise_amplitude / signal_span if signal_span > 0 else 0.0
    eemd = EEMD(trials=EEMD_TRIALS, noise_width=noise_width, parallel=False)
    eemd.noise_seed(EEMD_RANDOM_SEED)
    imfs = np.asarray(eemd.eemd(signal, T=np.asarray(t, dtype=np.float64), max_imf=EEMD_MAX_IMF))
    if imfs.ndim == 1:
        imfs = imfs[np.newaxis, :]
    # PyEMD 返回 [IMF, sample]；兼容可能的 [sample, IMF] 布局。
    if imfs.shape[-1] != len(signal) and imfs.shape[0] == len(signal):
        imfs = imfs.T
    if imfs.ndim != 2 or imfs.shape[1] != len(signal):
        raise ValueError(f"Unexpected EEMD result shape {imfs.shape}; expected [IMF, {len(signal)}]")
    if imfs.shape[0] == 0:
        warnings.warn("EEMD returned no IMFs; skipping EEMD plots")
        return False

    # 以实际设备时间间隔计算 FFT 频率。采样间隔近似均匀时，使用中位间隔
    # 作为采样周期；真实时间数组同时传给 EEMD。
    freq = np.fft.rfftfreq(len(signal), d=dt)
    imf_spectra = np.abs(np.fft.rfft(imfs, axis=1))
    peak_hz = np.zeros(imfs.shape[0], dtype=np.float64)
    for k, spectrum in enumerate(imf_spectra):
        if len(freq) > 1:
            peak_index = 1 + int(np.argmax(spectrum[1:]))  # 排除 DC 分量
            peak_hz[k] = freq[peak_index]

    breath_ids = np.flatnonzero(
        (peak_hz >= BREATH_BAND_HZ[0]) & (peak_hz <= BREATH_BAND_HZ[1])
    )
    heart_ids = np.flatnonzero(
        (peak_hz >= HEART_BAND_HZ[0]) & (peak_hz <= HEART_BAND_HZ[1])
    )
    breath_wave = np.sum(imfs[breath_ids], axis=0) if breath_ids.size else np.zeros(len(signal))
    heart_wave = np.sum(imfs[heart_ids], axis=0) if heart_ids.size else np.zeros(len(signal))

    # 06：输入 phi 和逐个 IMF 分量，检查 EEMD 按尺度分解出的波形。
    fig, axes = plt.subplots(imfs.shape[0] + 1, 1,
                             figsize=(12, max(7, 1.6 * (imfs.shape[0] + 1))),
                             sharex=True, squeeze=False)
    axes = axes[:, 0]
    axes[0].plot(t, signal, color="black", lw=0.8)
    axes[0].set_ylabel("rad/frame")
    axes[0].set_title("Input: smoothed phase difference")
    axes[0].grid(True, alpha=.3)
    for k, imf in enumerate(imfs):
        axes[k + 1].plot(t, imf, lw=0.8)
        axes[k + 1].set_ylabel(f"IMF {k + 1}")
        axes[k + 1].set_title(f"IMF {k + 1}: peak {peak_hz[k]:.3f} Hz")
        axes[k + 1].grid(True, alpha=.3)
    axes[-1].set_xlabel(time_label)
    fig.suptitle(f"EEMD components — {note}")
    fig.tight_layout()
    fig.savefig(outdir / "06_eemd_imfs.png", dpi=150)
    plt.close(fig)

    # 07：按 IMF 主峰频率落入预设频带后相加重构。频带分类是启发式规则，
    # 不代表 IMF 已被生理学验证为呼吸或心跳。
    fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
    axes[0].plot(t, signal, color="black", lw=0.8)
    axes[0].set_title("Input: smoothed phase difference")
    axes[0].set_ylabel("rad/frame")
    axes[1].plot(t, breath_wave, color="tab:green", lw=0.9)
    axes[1].set_title(f"Breath-band reconstruction: {BREATH_BAND_HZ[0]:g}–{BREATH_BAND_HZ[1]:g} Hz; IMF {[int(k + 1) for k in breath_ids]}")
    axes[1].set_ylabel("rad/frame")
    axes[2].plot(t, heart_wave, color="tab:red", lw=0.9)
    axes[2].set_title(f"Heart-band reconstruction: {HEART_BAND_HZ[0]:g}–{HEART_BAND_HZ[1]:g} Hz; IMF {[int(k + 1) for k in heart_ids]}")
    axes[2].set_ylabel("rad/frame")
    axes[2].set_xlabel(time_label)
    for axis in axes:
        axis.grid(True, alpha=.3)
    fig.suptitle(f"EEMD reconstructions — {note}")
    fig.tight_layout()
    fig.savefig(outdir / "07_eemd_reconstruction.png", dpi=150)
    plt.close(fig)

    # 08：上图比较各 IMF 的单边幅度谱并标出主峰；下图比较两类重构信号。
    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    for k, spectrum in enumerate(imf_spectra):
        axes[0].plot(freq, spectrum, lw=0.8, label=f"IMF {k + 1} ({peak_hz[k]:.2f} Hz)")
    axes[0].axvspan(*BREATH_BAND_HZ, color="tab:green", alpha=.12, label="breath band")
    axes[0].axvspan(*HEART_BAND_HZ, color="tab:red", alpha=.10, label="heart band")
    axes[0].set_title("IMF one-sided spectra")
    axes[0].set_ylabel("Amplitude (a.u.)")
    axes[0].legend(fontsize="small", ncol=2)
    axes[0].grid(True, alpha=.3)
    for wave, label, color in ((breath_wave, "Breath reconstruction", "tab:green"),
                               (heart_wave, "Heart reconstruction", "tab:red")):
        spectrum = np.abs(np.fft.rfft(wave * np.hanning(len(wave))))
        axes[1].plot(freq, spectrum, color=color, label=label)
    axes[1].axvspan(*BREATH_BAND_HZ, color="tab:green", alpha=.12)
    axes[1].axvspan(*HEART_BAND_HZ, color="tab:red", alpha=.10)
    axes[1].set_title("Reconstructed signal spectra")
    axes[1].set_xlabel("Frequency (Hz)")
    axes[1].set_ylabel("Amplitude (a.u.)")
    axes[1].legend()
    axes[1].grid(True, alpha=.3)
    fig.suptitle(f"EEMD spectra — Fs={fs:.3f} Hz; {note}")
    fig.tight_layout()
    fig.savefig(outdir / "08_eemd_spectra.png", dpi=150)
    plt.close(fig)

    print(f"EEMD: Fs={fs:.3f} Hz, trials={EEMD_TRIALS}, noise ratio={EEMD_NOISE_RATIO:g}, IMFs={imfs.shape[0]}")
    print(f"Breath-band IMFs (1-based): {[int(k + 1) for k in breath_ids]}; band={BREATH_BAND_HZ} Hz")
    print(f"Heart-band IMFs (1-based): {[int(k + 1) for k in heart_ids]}; band={HEART_BAND_HZ} Hz")
    return True


def analyze_rx(iq, t, ranges, outdir, chirp, slot, range_bin):
    """按参考脚本的选 bin、相位处理、频谱和 EEMD 流程分析一路 RX。"""
    nframes, nbins = iq.shape
    bin_m = ranges[1] - ranges[0] if nbins > 1 else None
    time_label = "time (s)"
    range_label = "Range (m)"
    if range_bin is None:
        if bin_m is None or bin_m <= 0:
            raise ValueError("Automatic range-bin selection requires positive bin_m metadata; use --bin to select manually")
        if RANGE_MIN_M >= RANGE_MAX_M:
            raise ValueError("RANGE_MIN_M must be less than RANGE_MAX_M")
        # 第一步：距离范围筛选
        candidate_bins = np.flatnonzero(
            (ranges > RANGE_MIN_M) & (ranges < RANGE_MAX_M)
        )
        if candidate_bins.size == 0:
            raise ValueError(
                f"No range bins between {RANGE_MIN_M:g} m and {RANGE_MAX_M:g} m; "
                "adjust RANGE_MIN_M/RANGE_MAX_M or set --bin"
            )
        # 用幅度和相位指标评价候选距离格。
        range_bin, bin_metrics = evaluate_range_bins(
            iq,
            candidate_bins,
            alpha=0.4,
            beta=0.6
        )
        selection_text = (
            f"auto quality score in "
            f"({RANGE_MIN_M:g}, {RANGE_MAX_M:g}) m"
        )
        # 输出候选 Bin 评价结果
        print("\nRange Bin quality evaluation:")

        for i, r in enumerate(bin_metrics["candidate_bins"]):
            print(
                f"Bin {r:3d} | "
                f"amp_cv={bin_metrics['amp_cv'][i]:.4f} | "
                f"phase_quality={bin_metrics['phase_score'][i]:.4f} | "
                f"score={bin_metrics['total_score'][i]:.4f} | "
                f"spatial_score={bin_metrics['spatial_score'][i]:.4f}"
            )

        print(f"Selected Range Bin: {range_bin}")

    else:
        selection_text = "manual --bin"

    if not 0 <= range_bin < nbins:
        raise ValueError(
            f"--bin must be in [0, {nbins - 1}]"
        )
        
    iq_bin = iq[:, range_bin]
    i, q = iq_bin.real, iq_bin.imag
    mag = np.abs(iq)
    mean_iq = iq_bin - np.mean(iq_bin)
    # 与 MATLAB 流程一致：angle -> unwrap -> 相邻帧差分 -> 5 点移动平均。
    # 差分结果单位是 rad/frame；不是 rad/s，也不是带通后的呼吸曲线。
    # 相位解缠，得到连续相位
    # 相位差分：抑制慢漂移，增强心跳；保留呼吸的变化
    # 滑动平均（窗口 5）去除脉冲噪声
    phase = np.angle(iq_bin)
    unwrapped = np.unwrap(phase)
    phase_diff = np.zeros(nframes, dtype=np.float64)
    if nframes > 1:
        phase_diff[1:] = np.diff(unwrapped)
    phi = moving_average_shrink(phase_diff, PHASE_DIFF_MOVMEAN_WINDOW)

    outdir.mkdir(parents=True, exist_ok=True)
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    note = f"chirp={chirp}, slot={slot}, bin={range_bin}"

    # 01 诊断总览。颜色只编码采样时间，折线按实际采样顺序连接相邻 IQ 点。
    fig, ((iq_time, trajectory), (amplitude, wrapped)) = plt.subplots(
        2, 2, figsize=(11.6, 7.8), layout="constrained", facecolor="#f4f7fb"
    )
    title = f"Raw IQ  /  RX{slot}  /  chirp {chirp}  /  bin {range_bin} ({ranges[range_bin]:.2f} m)"
    fig.suptitle(f"{title}\n{nframes} frames  ·  {t[-1] - t[0]:.2f} s first to last",
                 fontsize=14, fontweight="bold", color="#172b46")
    for axis in (iq_time, trajectory, amplitude, wrapped):
        axis.set_axisbelow(True)
        axis.grid(color="#e2e8f0", linewidth=0.7)
        axis.spines[["top", "right"]].set_visible(False)
        axis.spines[["left", "bottom"]].set_color("#a9b9ca")
        axis.tick_params(colors="#425670")
        axis.title.set_color("#172b46")

    iq_time.plot(t, i, color="#1d65a6", linewidth=1.15, label="I")
    iq_time.plot(t, q, color="#bb5139", linewidth=1.15, label="Q")
    iq_time.set(title="I and Q over time", xlabel=time_label, ylabel="FFT counts")
    iq_time.legend(ncol=2, frameon=False, loc="upper right")

    trajectory.axhline(0, color="#a9b9ca", linewidth=0.8)
    trajectory.axvline(0, color="#a9b9ca", linewidth=0.8)
    trajectory.plot(i, q, color="#64748b", linewidth=0.65, alpha=0.38)
    samples = trajectory.scatter(i, q, c=t, cmap="viridis", s=14, alpha=0.87,
                                 linewidths=0, zorder=3)
    trajectory.scatter(i[0], q[0], marker="o", s=60, facecolors="white",
                       edgecolors="#172b46", linewidths=1.2, zorder=4, label="Start")
    trajectory.scatter(i[-1], q[-1], marker="s", s=60, facecolors="white",
                       edgecolors="#172b46", linewidths=1.2, zorder=4, label="End")
    trajectory.legend(ncol=2, frameon=False, loc="lower right", fontsize=8)
    trajectory.set(title="IQ trajectory in time order", xlabel="I (counts)", ylabel="Q (counts)")
    trajectory.set_aspect("equal", adjustable="box")
    fig.colorbar(samples, ax=trajectory, fraction=0.05, pad=0.03, label="Time (s)")

    # 第 5 百分位是图上的低幅度提示线，只用于定位需要回看的点。
    magnitude = mag[:, range_bin]
    low_level = np.percentile(magnitude, 5)
    low = magnitude <= low_level
    amplitude.plot(t, magnitude, color="#1d65a6", linewidth=1.2)
    amplitude.axhline(low_level, color="#bb5139", linestyle="--", linewidth=0.9,
                      label=f"5th percentile ({low_level:.0f} counts)")
    amplitude.scatter(t[low], magnitude[low], s=19, facecolors="white",
                      edgecolors="#bb5139", linewidths=0.9, zorder=3)
    amplitude.set(title="Echo magnitude", xlabel=time_label, ylabel="|IQ| (counts)")
    amplitude.set_ylim(bottom=0)
    amplitude.legend(frameon=False, loc="upper right", fontsize=8)

    # 包裹相位在 ±π 处折返。仅断开跨边界的线段，所有原始采样点均保留。
    breaks = np.flatnonzero(np.abs(np.diff(phase)) > np.pi) + 1
    between = (t[breaks - 1] + t[breaks]) / 2
    wrapped.plot(np.insert(t, breaks, between), np.insert(phase, breaks, np.nan),
                 color="#1d65a6", linewidth=1.1, marker=".", markersize=2.6)
    wrapped.scatter(t[low], phase[low], s=19, facecolors="white", edgecolors="#bb5139",
                    linewidths=0.9, zorder=3, label="Low magnitude")
    wrapped.set(title="Wrapped phase (line breaks at ±π)", xlabel=time_label, ylabel="Phase (rad)")
    wrapped.set_yticks([-np.pi, -np.pi / 2, 0, np.pi / 2, np.pi],
                      labels=["−π", "−π/2", "0", "π/2", "π"])
    wrapped.set_ylim(-3.4, 3.4)
    wrapped.legend(frameon=False, loc="lower right", fontsize=8)
    fig.savefig(outdir / "01_iq_analysis.png", dpi=165)
    plt.close(fig)

    # 02 静态 IQ：上图为原始 I/Q，下图分别减去各自均值。
    # 减均值只去掉固定偏置/圆心平移，不等于带通滤波，也不移除相位漂移。
    fig, ax = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    ax[0].plot(t, i, label="I raw"); ax[0].plot(t, q, label="Q raw"); ax[0].set(title="Raw I/Q", ylabel="value"); ax[0].legend(); ax[0].grid(True, alpha=.3)
    ax[1].plot(t, mean_iq.real, label="I minus mean"); ax[1].plot(t, mean_iq.imag, label="Q minus mean"); ax[1].set(title="Mean-removed I/Q", xlabel=time_label, ylabel="value"); ax[1].legend(); ax[1].grid(True, alpha=.3)
    fig.suptitle(f"Static IQ signal — {note}"); fig.tight_layout(); fig.savefig(outdir / "02_static_iq_signal.png", dpi=150); plt.close(fig)

    # 03 距离图：上图为每个 bin 的跨帧平均幅度，中图为首帧幅度，
    # 下图为幅度矩阵 |iq| 的距离-时间热图。用于定位稳定目标 bin、观察能量
    # 是否随时间漂移；此处画的是幅度，不是相位，也没有对数据做距离 FFT。
    fig, ax = plt.subplots(3, 1, figsize=(12, 10))
    ax[0].plot(ranges, np.mean(mag, axis=0)); ax[0].set(title="Mean range spectrum", xlabel=range_label, ylabel="mean |IQ|"); ax[0].grid(True, alpha=.3)
    ax[1].plot(ranges, mag[0]); ax[1].set(title="First-frame range spectrum", xlabel=range_label, ylabel="|IQ|"); ax[1].grid(True, alpha=.3)
    extent = [ranges[0], ranges[-1] if nbins > 1 else ranges[0] + 1, t[-1] if nframes > 1 else 1, t[0]]
    im = ax[2].imshow(mag, aspect="auto", origin="upper", extent=extent, interpolation="nearest")
    ax[2].set(title="Range vs frame magnitude", xlabel=range_label, ylabel=time_label)
    fig.colorbar(im, ax=ax[2], label="|IQ|")
    fig.suptitle(f"Range map — {note}"); fig.tight_layout(); fig.savefig(outdir / "03_range_map.png", dpi=150); plt.close(fig)

    # 04 相位图依次展示包裹相位、解缠相位、相邻帧差分和 5 点移动平均。
    # 差分压低固定偏置及缓慢线性漂移；移动平均平滑局部脉冲，不做带通滤波。
    fig, ax = plt.subplots(4, 1, figsize=(12, 11), sharex=True)
    ax[0].plot(t, phase); ax[0].set(title="angle(IQ)", ylabel="rad"); ax[0].grid(True, alpha=.3)
    ax[1].plot(t, unwrapped); ax[1].set(title="Unwrapped phase", ylabel="rad"); ax[1].grid(True, alpha=.3)
    ax[2].plot(t, phase_diff); ax[2].set(title="Phase difference", ylabel="rad/frame"); ax[2].grid(True, alpha=.3)
    ax[3].plot(t, phi); ax[3].set(title=f"Moving average (window={PHASE_DIFF_MOVMEAN_WINDOW})", xlabel=time_label, ylabel="rad/frame"); ax[3].grid(True, alpha=.3)
    fig.suptitle(f"Phase — {note}"); fig.tight_layout(); fig.savefig(outdir / "04_phase.png", dpi=150); plt.close(fig)

    # 05 对平滑差分相位减去 Hann 加权均值，再加窗做 rFFT。
    # 左图保留全频段，右图放大呼吸频带附近，并用上方横轴换算为次/分钟。
    if nframes >= 4 and time_label != "frame index" and np.all(np.diff(t) > 0):
        dt = float(np.median(np.diff(t)))
        jitter = np.max(np.abs(np.diff(t) - dt)) / dt if dt > 0 else np.inf
        if jitter > 0.05:
            warnings.warn(f"Frame-time jitter is {jitter:.1%}; spectrum uses median interval")
        window = np.hanning(nframes)
        weighted_mean = np.sum(phi * window) / np.sum(window)
        windowed_phi = (phi - weighted_mean) * window
        spectrum = np.abs(np.fft.rfft(windowed_phi))
        freq = np.fft.rfftfreq(nframes, d=dt)

        # 保留原脚本在 0.20–0.40 Hz 内搜索诊断峰的约定。
        test_min_hz = 0.20
        test_max_hz = 0.40
        band = (freq >= test_min_hz) & (freq <= test_max_hz)

        band_indices = np.flatnonzero(band)
        peak_index = None
        if band_indices.size:
            peak_index = band_indices[np.argmax(spectrum[band])]
            peak_hz = freq[peak_index]
            peak_cpm = peak_hz * 60
            print(f"测试频带峰值: {peak_hz:.4f} Hz = {peak_cpm:.1f} 次/分钟")
        else:
            print("测试频带内没有 FFT 频点；记录时长可能不足。")

        fig, (overview, detail) = plt.subplots(1, 2, figsize=(12, 4.5), layout="constrained")
        overview.plot(freq, spectrum, color="#24618f", linewidth=1)
        overview.set(title="Full spectrum", xlabel="Frequency (Hz)", ylabel="Amplitude (a.u.)",
                     xlim=(0, freq[-1]), ylim=(0, None))

        # 直接标出原始 FFT 频点，放大视图不做频点插值。
        zoom_limit = min(0.6, freq[-1])
        visible = freq <= zoom_limit
        detail.axvspan(test_min_hz, test_max_hz, color="#dcebf4", label="Peak search band")
        detail.plot(freq[visible], spectrum[visible], ".-", color="#24618f",
                    linewidth=1.2, markersize=4)
        detail.set(title="Low-frequency detail", xlabel="Frequency (Hz)", ylabel="Amplitude (a.u.)",
                   xlim=(0, zoom_limit), ylim=(0, None))
        top = detail.secondary_xaxis("top", functions=(lambda hz: hz * 60, lambda cpm: cpm / 60))
        top.set_xlabel("Cycles/min")
        if peak_index is not None:
            detail.axvline(peak_hz, color="#be593b", linestyle="--", linewidth=1)
            detail.scatter(peak_hz, spectrum[peak_index], color="#be593b", s=38, zorder=3,
                           label=f"Peak {peak_hz:.4f} Hz ({peak_cpm:.1f} cycles/min)")
        detail.legend(loc="upper right", frameon=True, fontsize=8)
        for axis in (overview, detail):
            axis.set_axisbelow(True)
            axis.grid(alpha=0.24)
        fig.suptitle(f"Hann phase-difference spectrum — {note}  ·  Δf = {1/(nframes*dt):.5f} Hz")
        fig.savefig(outdir / "05_static_phase_spectrum.png", dpi=165)
        plt.close(fig)
    else:
        warnings.warn("Need at least 4 frames with device times (or --frame-rate); skipping 05_static_phase_spectrum.png")

    selected_range = f"{ranges[range_bin]:.3f} m" if bin_m and bin_m > 0 else "unknown (bin_m unavailable)"
    make_eemd_plots(phi, t, time_label, outdir, note)
    print(f"Frames: {nframes}; IQ bins/frame: {nbins}; selected bin: {range_bin} ({selected_range})")
    print(f"Selection: {selection_text}")
    print(f"Selected metadata: chirp={chirp}, slot={slot}; time source: {time_label}")
    print(f"Saved plots to: {outdir.resolve()}")
    return int(range_bin)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("dat", nargs="?", type=Path, help="Input recording (default: INPUT_FILE)")
    ap.add_argument("--config",type=Path,help="Defaults to FILE_Radar_Config.ini beside recording")
    ap.add_argument("--output",type=Path,help="Output directory")
    ap.add_argument("--chirp",type=int,default=0)
    ap.add_argument("--bin",type=int,help="Distance bin to inspect (default: auto)")
    ap.add_argument("--adc-mhz",type=float,default=2.5,help="Pre-decimation ADC rate from ONELAB waveform panel")
    ap.add_argument("--decode-only", action="store_true", help="Export IQ without generating plots")
    args=ap.parse_args()
    input_file = args.dat if args.dat is not None else INPUT_FILE
    default_output = SCRIPT_DIR / (input_file.stem + "_analysis") if args.dat is not None else OUTPUT_DIR
    out = args.output if args.output is not None else default_output
    # 优先按采集时自动保存的配置解释 .dat，必要时可显式传入其他 INI。
    cfg=args.config or input_file.with_name("FILE_Radar_Config.ini")
    bins,chirps,dt,slope,dec,nfft=settings(cfg)
    if not 0 <= args.chirp < chirps or min(args.adc_mhz, dt, slope, dec, nfft) <= 0:
        ap.error("Check bin, chirp and acquisition parameters")
    if args.bin is not None and not 0 <= args.bin < bins:
        ap.error(f"--bin must be in [0, {bins - 1}]")
    iq,ids,kinds,packets,dupes=decode(input_file.read_bytes(),bins,chirps)
    # 录制数据用雷达帧号组帧。时间轴按帧周期推算，单位为秒。
    time=np.arange(len(iq))*dt
    # 距离间隔 = c × FFT 输入采样率 ÷ (2 × 扫频斜率 × FFT 点数)。
    # 输入的 ADC 采样率为抽取前数值，除以 RAW 抽取倍率才是 FFT 输入速率。
    ranges=np.arange(bins)*299792458*args.adc_mhz*1e6/(2*slope*dec*nfft)
    present=np.isfinite(iq[:,:,:,0])
    out.mkdir(parents=True,exist_ok=True)
    # NPZ 保存全部复数数据和缺失掩码，供后续算法按帧、通道、chirp 和 bin 读取。
    np.savez_compressed(out/"range_iq.npz",iq=iq,axes=["frame","rx","chirp","bin"],present=present,
                        frame_id_mod16=ids,time_nominal_s=time,range_m=ranges,frame_period_s=dt)
    run = longest_paired_run(present, args.chirp)
    # JSONL 兼容参考脚本的 real[]、imag[]、slot 和 chirp 字段。
    # 只导出最长连续双路区间，方便另行复查或交给其他算法。
    with (out/"decoded_chirp.jsonl").open("w",encoding="utf-8") as handle:
        for frame in run:
            for rx in (0,1):
                row=iq[frame,rx,args.chirp]
                record=dict(mode="IQ", sequence=int(frame), slot=str(rx), chirp=str(args.chirp),
                            count=bins, bin_m=float(299792458*args.adc_mhz*1e6/(2*slope*dec*nfft)),
                            real=row.real.astype(int).tolist(), imag=row.imag.astype(int).tolist())
                handle.write(json.dumps(record)+"\n")
    # 汇总文件来源、包校验、帧完整率、作图区间和诊断频点，便于复核每次录制。
    report=dict(source=str(input_file.resolve()),config=str(cfg.resolve()),outer_type_counts=kinds,
                checksum_valid_fft_packets=packets,duplicate_packets=dupes,shape=list(iq.shape),
                complete_frames=int(present.all(axis=(1,2)).sum()),missing_rx_chirp=int((~present).sum()),
                first_last_id_mod16=[int(ids[0]),int(ids[-1])],selected_chirp=args.chirp,
                bin_spacing_m=float(ranges[1]-ranges[0]) if bins>1 else None,
                nominal_frame_rate_hz=1/dt,contiguous_plot_frame_indices=[int(run[0]),int(run[-1])],
                spectrum_samples=len(run),fft_spacing_hz=1/(len(run)*dt))
    if not args.decode_only:
        # 沿用原脚本从零开始的 1/Fs 时间轴，以及将解码后的 I/Q 转为 complex128 的精度。
        # 直接切片读内存数组，JSONL 只作为输出文件。
        t = np.arange(run.size, dtype=float) / (1.0 / dt)
        report["selected_bins"] = {}
        for rx in (0, 1):
            slot = f"RX{rx}"
            samples = iq[run, rx, args.chirp, :].astype(np.complex128)
            report["selected_bins"][slot] = analyze_rx(
                samples, t, ranges, out / slot, args.chirp, rx, args.bin
            )
    (out/"quality.json").write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf-8")
    print(json.dumps(report,ensure_ascii=False))


if __name__=="__main__":
    main()
