"""对比各距离的 EVB1122 定点 1D FFT 回波与同组空场。"""
from collections import defaultdict
import configparser
import csv
from dataclasses import dataclass
import hashlib
from pathlib import Path
import re

import numpy as np

from analyze_onelab_1dfft import decode, plt, settings


# 每次测试改这两项，路径以本脚本所在目录为基准。
SCRIPT_DIR = Path(__file__).resolve().parent
INPUT_DIR = SCRIPT_DIR / "RadarData" / "Radarshuju"
OUTPUT_DIR = SCRIPT_DIR / "Radarshuju_attenuation"
CHIRP = 0
ADC_MHZ = 2.5       # ONELAB 显示的抽取前采样率
REFERENCE_M = 1.0
BACKGROUND_BLOCKS = 8
MIN_MARGIN_DB = 3.0  # 相对于空场波动上界的经验判据


@dataclass
class Capture:
    path: Path
    digest: str
    samples: np.ndarray
    frame_period: float


def load_capture(folder):
    """每个测点读取一份 .dat 和同目录的配置快照。"""
    files = sorted(folder.glob("*.dat"))
    if len(files) != 1:
        raise ValueError(f"{folder} 应有一份 .dat，实际有 {len(files)} 份")
    path = files[0]
    snapshot = folder / "FILE_Radar_Config.ini"
    bins, chirps, frame_period, slope, decimation, nfft = settings(snapshot)
    if not 0 <= CHIRP < chirps:
        raise ValueError(f"{folder} 没有 chirp {CHIRP}")
    spacing = 299792458 * ADC_MHZ * 1e6 / (2 * slope * decimation * nfft)

    # 比较雷达采集参数和寄存器，允许保存路径、文件命名和显示设置不同。
    config = configparser.ConfigParser(allow_no_value=True, interpolation=None, strict=False)
    config.read_string(snapshot.read_text(encoding="utf-8-sig", errors="replace"))
    sections = {
        name: dict(config[name])
        for name in config.sections()
        if name in {"CHIPCONFIGINFO", "MULTI_WAVE_INFO", "CALIBRATIONINFO"}
        or name.startswith("WAVE_INFO_") or "REGISTER" in name
    }
    data = path.read_bytes()
    iq, *_ = decode(data, bins, chirps)
    # 每帧用同一个 chirp，且要求两路同时有效。功率计算前升级复数精度。
    samples = iq[:, :, CHIRP, :]
    samples = samples[np.isfinite(samples).all(axis=(1, 2))].astype(np.complex128)
    if len(samples) < BACKGROUND_BLOCKS:
        raise ValueError(f"{folder} 的双路有效帧不足 {BACKGROUND_BLOCKS} 帧")
    return Capture(path, hashlib.sha256(data).hexdigest(), samples, frame_period), spacing, sections


def db(power):
    """将 FFT 计数平方换成相对 1 count² 的电平。"""
    return 10 * np.log10(power) if power > 0 else float("nan")


def target_window(distance, spacing, bins):
    """用标注距离确定固定窗，排除 bin 0，边界处平移以保持三格宽。"""
    center = int(np.floor(distance / spacing + 0.5))
    if bins < 4 or not 1 <= center < bins:
        raise ValueError(f"{distance:g} m 对应 bin {center}，超出可分析范围 1–{bins - 1}")
    start = max(1, min(center - 1, bins - 3))
    return center, slice(start, start + 3)


def measure(groups, spacing):
    """先在复数域扣同组空场，再以独立空场之间的变化估计背景上界。"""
    backgrounds = {empty.digest: empty for empty, _ in groups.values()}
    if len(backgrounds) < 2:
        raise ValueError("估计背景波动至少需要两份不同的空场录制")
    background_blocks = {
        key: np.stack([block.mean(axis=0) for block in np.array_split(capture.samples, BACKGROUND_BLOCKS)])
        for key, capture in backgrounds.items()
    }
    rows = []
    seen = {}
    for group, (empty, targets) in groups.items():
        empty_mean = empty.samples.mean(axis=0)
        others = np.concatenate([
            blocks for key, blocks in background_blocks.items() if key != empty.digest
        ])
        for distance, target in sorted(targets.items()):
            center, roi = target_window(distance, spacing, empty_mean.shape[-1])
            target_iq = target.samples[:, :, roi]
            empty_iq = empty.samples[:, :, roi]
            # 固定目标的静态复矢量估计。窗口内逐 bin 求平方和，避免相邻格互相抵消。
            residual = target_iq.mean(axis=0) - empty_mean[:, roi]
            by_bin = np.abs(residual) ** 2
            power = by_bin.sum(axis=1)
            # 用其他独立空场的分块复均值模拟背景变化。95% 分位数是经验上界。
            background_power = (np.abs(others[:, :, roi] - empty_mean[:, roi]) ** 2).sum(axis=2)
            floor = np.quantile(background_power, 0.95, axis=0)
            # 原始窗功率供核对近端泄漏和固定反射，每帧求和后取中位数。
            target_raw = np.median((np.abs(target_iq) ** 2).sum(axis=2), axis=0)
            empty_raw = np.median((np.abs(empty_iq) ** 2).sum(axis=2), axis=0)
            duplicate = seen.get(target.digest, "")
            seen.setdefault(target.digest, target.path.parent.name)
            for rx in (0, 1):
                margin = db(power[rx]) - db(floor[rx])
                rows.append(dict(
                    group=group, distance_m=distance, rx=rx,
                    target=target.path.parent.name, empty=empty.path.parent.name, duplicate_of=duplicate,
                    target_frames=len(target.samples), empty_frames=len(empty.samples),
                    target_window_s=len(target.samples) * target.frame_period,
                    expected_bin=center, bin_start=roi.start, bin_end=roi.stop - 1,
                    residual_peak_bin=roi.start + int(np.argmax(by_bin[rx])),
                    target_raw_db=db(target_raw[rx]), empty_raw_db=db(empty_raw[rx]),
                    echo_db=db(power[rx]), background_db=db(floor[rx]), margin_db=margin,
                    resolved=bool(margin >= MIN_MARGIN_DB), relative_db=float("nan"),
                ))
    return rows


def summarize(rows):
    """只有测点和同组 1 m 基准都可分辨时，才计算相对衰减。"""
    references = {
        (row["group"], row["rx"]): row["echo_db"]
        for row in rows
        if row["distance_m"] == REFERENCE_M and row["resolved"] and not row["duplicate_of"]
    }
    points = defaultdict(list)
    for row in rows:
        reference = references.get((row["group"], row["rx"]))
        if row["resolved"] and reference is not None and not row["duplicate_of"]:
            row["relative_db"] = row["echo_db"] - reference
        if not row["duplicate_of"]:
            points[row["rx"], row["distance_m"]].append(row)

    summary = []
    for (rx, distance), samples in sorted(points.items()):
        resolved = [row for row in samples if row["resolved"]]
        relative = [row["relative_db"] for row in resolved if np.isfinite(row["relative_db"])]
        summary.append(dict(
            rx=rx, distance_m=distance, independent_recordings=len(samples), resolved=len(resolved),
            relative_count=len(relative), relative_median_db=float(np.median(relative)) if relative else float("nan"),
            relative_min_db=min(relative, default=float("nan")),
            relative_max_db=max(relative, default=float("nan")),
        ))
    return summary


def write_csv(path, rows):
    # UTF-8 BOM 便于 Excel 打开。缺少有效参考的相对电平记为空白。
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({
                key: (f"{value:.3f}" if np.isfinite(value) else "") if isinstance(value, float) else value
                for key, value in row.items()
            })


def plot(rows, summary, path):
    """测点对空场余量与有效相对电平并排看。"""
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 7.2), sharey="col", layout="constrained")
    groups = sorted({row["group"] for row in rows})
    distances = sorted({row["distance_m"] for row in rows})
    colors = plt.get_cmap("tab10")
    for rx, (margin_axis, relative_axis) in enumerate(axes):
        for index, group in enumerate(groups):
            samples = sorted((r for r in rows if r["rx"] == rx and r["group"] == group),
                             key=lambda r: r["distance_m"])
            positions = [r["distance_m"] for r in samples]
            color = colors(index % 10)
            margin_axis.plot(positions, [r["margin_db"] if not r["duplicate_of"] else np.nan for r in samples],
                             color=color, linewidth=1, label=f"Group {group}")
            for row in samples:
                if not row["duplicate_of"]:
                    margin_axis.scatter(row["distance_m"], row["margin_db"], s=36, edgecolors=color,
                                        facecolors=color if row["resolved"] else "white", zorder=3)
            relative_axis.plot(positions, [r["relative_db"] for r in samples], "o-", color=color,
                               markersize=4, linewidth=1, label=f"Group {group}")
        margin_axis.axhline(MIN_MARGIN_DB, color="#606b7b", linestyle="--", linewidth=1)
        margin_axis.set(title=f"RX{rx} · Signal above empty-scene variation",
                        ylabel="Margin (dB)")
        theory = -40 * np.log10(np.asarray(distances) / REFERENCE_M)
        relative_axis.plot(distances, theory, "--", color="#606b7b", linewidth=1, label="R⁻⁴ reference")
        medians = [r for r in summary if r["rx"] == rx and r["relative_count"]]
        if medians:
            relative_axis.scatter([r["distance_m"] for r in medians], [r["relative_median_db"] for r in medians],
                                  s=38, marker="D", color="#172b46", zorder=4, label="Median")
        relative_axis.set(title=f"RX{rx} · Relative echo level", ylabel=f"dB relative to {REFERENCE_M:g} m")
        for axis in (margin_axis, relative_axis):
            axis.set(xlabel="Distance (m)", xticks=distances)
            axis.grid(alpha=0.22)
            axis.set_axisbelow(True)
    handles, labels = axes[0, 0].get_legend_handles_labels()
    right_handles, right_labels = axes[0, 1].get_legend_handles_labels()
    extras = [(handle, label) for handle, label in zip(right_handles, right_labels) if label not in labels]
    fig.legend(handles + [item[0] for item in extras], labels + [item[1] for item in extras],
               loc="outside lower center", ncol=min(6, len(handles) + len(extras)), frameon=False)
    fig.suptitle("EVB1122 distance attenuation\nOpen markers are below the background margin criterion",
                 fontsize=14, fontweight="bold")
    fig.savefig(path, dpi=165)
    plt.close(fig)


def main():
    reference_config = None
    groups = {}
    for folder in sorted(INPUT_DIR.iterdir()):
        if not folder.is_dir():
            continue
        empty = None
        targets = {}
        for capture in sorted(folder.iterdir()):
            if not capture.is_dir():
                continue
            match = re.fullmatch(r"(\d+(?:\.\d+)?)m(?:_.*)?", capture.name, re.IGNORECASE)
            is_empty = re.fullmatch(r"empty(?:_.*)?", capture.name, re.IGNORECASE)
            if not match and not is_empty:
                continue
            recording, spacing, config = load_capture(capture)
            if reference_config is None:
                reference_config = config
            if config != reference_config:
                raise ValueError(f"{capture} 的采集配置不同，请用相同雷达设置的文件比较")
            if is_empty:
                if empty is not None:
                    raise ValueError(f"{folder} 有多份可匹配空场")
                empty = recording
            else:
                distance = float(match[1])
                if distance <= 0 or distance in targets:
                    raise ValueError(f"{capture} 的距离必须为正且组内唯一")
                targets[distance] = recording
        if targets:
            if empty is None:
                raise ValueError(f"{folder} 缺少同组空场")
            groups[folder.name] = empty, targets
    if not groups:
        raise ValueError(f"{INPUT_DIR} 找不到按组保存的距离录制")

    rows = measure(groups, spacing)
    summary = summarize(rows)
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    write_csv(OUTPUT_DIR / "distance_points.csv", rows)
    write_csv(OUTPUT_DIR / "distance_summary.csv", summary)
    plot(rows, summary, OUTPUT_DIR / "distance_attenuation.png")
    print(f"已处理 {len(groups)} 组，距离格间隔 {spacing:.3f} m")
    print(f"独立空场 {len({empty.digest for empty, _ in groups.values()})} 份")
    print(f"结果目录 {OUTPUT_DIR}")


if __name__ == "__main__":
    main()
