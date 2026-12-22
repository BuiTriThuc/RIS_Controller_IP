import os
import numpy as np
import matplotlib.pyplot as plt

# Cấu hình font Times New Roman chuẩn báo cáo học thuật
plt.rcParams["font.family"] = "Times New Roman"
plt.rcParams["font.size"] = 10


def quantize_phase_matrix(phi_rad: np.ndarray, phase_bits: int) -> np.ndarray:
    """Lượng tử hóa ma trận pha liên tục [0, 2*pi) sang mã số 1-bit hoặc 2-bit."""
    num_states = 1 << phase_bits
    step = 2.0 * np.pi / num_states
    shifted = (phi_rad + step / 2.0) % (2.0 * np.pi)
    return (np.floor(shifted / step).astype(np.int32)) % num_states


def beam_steering_matrix(
    rows: int,
    cols: int,
    phase_bits: int,
    theta_t_deg: float,
    phi_t_deg: float,
    theta_i_deg: float = 0.0,
    phi_i_deg: float = 0.0,
) -> np.ndarray:
    """
    Tính ma trận mã pha cho mảng RIS phẳng (UPA, khoảng cách phần tử d = lambda/2)
    lái búp sóng phản xạ về hướng (theta_t, phi_t) với sóng tới từ hướng (theta_i, phi_i).
    """
    r_idx = np.arange(rows).reshape(-1, 1)
    c_idx = np.arange(cols).reshape(1, -1)

    th_t, ph_t = np.deg2rad(theta_t_deg), np.deg2rad(phi_t_deg)
    th_i, ph_i = np.deg2rad(theta_i_deg), np.deg2rad(phi_i_deg)

    u_x = np.sin(th_t) * np.cos(ph_t) + np.sin(th_i) * np.cos(ph_i)
    u_y = np.sin(th_t) * np.sin(ph_t) + np.sin(th_i) * np.sin(ph_i)

    # Độ dịch pha lý tưởng cần bù tại phần tử (r, c)
    phi_ideal = -np.pi * (r_idx * u_x + c_idx * u_y)
    return quantize_phase_matrix(phi_ideal, phase_bits)


def build_codebook_matrices(
    rows: int, cols: int, phase_bits: int, num_lanes: int, depth: int = 64
) -> list[np.ndarray]:
    """Tạo danh sách 64 ma trận pha gồm mẫu kiểm thử biên, lái búp sóng và đo Delta Update."""
    assert depth == 64, "Bộ mẫu chuẩn thiết kế cho CODEBOOK_DEPTH = 64."
    max_code = (1 << phase_bits) - 1
    rng = np.random.default_rng(2026)

    matrices = []

    # 1. Mẫu 0..3: Các mẫu kiểm tra phần cứng biên (All-0, All-1, Checkerboard)
    matrices.append(np.zeros((rows, cols), dtype=np.int32))
    matrices.append(np.full((rows, cols), max_code, dtype=np.int32))

    rr, cc = np.indices((rows, cols))
    checker = ((rr + cc) % 2) * max_code
    matrices.append(checker.astype(np.int32))
    matrices.append((max_code - checker).astype(np.int32))

    # 2. Mẫu 4..51: 48 mẫu lái búp sóng vật lý (12 góc ngẩng x 4 góc phương vị)
    theta_list = np.linspace(-55.0, 55.0, 12)
    phi_list = [0.0, 45.0, 90.0, 135.0]
    for ph in phi_list:
        for th in theta_list:
            matrices.append(beam_steering_matrix(rows, cols, phase_bits, th, ph))

    # 3. Mẫu 52..59: Nhóm mẫu kiểm soát chính xác tỷ lệ kênh thay đổi (Delta Update Benchmark)
    ref_mat = beam_steering_matrix(rows, cols, phase_bits, theta_t_deg=15.0, phi_t_deg=0.0)
    matrices.append(ref_mat.copy())  # Mẫu 52: Mốc tham chiếu

    dirty_ratios = [0.0, 1 / 16, 2 / 16, 4 / 16, 8 / 16, 12 / 16, 1.0]
    elem_per_lane = (rows * cols) // num_lanes
    for ratio in dirty_ratios:
        mod_flat = ref_mat.reshape(-1).copy()
        num_dirty_lanes = int(round(ratio * num_lanes))
        if ratio > 0.0 and num_dirty_lanes == 0:
            num_dirty_lanes = 1
        num_dirty_elems = min(num_dirty_lanes * elem_per_lane, rows * cols)
        # Đảo toàn bộ bit pha ở các kênh được chọn để đảm bảo kênh đó chắc chắn bị đánh dấu dirty
        mod_flat[:num_dirty_elems] ^= max_code
        matrices.append(mod_flat.reshape(rows, cols))

    # 4. Mẫu 60..63: 4 mẫu ngẫu nhiên cố định seed để kiểm thử stress
    for _ in range(4):
        matrices.append(rng.integers(0, max_code + 1, size=(rows, cols), dtype=np.int32))

    assert len(matrices) == depth
    return matrices


def pack_matrix_to_lanes(mat: np.ndarray, phase_bits: int, num_lanes: int) -> list[int]:
    """
    Trải phẳng ma trận (row-major), tách thành num_lanes kênh,
    đóng gói mỗi kênh thành số nguyên MSB-first.
    """
    flat = mat.reshape(-1)
    bits = []
    for val in flat:
        v = int(val)
        for b in range(phase_bits - 1, -1, -1):
            bits.append((v >> b) & 1)

    total_bits = len(bits)
    assert total_bits % num_lanes == 0, "Tổng số bit phải chia hết cho NUM_LANES."
    lane_bits = total_bits // num_lanes
    assert lane_bits % 4 == 0, "Độ rộng mỗi kênh phải là bội số của 4 bit để xuất chuẩn HEX."

    lanes = []
    for k in range(num_lanes):
        chunk = bits[k * lane_bits : (k + 1) * lane_bits]
        lane_val = 0
        for bit in chunk:
            lane_val = (lane_val << 1) | bit
        lanes.append(lane_val)
    return lanes


def generate_config_files(
    out_dir: str, rows: int, cols: int, phase_bits: int, num_lanes: int, depth: int = 64
) -> list[np.ndarray]:
    """Xuất file codebook BRAM (.hex), file expected (.hex) và báo cáo thống kê Delta (.txt)."""
    tag = f"{rows}x{cols}_{phase_bits}b_K{num_lanes}"
    total_bits = rows * cols * phase_bits
    lane_bits = total_bits // num_lanes
    hex_digits = lane_bits // 4

    matrices = build_codebook_matrices(rows, cols, phase_bits, num_lanes, depth)
    all_lanes = [pack_matrix_to_lanes(m, phase_bits, num_lanes) for m in matrices]

    codebook_path = os.path.join(out_dir, f"codebook_{tag}.hex")
    expected_path = os.path.join(out_dir, f"expected_{tag}.hex")
    meta_path = os.path.join(out_dir, f"metadata_{tag}.txt")

    # 1. File nạp trực tiếp vào BRAM Verilog ($readmemh): 1 dòng = 1 kênh (D * K dòng)
    with open(codebook_path, "w", encoding="utf-8") as f_cb:
        for pid in range(depth):
            for k in range(num_lanes):
                f_cb.write(f"{all_lanes[pid][k]:0{hex_digits}X}\n")

    # 2. File Golden Reference toàn mẫu: 1 dòng = 1 mẫu ghép {lane_{K-1}, ..., lane_0}
    with open(expected_path, "w", encoding="utf-8") as f_exp:
        for pid in range(depth):
            full_hex = "".join(
                f"{all_lanes[pid][k]:0{hex_digits}X}" for k in range(num_lanes - 1, -1, -1)
            )
            f_exp.write(f"{full_hex}\n")

    # 3. File thống kê Delta Update để đối chiếu với delta_detector.v
    with open(meta_path, "w", encoding="utf-8") as f_meta:
        f_meta.write(f"=== RIS GOLDEN MODEL METADATA ({tag}) ===\n")
        f_meta.write(f"ROWS={rows}, COLS={cols}, PHASE_BITS={phase_bits}, NUM_LANES={num_lanes}\n")
        f_meta.write(f"TOTAL_BITS={total_bits}, LANE_BITS={lane_bits}, CODEBOOK_DEPTH={depth}\n")
        f_meta.write(f"BRAM_LINES={depth * num_lanes} (addr = pattern_id * {num_lanes} + lane_idx)\n\n")
        f_meta.write("Kiểm tra nhóm Delta Benchmark (so với Pattern 52 làm mốc):\n")
        ref_lanes = all_lanes[52]
        for pid in range(52, 60):
            dirty_mask = 0
            dirty_cnt = 0
            for k in range(num_lanes):
                if all_lanes[pid][k] != ref_lanes[k]:
                    dirty_mask |= 1 << k
                    dirty_cnt += 1
            pct = 100.0 * dirty_cnt / num_lanes
            f_meta.write(
                f"  Pattern 52 -> {pid:2d} | Dirty lanes: {dirty_cnt:2d}/{num_lanes:2d} "
                f"({pct:6.2f}%) | lane_dirty_mask = 0x{dirty_mask:0{(num_lanes + 3) // 4}X}\n"
            )

    print(
        f"[OK] Đã sinh cấu hình {tag:14s} | "
        f"Lane = {lane_bits:4d} bit ({hex_digits:3d} hex) | "
        f"File: codebook_{tag}.hex"
    )
    return matrices


def plot_sample_patterns(out_dir: str, mat_16_1b: list[np.ndarray], mat_16_2b: list[np.ndarray]) -> None:
    """Vẽ minh họa một số ma trận pha lái búp sóng (1-bit và 2-bit) lưu ra file PNG."""
    fig, axes = plt.subplots(2, 3, figsize=(10.0, 6.8), dpi=150, constrained_layout=True)
    sample_ids = [4, 9, 25]  # 3 góc lái búp sóng đại diện
    titles = ["Góc (-55°, 0°)", "Góc (-5°, 0°)", "Góc (+45°, 45°)"]

    for col, (pid, title) in enumerate(zip(sample_ids, titles)):
        im0 = axes[0, col].imshow(mat_16_1b[pid], cmap="Greys", vmin=0, vmax=1, interpolation="nearest")
        axes[0, col].set_title(f"16×16 1-bit | Mẫu #{pid}\n{title}", pad=8)
        axes[0, col].set_xlabel("Cột (m)", labelpad=6)
        if col == 0:
            axes[0, col].set_ylabel("Hàng (n)")

        im1 = axes[1, col].imshow(mat_16_2b[pid], cmap="viridis", vmin=0, vmax=3, interpolation="nearest")
        axes[1, col].set_title(f"16×16 2-bit | Mẫu #{pid}\n{title}", pad=8)
        axes[1, col].set_xlabel("Cột (m)", labelpad=6)
        if col == 0:
            axes[1, col].set_ylabel("Hàng (n)")

    cbar0 = fig.colorbar(im0, ax=axes[0, :], shrink=0.88, pad=0.02, ticks=[0, 1])
    cbar0.ax.set_yticklabels(["0 (0°)", "1 (180°)"])

    cbar1 = fig.colorbar(im1, ax=axes[1, :], shrink=0.88, pad=0.02, ticks=[0, 1, 2, 3])
    cbar1.ax.set_yticklabels(["00 (0°)", "01 (90°)", "10 (180°)", "11 (270°)"])

    fig.suptitle("Minh họa ma trận pha RIS sinh từ Python Golden Model", fontweight="bold", fontsize=12)
    save_path = os.path.join(out_dir, "sample_ris_phase_patterns.png")
    plt.savefig(save_path, dpi=300)
    plt.close(fig)
    print(f"[OK] Đã lưu hình minh họa: {save_path}")


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(script_dir, "output_data")
    os.makedirs(out_dir, exist_ok=True)

    # Danh sách đầy đủ các cấu hình cần cho luận văn (Baseline K=1 và Đề xuất K=16)
    configs = [
        (16, 16, 1, 16),  # Đề xuất: 16x16, 1-bit, 16 kênh
        (16, 16, 2, 16),  # Đề xuất: 16x16, 2-bit, 16 kênh
        (32, 32, 1, 16),  # Đề xuất: 32x32, 1-bit, 16 kênh
        (32, 32, 2, 16),  # Đề xuất: 32x32, 2-bit, 16 kênh
        (16, 16, 1, 1),   # Baseline: 16x16, 1-bit, 1 kênh nối tiếp
        (16, 16, 2, 1),   # Baseline: 16x16, 2-bit, 1 kênh nối tiếp
        (32, 32, 1, 1),   # Baseline: 32x32, 1-bit, 1 kênh nối tiếp
        (32, 32, 2, 1),   # Baseline: 32x32, 2-bit, 1 kênh nối tiếp
    ]

    saved_mats = {}
    for rows, cols, pbits, lanes in configs:
        mats = generate_config_files(out_dir, rows, cols, pbits, lanes, depth=64)
        saved_mats[(rows, cols, pbits, lanes)] = mats

    plot_sample_patterns(out_dir, saved_mats[(16, 16, 1, 16)], saved_mats[(16, 16, 2, 16)])
    print("\nHoàn tất sinh toàn bộ dữ liệu Golden Model trong:", out_dir)


if __name__ == "__main__":
    main()