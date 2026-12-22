import os
import sys


def verify_capture(expected_file: str, rtl_capture_file: str, num_lanes: int) -> bool:
    """So sánh từng bit giữa kết quả mô phỏng RTL (Questa) và Python Golden Model."""
    if not os.path.exists(expected_file):
        print(f"[ERROR] Không tìm thấy file chuẩn: {expected_file}")
        return False
    if not os.path.exists(rtl_capture_file):
        print(f"[ERROR] Không tìm thấy file kết quả RTL: {rtl_capture_file}")
        return False

    with open(expected_file, "r", encoding="utf-8") as f:
        expected_lines = [line.strip().upper() for line in f if line.strip()]

    with open(rtl_capture_file, "r", encoding="utf-8") as f:
        rtl_lines = [line.strip() for line in f if line.strip() and not line.strip().startswith("#")]

    if not rtl_lines:
        print("[ERROR] File kết quả RTL đang trống.")
        return False

    total_hex_len = len(expected_lines[0])
    lane_hex_len = total_hex_len // num_lanes
    passed = 0
    failed = 0

    print(f"Đang kiểm tra {len(rtl_lines)} giao dịch chốt pha từ {os.path.basename(rtl_capture_file)}...")

    for idx, line in enumerate(rtl_lines, start=1):
        parts = line.split()
        if len(parts) != 2:
            print(f"[FAIL] Dòng {idx}: Sai định dạng (cần '<pattern_id> <hex_data>'): {line}")
            failed += 1
            continue

        pid = int(parts[0])
        got_hex = parts[1].upper().zfill(total_hex_len)

        # Kiểm tra trạng thái không xác định (X/Z) từ mô phỏng Verilog
        if any(ch not in "0123456789ABCDEF" for ch in got_hex):
            print(f"[FAIL] Giao dịch #{idx} (Pattern {pid}): Phát hiện giá trị X/Z trong ngõ ra RTL!")
            failed += 1
            continue

        exp_hex = expected_lines[pid]
        if got_hex == exp_hex:
            passed += 1
        else:
            failed += 1
            print(f"[FAIL] Giao dịch #{idx} (Pattern {pid}): Dữ liệu không khớp!")
            # Soi chi tiết từng kênh để tìm nhanh vị trí lỗi
            for k in range(num_lanes):
                # Nhớ quy ước ghép {lane_{K-1}, ..., lane_0}
                slice_idx = num_lanes - 1 - k
                s = slice_idx * lane_hex_len
                e = s + lane_hex_len
                if got_hex[s:e] != exp_hex[s:e]:
                    print(f"       -> Lệch tại Lane {k:2d}: Mong đợi 0x{exp_hex[s:e]} | Thu được 0x{got_hex[s:e]}")

    print("-" * 60)
    print(f"KẾT QUẢ KIỂM CHỨNG: {passed}/{len(rtl_lines)} PASS | {failed} FAIL")
    if failed == 0:
        print(">>> VERIFICATION PASSED 100% (KHỚP TUYỆT ĐỐI VỚI GOLDEN MODEL) <<<")
        return True
    return False


if __name__ == "__main__":
    # Chạy tự kiểm tra nhanh (self-test) nếu chưa truyền đối số dòng lệnh
    script_dir = os.path.dirname(os.path.abspath(__file__))
    out_dir = os.path.join(script_dir, "output_data")

    if len(sys.argv) == 4:
        ok = verify_capture(sys.argv[1], sys.argv[2], int(sys.argv[3]))
        sys.exit(0 if ok else 1)
    else:
        print("Cách dùng sau khi chạy Questa:")
        print("  python verify_rtl_output.py <expected.hex> <rtl_captured.txt> <num_lanes>")
        print("Ví dụ:")
        print(
            f"  python verify_rtl_output.py "
            f"{os.path.join(out_dir, 'expected_16x16_1b_K16.hex')} rtl_out.txt 16"
        )