"""C++ ↔ Python 地图文件对拍。

用法：
    python cross_check.py <map_tool.exe> <workdir>

做四件事：
  1. C++ 写一张已知图案的地图 → Python 的 rosmaster_gridmap 读，值与预期一致
  2. C++ 写的 YAML 与 Python 产物逐字节同格式（10 行、块式 origin）
  3. Python 写一张地图 → C++ 读，与 Python 自己读出来的值一致
  4. 中间值（37）落盘后读回必须是 -1

需要 PyYAML（本机在 D:\\miniforge\\envs\\bigwork 里）。
"""

import subprocess
import sys
import warnings
from pathlib import Path

HERE = Path(__file__).resolve()
# cpp_client/test -> 客户端 -> python_client/.../src
SRC = HERE.parents[2] / "python_client" / "rosmaster-client-0.3.0-src" / "rosmaster-client-0.3.0" / "src"
sys.path.insert(0, str(SRC))

from rosmaster_gridmap import OCCUPIED, UNKNOWN, GridMap  # noqa: E402

failures = []


def check(ok, message):
    if not ok:
        failures.append(message)
        print(f"  FAIL: {message}")
    else:
        print(f"  ok  : {message}")


def run_tool(tool, *args):
    result = subprocess.run(
        [tool, *args], capture_output=True, text=True, encoding="utf-8", check=False
    )
    if result.returncode != 0:
        print(result.stdout)
        print(result.stderr)
        raise SystemExit(f"map_tool {' '.join(args)} 失败")
    fields = {}
    for line in result.stdout.splitlines():
        if "=" in line:
            key, _, value = line.partition("=")
            fields[key] = value
    return fields


def run_raw(tool, *args):
    result = subprocess.run(
        [tool, *args], capture_output=True, text=True, encoding="utf-8", check=False
    )
    if result.returncode != 0:
        print(result.stdout)
        print(result.stderr)
        raise SystemExit(f"map_tool {' '.join(args)} 失败")
    return result.stdout


def trinary(values):
    """C++ 内存里的值 -> 落盘再读回的三值（只处理本脚本用到的取值）。"""
    return [value if value in (-1, 0, 100) else -1 for value in values]


def main():
    if len(sys.argv) < 3:
        raise SystemExit("用法：python cross_check.py <map_tool.exe> <workdir>")

    tool = sys.argv[1]
    workdir = Path(sys.argv[2])

    print("[1] C++ 写 → Python 读")
    written = run_tool(tool, "write", str(workdir / "cpp"))
    intended = [int(value) for value in written["VALUES"].split(",")]
    yaml_path = Path(written["PATH"])

    loaded = GridMap.load(yaml_path)
    check((loaded.width, loaded.height) == (8, 6), f"尺寸 = {loaded.width}x{loaded.height}")
    actual = [loaded.get(x, y) for y in range(loaded.height) for x in range(loaded.width)]
    expected = trinary(intended)
    check(actual == expected, "Python 读出的值与 C++ 写入的（三值化后）一致")
    if actual != expected:
        diffs = [(i, a, b) for i, (a, b) in enumerate(zip(actual, expected)) if a != b][:5]
        print("    前几个差异:", diffs)

    print("[2] YAML 文本格式")
    text = yaml_path.read_text(encoding="utf-8")
    expected_text = (
        "image: cpp_map.pgm\n"
        "resolution: 0.05\n"
        "origin:\n"
        "- 0.0\n"
        "- 0.0\n"
        "- 0.0\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n"
        "mode: trinary\n"
    )
    check(text == expected_text, "YAML 与 Python 产物同格式（10 行、块式 origin）")
    if text != expected_text:
        print("    实际:", repr(text))

    print("[3] Python 写 → C++ 读")
    py_dir = workdir / "py"
    py_dir.mkdir(parents=True, exist_ok=True)
    py_map = GridMap(width=8, height=6, resolution=0.05)
    for y in range(6):
        for x in range(8):
            py_map.set(x, y, OCCUPIED if (x + y) % 2 == 0 else 0)
    py_map.set(0, 5, UNKNOWN)
    py_yaml = py_map.save(str(py_dir / "py_map.yaml"))

    py_loaded = GridMap.load(py_yaml)
    py_values = [py_loaded.get(x, y) for y in range(6) for x in range(8)]
    read_back = run_tool(tool, "read", str(py_yaml))
    cpp_values = [int(value) for value in read_back["VALUES"].split(",")]
    check(read_back.get("SIZE") == "8x6", f"C++ 读出的尺寸 = {read_back.get('SIZE')}")
    check(cpp_values == py_values, "C++ 读出的值与 Python 自己读的一致")

    print("[4] 中间值落盘")
    check(expected[19] == -1, "C++ 内存里的 37 在落盘后变成 -1")
    check(actual[19] == -1, "Python 读回来的那一格也是 -1")

    print("[5] PGM 逐字节比对")
    same_pixels = GridMap(width=8, height=6, resolution=0.05)
    for index, value in enumerate(expected):
        same_pixels.set(index % 8, index // 8, value)
    same_yaml = same_pixels.save(str(yaml_path.parent / "expected.yaml"))
    cpp_pgm = yaml_path.with_suffix(".pgm").read_bytes()
    py_pgm = same_yaml.with_suffix(".pgm").read_bytes()
    check(cpp_pgm == py_pgm, "两张 PGM 的字节完全相同（头、行序、灰度值）")
    if cpp_pgm != py_pgm:
        print("    C++ :", cpp_pgm[:15], len(cpp_pgm))
        print("    Py  :", py_pgm[:15], len(py_pgm))

    print("[6] 真实案例 test/map")
    real_yaml = HERE.parent / "map" / "maze_3_6x6.yaml"
    stats = run_tool(tool, "stats", str(real_yaml))
    check(stats.get("SIZE") == "122x123", f"C++ 读出尺寸 = {stats.get('SIZE')}")
    check(abs(float(stats.get("RES", "0")) - 0.05) < 1e-12, "C++ 读出分辨率 = 0.05")
    check(stats.get("WARN", "") != "", "C++ 对 free_thresh=0.25 给出了告警")

    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        py_real = GridMap.load(real_yaml)
    py_counts = {"UNKNOWN": 0, "FREE": 0, "OCCUPIED": 0}
    for y in range(py_real.height):
        for x in range(py_real.width):
            value = py_real.get(x, y)
            py_counts["UNKNOWN" if value == -1 else ("OCCUPIED" if value == 100 else "FREE")] += 1
    for key in ("UNKNOWN", "FREE", "OCCUPIED"):
        check(
            stats.get(key) == str(py_counts[key]),
            f"{key}：C++ {stats.get(key)} / Python {py_counts[key]}",
        )

    dumped = run_raw(tool, "dump", str(real_yaml))
    cpp_rows = {}
    for line in dumped.splitlines():
        if line.startswith("ROW="):
            index, _, chars = line[4:].partition(" ")
            cpp_rows[int(index)] = chars
    mismatches = 0
    for y in range(py_real.height):
        chars = cpp_rows.get(y, "")
        for x in range(py_real.width):
            value = py_real.get(x, y)
            expected_char = "U" if value == -1 else ("O" if value == 100 else "F")
            if x >= len(chars) or chars[x] != expected_char:
                mismatches += 1
    check(mismatches == 0, f"C++ 与 Python 逐格一致（差异 {mismatches} 格）")

    png_path = real_yaml.parent / "maze.png"
    if png_path.exists():
        try:
            from PIL import Image

            png = Image.open(png_path).convert("RGB")
            width_px, height_px = png.size
            same = diff = 0
            for y in range(py_real.height):
                py = int((py_real.height - 1 - y + 0.5) * height_px / py_real.height)
                for x in range(py_real.width):
                    px = int((x + 0.5) * width_px / py_real.width)
                    r, g, b = png.getpixel((px, py))
                    if (r, g, b) == (255, 255, 0):
                        continue  # 黄色是高亮轨迹，跳过
                    sampled = "O" if r < 64 else ("F" if r > 240 else "U")
                    value = py_real.get(x, y)
                    expected_char = "O" if value == 100 else ("F" if value == 0 else "U")
                    if sampled == expected_char:
                        same += 1
                    else:
                        diff += 1
            ratio = same / max(1, same + diff)
            check(ratio > 0.90, f"与对照图 maze.png 的结构一致率 {ratio:.2%}")
        except ImportError:
            print("  skip: 没有 PIL，跳过对照图比较")

    if failures:
        print(f"\ncross_check：{len(failures)} 项失败")
        return 1
    print("\ncross_check：全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
