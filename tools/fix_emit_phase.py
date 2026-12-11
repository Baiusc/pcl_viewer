"""修正 CS96 Beta 标定的「发光窗口相位」。

背景见 doc/cs96beta_pa_angle_analysis.md §10：
ARM 固件更新后，每面实际发光窗口从 9/69/129/189 刻度开始，
而标定写的 angle_face 是 24/84/144/204 —— 相位差 15 刻度（22.5° 机械 / 45° 光学）。
后果是原始点云每帧前 15 个刻度（约 307/800 个 slot，38%）被算到 FOV 之外。

本脚本按「前移 N 刻度」改写标定：
  · 聚合 CSV：angle_face_N -= N，encoder_angle 整表前移 N 行 T'(s) = T((s+N) mod 240)
  · 目录布局：ys_calibration.ini 的 angle_face_N -= N，
              ys_encoder_angle.csv 的 scale 列同样前移 N 行

用法：
  python tools/fix_emit_phase.py --check  <calib.csv | 标定目录>
  python tools/fix_emit_phase.py --shift 15 <calib.csv | 标定目录>   # 就地改写，先存 .bak

注意：目录布局里的 ys_encoder_angle.csv / ys_calibration.ini 也是下发到 ARM 的文件，
改写它等于改设备端的标定，请先确认 ARM 端是否也需要同样的相位。
"""
import argparse
import csv
import io
import os
import shutil
import sys

FACES = 4
SCALES = 240


def read_unified(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.reader(f))


def unify_summary(rows):
    enc = {}
    faces = []
    for r in rows[1:]:
        if not r:
            continue
        if r[0] == "encoder_angle":
            enc[int(r[2])] = float(r[3])
        elif r[0] == "standard_encoder":
            faces.append((r[1], int(float(r[3]))))
    return enc, faces


def check_csv(path):
    rows = read_unified(path)
    enc, faces = unify_summary(rows)
    print("%s" % path)
    print("  angle_face: %s" % ", ".join("%s=%d" % (k, v) for k, v in faces))
    if not enc:
        print("  未找到 encoder_angle 段")
        return
    # 表在锚点处会掉一个约 -88° 的台阶，用台阶位置反推当前锚点
    jumps = []
    for i in range(SCALES):
        d = enc[(i + 1) % SCALES] - enc[i]
        if d < -45:
            jumps.append(i + 1 if i + 1 < SCALES else 0)
    print("  编码器表台阶位置(段起点): %s" % jumps)
    print("  首行 T(0)=%.3f  T(240)=%.3f" % (enc.get(0, 0), enc.get(SCALES, enc.get(0, 0))))


def shift_csv(path, n):
    rows = read_unified(path)
    enc = {}
    for r in rows[1:]:
        if r and r[0] == "encoder_angle":
            enc[int(r[2])] = r[3]
    if len(enc) < SCALES:
        sys.exit("encoder_angle 段不完整（需要 0..240 共 241 行），中止")

    out = []
    for r in rows:
        if not r:
            out.append(r)
            continue
        if r[0] == "encoder_angle":
            i = int(r[2])
            src = enc[(i + n) % SCALES] if i < SCALES else enc[n % SCALES]
            r = r[:3] + [src] + r[4:]
        elif r[0] == "standard_encoder":
            r = r[:3] + [str(int(float(r[3])) - n)] + r[4:]
        out.append(r)

    backup = path + ".bak"
    if not os.path.exists(backup):
        shutil.copy2(path, backup)
    with open(path, "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows(out)
    print("已改写 %s（备份 %s）" % (path, os.path.basename(backup)))


def shift_dir(path, n):
    ini = os.path.join(path, "ys_calibration.ini")
    csvp = os.path.join(path, "ys_encoder_angle.csv")
    if not os.path.isfile(ini) or not os.path.isfile(csvp):
        sys.exit("目录里缺少 ys_calibration.ini 或 ys_encoder_angle.csv")

    # 1) ini：angle_face_N -= n
    lines = io.open(ini, encoding="utf-8").read().splitlines(keepends=True)
    changed = 0
    for i, line in enumerate(lines):
        s = line.lstrip()
        if not s.startswith("angle_face_"):
            continue
        head, _, rest = line.partition("=")
        quote = '"' if '"' in rest else ""
        body = rest.split(";", 1)
        value_txt = body[0].strip().strip('"')
        try:
            value = int(float(value_txt))
        except ValueError:
            continue
        tail = (";" + body[1]) if len(body) > 1 else "\n"
        lines[i] = "%s= %s%d%s %s" % (head, quote, value - n, quote, tail if tail.endswith("\n") else tail + "\n")
        changed += 1
    if changed != FACES:
        sys.exit("angle_face 只改到 %d 处（应为 %d），中止" % (changed, FACES))
    shutil.copy2(ini, ini + ".bak")
    io.open(ini, "w", encoding="utf-8", newline="").write("".join(lines))

    # 2) 编码器表：按行序前移 n 行（表按 scale 升序排列）
    rows = list(csv.reader(open(csvp, newline="", encoding="utf-8")))
    header, body = rows[0], [r for r in rows[1:] if r]
    vals = {int(r[0]): r[1] for r in body}
    if len(vals) < SCALES:
        sys.exit("ys_encoder_angle.csv 行数不足 %d，中止" % SCALES)
    newbody = [[str(i), vals[(i + n) % SCALES]] for i in range(SCALES)]
    if SCALES in vals:
        newbody.append([str(SCALES), vals[(SCALES + n) % SCALES]])
    shutil.copy2(csvp, csvp + ".bak")
    with open(csvp, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(newbody)
    print("已改写目录 %s（ini / csv 各留一份 .bak）" % path)


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true", help="只检查当前相位")
    g.add_argument("--shift", type=int, help="前移的刻度数（本次使用的是 15）")
    ap.add_argument("path")
    a = ap.parse_args()

    if os.path.isdir(a.path):
        if a.check:
            for name in ("cs96beta_calibration.csv",):
                p = os.path.join(a.path, name)
                if os.path.isfile(p):
                    check_csv(p)
            csvp = os.path.join(a.path, "ys_encoder_angle.csv")
            if os.path.isfile(csvp):
                rows = list(csv.reader(open(csvp, newline="", encoding="utf-8")))
                vals = [float(r[1]) for r in rows[1:] if r and len(r) > 1]
                jumps = [i + 1 for i in range(min(SCALES, len(vals) - 1)) if vals[i + 1] - vals[i] < -45]
                print("%s\n  行数=%d  台阶位置=%s" % (csvp, len(vals), jumps))
            ini = os.path.join(a.path, "ys_calibration.ini")
            if os.path.isfile(ini):
                for line in io.open(ini, encoding="utf-8"):
                    if line.lstrip().startswith("angle_face_"):
                        print("  " + line.strip())
            return
        shift_dir(a.path, a.shift)
        return

    if a.check:
        check_csv(a.path)
        return
    shift_csv(a.path, a.shift)


if __name__ == "__main__":
    main()
