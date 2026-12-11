"""离线验证：把编码器表的锚点相位前移 N 个刻度（同时把 angle_face_* 前移 N）后，
mode1 原始点云的水平角是否连续、是否都落在 [-60,60] 内。

用法: python verify_phase.py <capture.bin> <calib.csv> [shift]
"""
import csv
import struct
import sys
import collections

CAP = sys.argv[1] if len(sys.argv) > 1 else r"C:/JoeStar/tools/_cap_mode1.bin"
CAL = sys.argv[2] if len(sys.argv) > 2 else str(
    __import__("pathlib").Path(__file__).resolve().parents[1] / "dist-local/calib/cs96beta_calibration.csv")
SHIFT = int(sys.argv[3]) if len(sys.argv) > 3 else 0

enc, param, std_enc, side = {}, {}, {}, {}
for r in list(csv.reader(open(CAL)))[1:]:
    if not r:
        continue
    s = r[0]
    if s == "encoder_angle":
        enc[int(r[2])] = float(r[3])
    elif s == "parameter":
        param[r[1]] = float(r[3])
    elif s == "standard_encoder":
        std_enc[int(r[2])] = float(r[3])
    elif s == "side_angular_offset":
        side[int(r[2])] = float(r[3])

raw = [enc[i] for i in range(240)]
# 表相位前移 SHIFT：新表在 s 处取原表 s+SHIFT 的值
table = [raw[(i + SHIFT) % 240] for i in range(240)] + [raw[(240 + SHIFT) % 240]]
omega0 = param.get("omega0", -60.0)
ANCHOR = -30.0
face_counts = [ (std_enc[f] - SHIFT) % 240 for f in range(4) ]
starting = [face_counts[f] / 240.0 * 360.0 + side[f] / 256.0 * 1.5 for f in range(4)]
dial_base = [starting[f] - ANCHOR for f in range(4)]
table_start = [table[int(round(face_counts[f]))] for f in range(4)]
print("shift=%d  angle_face=%s  startingAngle=%s  tableStart=%s" %
      (SHIFT, face_counts, [round(v, 2) for v in starting], [round(v, 2) for v in table_start]))

KSCALE, NOMINAL = 240, 360.0 / 240.0


def face_of_scale(scale):
    best, bestd = 0, KSCALE
    for f in range(4):
        d = (scale - int(round(face_counts[f]))) % KSCALE
        if d < bestd:
            bestd, best = d, f
    return best


def pa_angle(scale, real):
    a = table[scale] + dial_base[face_of_scale(scale)] + 0.0009 * real
    return a % 360.0


def face_by_pa(pa):
    rng, tol = 40.0 * NOMINAL, 5.0 * NOMINAL
    matched = -1
    for f in range(4):
        d = pa - starting[f]
        while d > 180:
            d -= 360
        while d < -180:
            d += 360
        if -tol <= d <= rng + tol:
            if matched >= 0:
                return -1
            matched = f
    return matched


data = open(CAP, "rb").read()
off = 0
frames = collections.defaultdict(dict)
while off + 4 <= len(data):
    (ln,) = struct.unpack_from("<H", data, off)
    off += 2
    if off + ln > len(data):
        break
    pkt = data[off:off + ln]
    off += ln
    if ln != 1561 or pkt[0] != 0xAA:
        continue
    fid, slot = struct.unpack_from("<HH", pkt, 1)
    w0 = struct.unpack_from("<I", pkt, 9)[0]
    m = (w0 >> 12) & 0xFFFFF
    frames[fid][slot] = ((m >> 12) & 0xFF, m & 0xFFF)

full = [(f, s) for f, s in frames.items() if len(s) == 800]
print("满帧 %d 个" % len(full))

tot = bad = lock_bad = jumps = 0
for fid, slots in sorted(full):
    first = min(s for s in slots if s > 0)
    sc, re_ = slots[first]
    locked = face_by_pa(pa_angle(sc, re_))
    # 真值面：由窗口起点判断（窗口起点 = 9/69/129/189 → 0/1/2/3）
    true_face = None
    for f in range(4):
        if abs(sc - face_counts[f]) <= 3:
            true_face = f
    if locked != true_face:
        lock_bad += 1
    vals = []
    for slot in sorted(slots):
        sc, re_ = slots[slot]
        if slot == 0:
            hc = 0.0
        else:
            e = table[sc]
            nxt = table[sc + 1] if sc < 240 else e + NOMINAL
            sp = nxt - e
            if not (0 < sp <= 3 * NOMINAL):
                sp = NOMINAL
            rp = re_ / 1701.0 * sp
            lim = sp * 1.05
            rp = max(-lim, min(lim, rp))
            st = table_start[locked] if 0 <= locked < 4 else 0.0
            hc = e + rp - st
            while hc > 180:
                hc -= 360
            while hc < -180:
                hc += 360
        vals.append((slot, hc * 2.0 + omega0))
    inb = sum(1 for v in vals if -60.5 <= v[1] <= 60.5)
    tot += len(vals)
    bad += len(vals) - inb
    j = sum(1 for i in range(1, len(vals)) if 0 < vals[i][0] - vals[i - 1][0] <= 2
            and abs(vals[i][1] - vals[i - 1][1]) > 2.0)
    jumps += j
    if fid in (sorted(f for f, _ in full)[:4]):
        print("frame %d 锁面=%s(真值%s) 窗口 scale %d..%d  omega %.1f..%.1f  出界 %d/%d  跳变 %d" %
              (fid, locked, true_face, min(v[0] for v in vals), max(v[0] for v in vals),
               min(v[1] for v in vals), max(v[1] for v in vals), len(vals) - inb, len(vals), j))

print("\n合计: 出界 %d/%d (%.1f%%)，锁面错误 %d/%d 帧，跨 slot 跳变 %d 处" %
      (bad, tot, 100.0 * bad / tot, lock_bad, len(full), jumps))
