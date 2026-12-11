"""复刻 PC 端 mode1 原始点云的水平角解算，按 slot 检查角度是否落在 FOV 内。

用法: python analyze_mode1_fov.py <capture.bin> [calib.csv]
"""
import csv
import struct
import sys
import collections

CAP = sys.argv[1] if len(sys.argv) > 1 else r"C:/JoeStar/tools/_cap_mode1.bin"
CAL = sys.argv[2] if len(sys.argv) > 2 else str(
    __import__("pathlib").Path(__file__).resolve().parents[1] / "dist-local/calib/cs96beta_calibration.csv")

# ---------- 读标定 ----------
enc = {}
param = {}
std_enc = {}
side = {}
for r in list(csv.reader(open(CAL)))[1:]:
    if not r:
        continue
    sec = r[0]
    if sec == "encoder_angle":
        enc[int(r[2])] = float(r[3])
    elif sec == "parameter":
        param[r[1]] = float(r[3])
    elif sec == "standard_encoder":
        std_enc[int(r[2])] = float(r[3])
    elif sec == "side_angular_offset":
        side[int(r[2])] = float(r[3])

table = [enc[i] for i in range(241)]
omega0 = param.get("omega0", -60.0)
ANCHOR_START = -30.0                                       # 每面锚定表机械锚点
starting = []
for f in range(4):
    starting.append(std_enc[f] / 240.0 * 360.0 + side[f] / 256.0 * 1.5)
dial_base = [starting[f] - ANCHOR_START for f in range(4)]
table_start = [table[int(round(std_enc[f]))] for f in range(4)]
print("angle_face(计数) =", [std_enc[f] for f in range(4)])
print("startingAngle(码盘绝对角°) =", [round(v, 3) for v in starting])
print("tableStart(每面锚定表起爆点°) =", [round(v, 3) for v in table_start])
print("dialBase =", [round(v, 3) for v in dial_base])

KSCALE = 240
NOMINAL = 360.0 / KSCALE


def face_of_scale(scale):
    best, bestd = 0, KSCALE
    for f in range(4):
        d = (scale - int(round(std_enc[f]))) % KSCALE
        if d < bestd:
            bestd, best = d, f
    return best


def pa_angle(scale, real):
    a = table[scale] if 0 <= scale <= 240 else scale * NOMINAL
    a += dial_base[face_of_scale(scale)]
    a += 0.0009 * real
    return a % 360.0


def face_by_pa(pa):
    rng = 40.0 * NOMINAL
    tol = 5.0 * NOMINAL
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


# ---------- 读抓包 ----------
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
    word0 = struct.unpack_from("<I", pkt, 9)[0]
    mirror = (word0 >> 12) & 0xFFFFF
    frames[fid][slot] = ((mirror >> 12) & 0xFF, mirror & 0xFFF)

full = [(f, s) for f, s in frames.items() if len(s) == 800]
print("\n帧数=%d，满 800 slot 的帧=%d" % (len(frames), len(full)))
if not full:
    sys.exit(1)

for fid, slots in full[:1]:
    print("\n===== frame %d =====" % fid)
    # 复刻 parseOrigin：首包判面，之后锁面
    first = min(s for s in slots if s > 0)
    sc, re_ = slots[first]
    pa0 = pa_angle(sc, re_)
    locked = face_by_pa(pa0)
    print("首包 slot=%d scale=%d real=%d pa=%.2f -> 锁定 face=%d" % (first, sc, re_, pa0, locked))

    rows = []
    for slot in sorted(slots):
        sc, re_ = slots[slot]
        face = locked
        if slot == 0:
            hc = 0.0
        else:
            e = table[sc]
            nxt = table[sc + 1] if sc < 240 else e + NOMINAL
            spacing = nxt - e
            if not (0 < spacing <= 3 * NOMINAL):
                spacing = NOMINAL
            real_part = re_ / 1701.0 * spacing
            lim = spacing * 1.05
            if real_part < -lim or real_part > lim:
                real_part = max(-lim, min(lim, real_part))
            start = table_start[face] if 0 <= face < 4 else 0.0
            hc = e + real_part - start
            while hc > 180:
                hc -= 360
            while hc < -180:
                hc += 360
        om = hc * 2.0 + omega0
        rows.append((slot, sc, re_, hc, om))

    in_fov = sum(1 for r in rows if -60.0 <= r[4] <= 60.0)
    print("omega 落在 [-60,60] 的 slot: %d / %d (%.1f%%)" % (in_fov, len(rows), 100.0 * in_fov / len(rows)))

    # 每 20 个 slot 一段，打印范围与是否越界
    print("\n slot区间   scale范围   omega min     max     hc min    max   越界")
    step = 20
    for a in range(0, 800, step):
        seg = [r for r in rows if a <= r[0] < a + step]
        if not seg:
            continue
        omin = min(r[4] for r in seg)
        omax = max(r[4] for r in seg)
        hmin = min(r[3] for r in seg)
        hmax = max(r[3] for r in seg)
        bad = "OUT" if (omin < -60 or omax > 60) else ""
        print("%4d-%4d  %3d-%3d  %9.2f %8.2f  %7.2f %7.2f  %s" %
              (a, a + step - 1, min(r[1] for r in seg), max(r[1] for r in seg),
               omin, omax, hmin, hmax, bad))

    # 相邻 slot 的 omega 跳变
    print("\n相邻 slot omega 跳变 > 2° 的位置:")
    n = 0
    for i in range(1, len(rows)):
        d = rows[i][4] - rows[i - 1][4]
        if abs(d) > 2.0:
            print("  slot %3d -> %3d : %8.2f -> %8.2f (Δ=%.2f) scale %d->%d" %
                  (rows[i - 1][0], rows[i][0], rows[i - 1][4], rows[i][4], d,
                   rows[i - 1][1], rows[i][1]))
            n += 1
            if n > 12:
                print("  ...")
                break
