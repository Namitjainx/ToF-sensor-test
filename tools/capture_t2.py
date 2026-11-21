import sys, time, csv, statistics, serial

# usage: python capture_t2.py COM5 0.5 100     (port, true_distance_m or 'none', frames)
port, dist, nframes = sys.argv[1], sys.argv[2], int(sys.argv[3])
ser = serial.Serial(port, 115200, timeout=2)
ser.write(b"x"); time.sleep(0.3); ser.reset_input_buffer()
ser.write(b"t")
rows, reboot = [], False
while len(rows) < nframes:
    line = ser.readline().decode(errors="ignore").strip()
    if line.startswith("=== boot"):
        reboot = True
        break
    p = line.split(",")
    if len(p) == 4 and p[0].isdigit():
        rows.append((int(p[0]), int(p[1]), p[2], int(p[3])))
ser.write(b"x")
tag = "none" if dist == "none" else f"{float(dist):.2f}m"
with open(f"logs/t2_{tag}.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["ms", "frame", "centre_mm", "nvalid"]); w.writerows(rows)
fps = (len(rows) - 1) / ((rows[-1][0] - rows[0][0]) / 1000) if len(rows) > 1 else 0
vals = [float(r[2]) for r in rows if r[2] != "nan"]
bad = [v for v in vals if v < 0 or v > 12000]
print(f"frames={len(rows)} fps={fps:.2f} valid={len(vals)} nan={len(rows)-len(vals)} "
      f"out_of_range={len(bad)} reboot={reboot}")
if vals and dist != "none":
    true_mm = float(dist) * 1000
    m, s = statistics.mean(vals), statistics.pstdev(vals)
    print(f"true={true_mm:.0f} mm mean={m:.2f} sd={s:.2f} error={m-true_mm:+.2f} mm")