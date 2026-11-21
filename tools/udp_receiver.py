import socket, struct, sys, time, csv

# usage: python udp_receiver.py [port] [expected_packets]
port = int(sys.argv[1]) if len(sys.argv) > 1 else 5005
expected = int(sys.argv[2]) if len(sys.argv) > 2 else None
FMT = "<IIIHH6f"; SIZE = struct.calcsize(FMT)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.bind(("0.0.0.0", port)); s.settimeout(5)
name = time.strftime("logs/t4_%Y%m%d_%H%M%S.csv")
seen, first, last, t_first, t_last = set(), None, None, None, None
f = open(name, "w", newline=""); w = csv.writer(f)
w.writerow(["rx_time", "seq", "t_ms", "tof_frame", "centre_mm", "min_mm", "ax", "ay", "az", "gx", "gy", "gz"])
print("waiting for packets...")
try:
    while True:
        try:
            d, _ = s.recvfrom(256)
        except socket.timeout:
            if first is not None: break
            continue
        if len(d) != SIZE: continue
        u = struct.unpack(FMT, d); now = time.time()
        seen.add(u[0]); w.writerow([f"{now:.3f}", *u])
        if first is None: first, t_first = u[0], now
        last, t_last = max(last or 0, u[0]), now
finally:
    f.close()
exp = expected or (last + 1)
lost = exp - len(seen)
dur = t_last - t_first
summary = (f"received={len(seen)} expected={exp} lost={lost} loss={100*lost/exp:.3f}% "
           f"duration={dur:.1f}s rate={len(seen)/dur:.2f} Hz")
print(summary)
open(name.replace(".csv", "_summary.txt"), "w").write(summary + "\n")