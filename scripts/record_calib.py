"""Record calibration frames from the car camera (video only, sends NO commands)."""
import sys, time, pathlib
import av, cv2

URL = "rtsp://172.16.11.1/live/ch00_1"
name = sys.argv[1] if len(sys.argv) > 1 else "intrinsics"
duration = 60.0 if name.startswith("intrinsics") else 5.0 if name.startswith("floor") else 30.0
every = 0.5  # seconds between saved frames

out = pathlib.Path("recordings/calib") / f"{name}_{time.strftime('%Y%m%d_%H%M%S')}"
out.mkdir(parents=True, exist_ok=True)
c = av.open(URL, options={"rtsp_transport": "udp", "fflags": "nobuffer"}, timeout=5.0)
print(f"recording '{name}' for {duration:.0f} s -> {out}")
t0 = time.monotonic(); last = -1e9; n = 0
for frame in c.decode(video=0):
    t = time.monotonic() - t0
    if t > duration:
        break
    if t - last >= every:
        img = frame.to_ndarray(format="bgr24")
        cv2.imwrite(str(out / f"f_{n:04d}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        last = t; n += 1
        print(f"\r{t:5.1f}s  saved {n}  ({img.shape[1]}x{img.shape[0]})", end="")
c.close()
print(f"\ndone: {n} frames in {out}")
