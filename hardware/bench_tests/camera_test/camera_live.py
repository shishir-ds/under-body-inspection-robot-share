"""Live view of a USB camera (OV5640 USB camera module).
Run:   python3 camera_live.py            # camera index 0 (the OV5640 on this Mac)
       python3 camera_live.py 1          # camera index 1 (the Mac's built-in camera)
       python3 camera_live.py 0 1920 1080   # ask for a resolution
Keys in the window:  q or Esc = quit,  s = save the current frame to camera_frames/,  f = toggle fps text
"""
import os, sys, time
import cv2

idx = int(sys.argv[1]) if len(sys.argv) > 1 else 0
w = int(sys.argv[2]) if len(sys.argv) > 2 else 1280
h = int(sys.argv[3]) if len(sys.argv) > 3 else 720

cap = cv2.VideoCapture(idx)
if not cap.isOpened():
    sys.exit(f"Camera {idx} could not be opened. Run camera_test.py to see which indexes exist.")
cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)

os.makedirs("camera_frames", exist_ok=True)
show_fps, fps, n, t0, saved = True, 0.0, 0, time.time(), 0
print("Live view started. q/Esc = quit, s = save frame, f = fps on/off")
while True:
    ok, frame = cap.read()
    if not ok:
        print("No frame from the camera (cable loose?)")
        break
    n += 1
    if time.time() - t0 >= 1.0:
        fps, n, t0 = n / (time.time() - t0), 0, time.time()
    view = frame.copy()
    if show_fps:
        fh, fw = view.shape[:2]
        cv2.putText(view, f"cam {idx}  {fw}x{fh}  {fps:.1f} fps", (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.imshow(f"Camera {idx} (q to quit)", view)
    k = cv2.waitKey(1) & 0xFF
    if k in (ord("q"), 27):
        break
    if k == ord("s"):
        saved += 1
        path = f"camera_frames/live_{int(time.time())}.jpg"
        cv2.imwrite(path, frame)
        print("saved", path)
    if k == ord("f"):
        show_fps = not show_fps
cap.release()
cv2.destroyAllWindows()
