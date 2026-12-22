"""USB camera bench test (OV5640 USB camera module).
Tries camera indexes 0-3, prints the resolution and frame rate it gets, and saves one frame per working camera
to ./camera_frames/cam<i>.jpg. The Mac's built-in camera is usually index 0; the new USB camera is the extra one.
Run:  python3 camera_test.py
"""
import os, time
import cv2

os.makedirs("camera_frames", exist_ok=True)
for i in range(4):
    cap = cv2.VideoCapture(i)
    if not cap.isOpened():
        print(f"index {i}: not available")
        continue
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    for _ in range(10):          # let auto exposure settle
        cap.read()
    t0, n = time.time(), 0
    frame = None
    while time.time() - t0 < 2.0:
        ok, f = cap.read()
        if ok:
            frame, n = f, n + 1
    if frame is None:
        print(f"index {i}: opened but no frames")
    else:
        h, w = frame.shape[:2]
        path = f"camera_frames/cam{i}.jpg"
        cv2.imwrite(path, frame)
        print(f"index {i}: {w}x{h}, about {n/2:.1f} fps, saved {path}")
    cap.release()
