# System OpenCV for the YOLO venv

`cv2.cpython-313-aarch64-linux-gnu.so` here is a link to the apt OpenCV 4.10 (`python3-opencv`). `pi/tools/vpython`
puts this folder first on `PYTHONPATH`, so the YOLO venv (`~/venvs/yolo`) imports OpenCV 4.10 instead of the
OpenCV 5.0 that pip installed with ultralytics.

Why: the AprilTag detector (`cv2.aruco`) takes about 7 ms a frame in 4.10 and 59 ms in 5.0 on its own, 218 ms
when it runs right after NCNN (stage 08, 2026-10-23). With 4.10, YOLO plus tags is about 63 ms a frame, inside
10 fps. ultralytics runs unchanged on 4.10. Nothing in the venv was changed; delete this folder and `vpython`
to undo.
