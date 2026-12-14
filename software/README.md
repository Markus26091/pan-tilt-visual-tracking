# Python tracking application

`camera_check.py` is the original source supplied after V1.0 testing, retained byte-for-byte. It uses Python, OpenCV, NumPy and pyserial.

## Run on Windows

1. Install Python 3 and create/activate a virtual environment if desired.
2. From the repository root, install dependencies: `python -m pip install -r software/requirements.txt`.
3. Connect the external 5 V servo supply, common ground, USB camera and Arduino UNO with the tested sketch. Close the Arduino Serial Monitor.
4. In a local working copy of the Python file, set `CAMERA_ID` to the USB webcam index (original: 1) and the serial port to the Arduino port (original: COM5). Keep 115200 baud. Set `log_filename` to a unique filename for the run. The original filename is `step_response_test_v2.csv` and opens in write mode; repeated runs overwrite it in the current working directory. Never run in the `data/` directory.
5. From the repository root, run `python software/camera_check.py` (or your configured local copy). Present a red target, adjust HSV trackbars as needed, and press `q` in an OpenCV window to stop and close the log.

The package names are provided, but exact dependency versions from the test PC were not captured. No camera or serial hardware test was performed during packaging. See the main README for known limitations.
