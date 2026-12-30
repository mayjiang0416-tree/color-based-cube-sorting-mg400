# MG400 Vision Sorting Cell

The application uses a USB RGB camera and a Dobot MG400 to pick parts from taught positions. It supports two conveyor outputs and optional RPLIDAR A1 zone monitoring.

## Run

From this folder, use Python 3.11 or newer with Tkinter available.

```powershell
python -m pip install "opencv-python-headless>=4.10" "numpy>=1.26" "Pillow>=10.1"
python main.py
```

## Configure the station

1. Connect the MG400. The app requires **User Frame 0** and **Tool Frame 0** at connection and at program start. If it reports a different frame, select both frames in DobotStudio Pro and reconnect. On **Teach points**, record the positions your task needs and apply the relevant speed and gripper settings.
2. If your task uses camera signals, start the USB camera. On **Camera and signals**, freeze the image and draw a monitoring area. Give it a unique signal name, set its RGB limits and minimum matching pixels, and click **Add drawn area**. Add up to eight areas. Return to live view and check that each signal follows the part in its area.
3. On **Teach points**, use the conveyor output controls with the robot enabled and idle. Start with a test load, confirm the MG400 readback, and verify the installed controller's signal levels. Confirm the belt is stationary before changing direction.

If the live preview and saved monitoring areas use different camera indices or resolutions, the warning shows both profiles. Match the saved profile to use those areas. Projects without monitoring areas accept the connected camera and its resolution automatically.

| Output | Function |
| --- | --- |
| DO1 | Vacuum |
| DO2 | Pressure |
| DO3 · Conveyor CTL A | Run/Stop |
| DO4 · Conveyor CTL B | Direction |

## Build and run a program

- On **Logic**, design your own task by adding moves, digital outputs, or waits in the order you want. Actions can run directly or inside a loop. Use an **If** block when an action depends on a condition. A program without camera conditions can run with the camera off and no monitoring areas.
- For a camera-triggered pick, click **Add pick and place**. Choose a camera signal and four taught points for pickup, placement, and their approaches. The editor adds an editable `If signal = 1` block with movement, vacuum, release, and wait rows.
- Add one route for each signal. For example, assign `RedAtPick` to a red bin and `BlueAtPick` to a blue bin. Test each signal separately. If both signals are 1 in the same pass, the routes run one after the other in Logic order. **Check program** shows each condition against the current signals without running the routes.
- You can also build If blocks manually or use the LiDAR state to set the speed or end the program. For example, set **Warning** to **50%** of base speed and **Safe** to **100%**. The chosen speed applies to the next move.
- **Start program** runs one pass. Use **Repeat** for a fixed number of repetitions or wrap the program in **While** and **EndWhile** to repeat while a condition holds. Programs with camera conditions get a fresh camera snapshot for each pass. **Finish pass** ends the run at the next pass boundary.
- Keep the station's physical safeguards and E-stop in service. Use the conveyor controller's verified stop control to stop the belt.
- Use **Save project** to keep the camera areas, taught points, and program. Session logs are written to `logs/`.

## Optional LiDAR monitoring

For a camera-only run, leave LiDAR off and use camera conditions in **Logic**. You can keep `zones.py` as the starter template.

To use zone conditions or enable zone monitoring during a run, install the LiDAR driver in the project environment.

```powershell
python -m pip install rplidar-roboticia==0.9.5 pyserial==3.5
```

In `zones.py`, implement `define_zones()` with measured Danger and Warning boundaries in metres from the sensor origin. Return two nested polygons as ordered `(x, y)` vertices, enter the serial port on **LiDAR zones**, and click **Start LiDAR**. Restart LiDAR after editing the boundaries.

Programs with LiDAR zone conditions require a fresh scan at start. With LiDAR running, Danger or loss of scans requests the MG400 process stop even when the program only uses camera conditions. To switch to camera-only operation, end the run, click **Stop LiDAR**, and start a program that uses camera conditions without zone conditions.
