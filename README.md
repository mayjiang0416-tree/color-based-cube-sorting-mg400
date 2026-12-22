# Color-Based Cube Sorting with Dobot MG400

## 1. Project Overview

This project focuses on developing an automated color-based cube sorting system using a **Dobot MG400 robot arm, an RGB camera, and a conveyor belt**.

The RGB camera identifies cubes according to their colors. The conveyor belt transfers the cubes to the picking area, where the MG400 performs pick-and-place operations and sorts them into designated locations.

**Main sorting demonstration:**

![Three-color sorting demonstration](media/sorting_three_colors.gif)

![MG400 placed cubes in different locations based on their colors](media/conveyor.gif)

## 2. Hardware & Software

| Hardware | Function | Application in This Project |
| --- | --- | --- |
| Dobot MG400 | Robotic arm | Performs cube picking and placement. |
| RGB Camera | Color detection | Identifies orange, blue, and black cubes. |
| Conveyor Belt | Object transportation | Transfers cubes towards the camera detection and robot picking area. |
| Vacuum Suction Cup | Object picking | Picks up and releases the cubes. |
| Computer | Programming and control | Runs Python scripts and communicates with the robot and other devices. |

**Software and development tools:**

- Python
- DobotStudio Pro
- Scripts provided by the instructor

## 3. Repository Structure

The repository is organized into four main folders:

| Folder | Contents | Purpose |
| --- | --- | --- |
| `config/` | `.json` configuration files | Stores robot programs, teach points, and sorting logic configurations. |
| `docs/` | Engineering Notebook `.md` | Records daily experiments, implementation processes, problems, solutions, and reflections. |
| `media/` | Photos, videos, screenshots, and `.gif` files | Stores visual documentation and demonstrations of the project. |
| `scripts/` | Instructor-provided Python files `.py` | Contains the original scripts used for robot, camera, and system operations. |


## 4. System Workflow

The main sorting process consists of the following steps:

1. **Object Transportation:** The conveyor belt transfers a cube towards the detection area.
2. **Color Detection:** The RGB camera identifies the cube's color.
3. **Conveyor Control:** The conveyor stops to allow the robot to pick the cube.
4. **Robot Picking:** The MG400 moves to the designated picking position and picks up the cube.
5. **Color-Based Sorting:** The robot places the cube at the corresponding location according to the detected color.
6. **Repeat:** The process continues with the next cube.

**Workflow:**

`Conveyor → RGB Camera → Color Detection → Conveyor Stop → MG400 Picking → Color-Based Placement`

## 5. Implementation Process

### Stage 1: Initial Robot and Camera Setup (December 8, 2026)

**Objective:** Establish communication between the robot and camera and test the initial pick-and-place operation.

**Implementation:**
- Connected the computer, MG400 robot, and RGB camera.
- Configured the network settings for communication.
- Set RGB threshold ranges for orange, blue, and black cubes.
- Taught the robot picking and placement positions.
- Tested the initial orange cube pick-and-place operation.

**RGB Threshold Settings:**

| Color | R (Min–Max) | G (Min–Max) | B (Min–Max) |
| --- | --- | --- | --- |
| Orange | 170–210 | 40–70 | 10–45 |
| Blue | 0–30 | 30–80 | 70–120 |
| Black | 0–10 | 0–10 | 0–10 |

These values were experimentally adjusted and may vary depending on lighting conditions and camera settings.

**Color Detection Screenshots:**

![Orange RGB settings](media/orange.png)

![Blue RGB settings](media/blue.png)

![Black RGB settings](media/black.png)

**Challenges and Solutions:**

- **Problem:** The `Enable servos` command initially failed.
- **Solution:** Rechecked the robot connection and selected the robot again.
- **Result:** Servo enabling succeeded, and the initial orange cube pick-and-place test was completed.

### Stage 2: Three-Color Sorting Logic (December 9, 2026)

**Objective:** Develop a sorting program with different placement positions for each cube color.

**Implementation:**
- Initially designed six placement positions to form a Christmas tree.
- Manually marked the intended placement positions.
- Developed a program with separate color conditions inside a `while` loop.
- Assigned one placement position to each color.
- Tested the sorting operation with orange, blue, and black cubes.

**Placement Design:**

![Six placement positions](media/6places.png)

**Challenges and Solutions:**

- **Problem:** During the initial six-position test, a blue cube was placed at the position marked for orange.
- **Analysis:** The sorting trigger conditions and placement logic needed to be reviewed.
- **Solution:** Simplified the program by using three separate `if` conditions inside the `while` loop, with one placement position for each color.
- **Additional adjustment:** Reviewed the robot teach points and approach heights.
- **Result:** The robot successfully identified and sorted cubes according to the camera's color detection results.

**Sorting Program Logic:**

![Orange program](media/orange_program.png)

![Blue program](media/blue_program.png)

![Black program](media/black_program.png)


### Stage 3: LiDAR Workspace Assumption (December 10, 2026)

**Objective:** Explore how to define detection areas around the robot's working table.

**Implementation:**
- Used AI to generate LiDAR detection and workspace illustrations.
- Assumed a working table measuring 1 × 1 metre.
- Divided the table into an inner area (0.6 × 1 metre) and an outer area (0.4 × 1 metre).
- Defined the top-left corner as the coordinate origin (0, 0).
- Created Python coordinate lists to represent the two areas.

**Workspace Diagram:**

![LiDAR detection areas](media/Lidar.jpeg)

**Area Definition:**

![Inner and outer workspace](media/area.jpeg)

**Challenges and Solutions:**

- **Challenge:** Static objects, such as storage boxes, could obstruct the detection area.
- **Solution:** Planned the scanning area to follow the tabletop boundaries and exclude static background objects.

*This was a preliminary workspace assumption and was not integrated into the final color-sorting workflow.*

### Stage 4: Conveyor Belt Integration (December 11&16, 2026)

**Objective:** Integrate conveyor movement with camera detection and robot picking.

**Implementation:**
- Connected the conveyor belt to the robot control system.
- Tested conveyor operation through digital outputs.
- Used DobotStudio Pro to inspect and control the digital outputs.
- Added conveyor control logic to the robot program.
- Tested cube transportation and sorting with the conveyor belt.

**Digital Output Settings:**

| Digital Output | Low | High |
| --- | --- | --- |
| DO3 | Conveyor running | Conveyor stopped |
| DO4 | Forward direction | Opposite direction |

These are the output behaviors observed during the experiment.


**Challenges and Solutions:**

- **Problem:** The conveyor started running automatically when powered on.
- **Solution:** Used the digital output controls in DobotStudio Pro to stop the conveyor and inspect its output behavior.
- **Problem:** After the camera detected a cube and the conveyor stopped, the cube was sometimes no longer within the designated region of interest (ROI).
- **Analysis:** The cube's actual position had shifted away from the robot's taught picking position.
- **Attempts:** Tested different waiting periods, including 1, 1.5, and 2 seconds, and adjusted DO3 states and conveyor loop settings.
- **Result:** The initial conveyor integration worked, but the timing and picking position were not yet sufficiently reliable.


**Picking Position Problem:**

![Position error](media/position_error.jpg)

**Change Conveyor Control Logic:**

![Conveyor control logic](media/conveyor_logic.png)

**Picking Position Test:**

![Final picking position test](media/find_pick_position.gif)


## 6. Experimental Results

The project achieved the following results:

- Successfully connected the MG400 robot and RGB camera.
- Identified three different cube colors using adjusted RGB ranges.
- Implemented color-based pick-and-place operations.
- Developed separate sorting logic and placement positions for orange, blue, and black cubes.
- Integrated conveyor belt movement into the robot sorting process.
- Improved the coordination between conveyor stopping and robot picking by modifying the control loop.

The main achievement was the integration of **color detection, conveyor control, and robotic pick-and-place operations** into one sorting workflow.

## 7. Challenges and Future Improvements

This project demonstrated robotic automation requires coordination between hardware, software, object detection, and motion control.

Possible future improvements include:

- **Color Detection:** Improve recognition reliability under different lighting conditions.
- **Position Accuracy:** Improve the consistency of cube positioning before picking.
- **Conveyor Control:** Investigate more reliable synchronization between camera detection and conveyor movement.
- **Robot Motion:** Optimize approach and retreat heights to reduce collision risks.
- **LiDAR Integration:** Investigate suitable LiDAR mounting positions and integrate workspace monitoring into the actual system.
- **System Reliability:** Improve the robot's restarting and servo-enabling procedures.
- **Safety:** Strengthen awareness of robot operating zones, collision risks, and equipment safety.



