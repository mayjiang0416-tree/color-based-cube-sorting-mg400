# Engineering Notebook

**Name:** *Zengmei Jiang*


# Robot Project: Sorting cubes by their colors

## Objectives

Use the MG400 to perform pick-and-place operations, an RGB camera to identify cubes of different color, a conveyor belt to transfer the cubes.


## Implementations

### The 1st entry: 2026-12-08

Workflow: open the folder provided by the instructor(Integrated Terminal or ▷) -> set internet(robot IP: 192.168.1.6; computer IP: 192.168.1.100; subnet mask: 255.255.255.0) -> connect the robot + camera -> set three cubes' RGB ranges -> teach points -> select logic -> [run first orange cube](../config/orange1.json)

![video](..\media\pick_place_orange1.gif)

<img src="../media/orange.png" width="80%">

*Orange RGB ranges*

<img src="../media/blue.png" width="80%">

*Blue RGB ranges*

<img src="../media/black.png" width="80%">

*Black RGB ranges*


| Color | RGB Ranges |
| ------ | ------ |
| Orange | R min/max(170,210) G min/max(40,70) B min/max(10,45) |
| Blue | R min/max(0,30) G min/max(30,80) B min/max(70,120) |
| Black | R min/max(0,10) G min/max(0,10) B min/max(0,10) |



`Enable servos` Error Message -> change robot -> enable success

<img src="../media/enable_error.jpeg" width="40%">



### The 2nd entry: 2026-12-09

At first, I planned to place the blocks in six different positions to form the shape of a Christmas tree🎄I manually laid out the positions and marked the locations of the blocks with a pencil.

<img src="../media/6places.png" width="50%">

<img src="../media/manual_place.jpeg" width="50%">

Should the Christmas tree be laid flat on the paper or "stand up" like building blocks? I've learned how difficult stacking can be: 3-2-1 stacking is less practical because varying Z-heights, more complex point naming and uneven support.

I loaded the project in day one, but camera index changed, so I reconnected the camera, solved the problem. When I set up the [program](../config/6blocks.json) with six placement points, in actual operation, a blue block is placed at the location marked in orange. This is likely because the blue block meets the trigger conditions, so the robot places the blocks in order rather than in the areas specified by color.

<img src="../media/wrong place.jpeg" width="50%">

So I adjusted the teach points and the program, there are three `if` loops inside the `while` loop. In the color-sorting [program](../config/three_colors_sorting_cell.json), each color has one `place`. I abandoned the program I had previously set up with three orange places and two blue places.


<img src="../media/teach_points.png" width="80%">   


<img src="../media/orange_program.png" width="80%">

*Orange program*

<img src="../media/blue_program.png" width="80%">

*Blue program*

<img src="../media/black_program.png" width="80%">

*Black program*

![Here is the sorting](../media/sorting_three_colors.gif)

I think I might have set the `Above_Place` positions too low, even though it didn't collide with the storage box. The gripper pick-and-place cubes of different colors based on the color detection results from the camera, and this behavior has already been implemented.


`Enable servos` Error Message again.

<img src="../media/enable_error1.png" width="40%">

For this `enable` failure, I first connected via DoBotStudio Pro to check for any error logs. After confirming there were none, I disconnected. But the `enable` command still failed. So I turned off the MG400, waited about a minute, and then turned it back on, the `enable` command succeeded. Every time I stopped the program and wanted to start it again, I have to go through this process.

### The 3rd entry: 2026-12-10

I used AI to create diagrams showing lidar detection and areas.

<img src="../media/Lidar.jpeg" width="80%">

Assume the table is 1 * 1 meter, where 0.6 * 1 is the inner area and 0.4 * 1 is the outer area, and the top-left corner is the origin (0, 0). In Python, the inner area is defined as:
```python
inner_coords = [
    (0.00, 0.00),
    (0.00, 0.60),
    (1.00, 0.60),
    (1.00, 0.00),
]
```
the outer area is defined as:
```python
outer_coords = [
    (0.00, 0.60),
    (0.00, 1.00),
    (1.00, 1.00),
    (1.00, 0.60),
]
```
<img src="../media/area.jpeg" width="80%">

To prevent storage boxes from obstructing the view and to avoid triggering the inner area detection while the robot is moving, the LiDAR scanning area has been set to follow the contours of the tabletop as closely as possible and to exclude static background objects.

### The 4th entry: 2026-12-11

The conveyor belt started running automatically when powered on. 

<img src="../media/mg400_connect_conveyor.png" width="80%">

When I clicked the Conveyor output test, there was an error. So I opened the Dobotstudio Pro `I/O` -> `DO_03` to stop the conveyor belt. 

<img src="../media/conveyor_output_test_error.png" width="80%">

| Dobotstudio Pro | Output |
| ------ | ------ |
| DO4 ON | Opposite direction |
| DO4 OFF | Forward direction |

Then I tested the conveyor output in logic section.

<img src="../media/conveyor_loop.png" width="80%">

| Conveyor output | Low | High |
| ------ | ------ | ------ |
| DO3 | run | stop|
| DO4 | forward | opposite |

Cubes' teach points and loops:

<img src="../media/teach_points(conveyor trial).png" width="80%">

<img src="../media/orange_loop(conveyor trial).png" width="80%">

<img src="../media/blue_loop(conveyor trial).png" width="80%">

The [program](../config/conveyor.json) was running.

![MG400 placed cubes in different locations based on their colors](../media/conveyor.gif).

<img src="../media/position_error.jpg" width="80%">

The problem was that when the RGB camera detected the cube and conveyor had stopped, the cube was often no longer in the ROI. In the figure, the cube on the left showed its actual position, while the one on the right showed the set pick position. Therefore, even if the conveyor stoped and the MG400 moved to the pick position, the cube was no longer in the designated area.

I tried modifying the conveyor loop—for example, adjusting the wait time to 1, 1.5, and 2 seconds, and changing the value of DO3 between low and high—but I couldn't find a suitable combination of loop settings.

After troubleshooting the issue with AI, I also tried placing the block on the conveyor at different locations and times, in an attempt to find the right moment for the conveyor to stop just as the block appeared at the pick position, but that didn't work very well either.

### The 5th entry: 2026-12-16

This time changed the conveyor loop, added a wait time after the conveyor stopped, so the system had time to react. Then conveyor stopped at the camera area, and triggered MG400 to pick the cube.

<img src="../media/conveyor_logic.png" width="80%">

![pick](../media/find_pick_position.gif)

## Summary

### Experimental Conclusion

| Items | Details |
| ------ | ------ |
| Software | Python scripts |   
| Hareware | RGB camera + MG400 + conveyor |
| Purpose | use conveyor to transfer the objects, the camera detect the color then trigger the MG400 to sort different color objects |
| Main Problem | RGB ranges; conveyor delay |
| Solution | fine-tune to find appropriate ranges; change the loop logic |
| Reflection | Where is the proper place to position the lidar in the actual workspace? I need to strengthen safety awareness, and the conveyor verifications need more practice. |

### AI Assistance

Gemini gave me the images about the Lidar detection and troubleshoot some hardware issues.

## Reference

The materials provided by the teacher are in the `scripts` folder.

