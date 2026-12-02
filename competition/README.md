# miniArm Pick-and-Place Competition

**Two teams · Three blocks each · 60 seconds · Single elimination**

![Rear view of two miniArm stations with three blocks per team](assets/competition_setup.jpg)

## Setup

- Each team uses a miniArm, a computer with the [Lab 03 GUI](../lab03_inverse_kinematics/miniarm_controlC/README.md), three cubes measuring **1⅜ in (≈35 mm) per edge**, and a cup.
- Place each miniArm on the marked robot area of its printed coordinate map, facing the arrow. Place all three blocks on the grid in front of the arm, with each block centered on its assigned X/Y location.
- Before each match, the instructor runs the [three-block layout generator](triple_cube_place_simple_x130.py) with a new seed. Give both teams the same three X/Y coordinates and have each team place its blocks on its coordinate mat. Start the timer after both stations are ready.
- Cup center: **X = 5 in (127 mm), Y = 0 in (0 mm)**. The cup bottom is at **Z = 0**. Cup height is about **5 in (127 mm)** and opening diameter about **4 in (102 mm)**.
- Coordinates are measured from the base rotation axis: **+X right, +Y forward, +Z up**, viewed from behind the arm. The supporting tabletop is Z = 0. Release blocks above the cup rim.
- Complete calibration and practice before the match. The image illustrates the setup; it is not to scale.

Run `python triple_cube_place_simple_x130.py`, enter the seed, and select **CALCULATE**. Use the X/Y values in millimeters for placement. This version limits cube-center X coordinates to **−130 to +130 mm** and checks pickup and lift reach using the arm model. `SPACING_MM = 70.0` sets the minimum center-to-center spacing. `CUBE_SIZE` affects the estimated grip height and clearance around the cup and base. The generator defaults to `CUBE_SIZE = 35.0` mm. If the actual blocks measure differently, update this setting before generating the layout. Confirm that all three locations fit on the printed grids and are reachable on both stations before starting. Use another seed if needed.

The [original layout generator](archive/triple_cube_place_simple.py) is archived for reference.

## Printable coordinate maps

- [Standard Letter version](../lab03_inverse_kinematics/maps/miniArm_test_mat_Letter.pdf)
- [School-printer version](../lab03_inverse_kinematics/maps/miniArm_test_mat_Letter_SCHOOL_PRINTER.pdf) — for printing on the school printer.

Use the maps for practice and as a coordinate grid at both competition stations. For manual entry, read block X/Y locations from the grid and enter them in the GUI; set grasp height Z separately. Automatic detection using the provided camera and sensors is also allowed. Check that the map and GUI use the same origin. Account for any offset between the printed zero and the arm’s base rotation axis when converting coordinates. Print the standard copy at **100% / Actual size**; the school copy is already enlarged for that printer. Verify **10 mm grid squares** after printing. Both stations should use the same correctly scaled map; blocks must remain within the tested reachable area.

## Match rules

1. At **Go**, the 60-second timer starts. Teams may then enter coordinates, start automatic detection, or run their pick-and-place code. Use the generated coordinates only to place the blocks before **Go**.
2. Pick up blocks **one at a time** and place them into the cup. Teams may choose the order and retry missed blocks.
3. The first team to place all three blocks in the cup wins. Otherwise, the team with more blocks in the cup at 60 seconds wins.
4. Only blocks fully inside and remaining in the cup by the deadline count. Do not touch the robot, blocks, or cup during play.
5. If both teams finish with the same positive block count, the team that reached that count sooner wins. Record the elapsed time when each team placed its last counted block. If both times are equal, a time is unavailable, or both teams score zero, reset with one block at the same relative location for each team. First to score within 60 seconds wins. Repeat if needed.

**Code modifications are allowed:** Students may freely modify or replace the GUI, control code, Arduino firmware, motion timing, grip/settling settings, and planning approach, including removing the planner or its checks. Teams are responsible for testing their changes and operating the robot safely.

**Camera and sensors (optional):** Teams may use the provided camera and sensors to locate blocks, check whether the claw reaches and aligns with a block, detect successful or missed grasps, and provide feedback to improve control or retry a pickup. Manual coordinate entry remains allowed. All teams should have access to the same provided hardware.

**AI coding assistance is allowed:** Teams may use AI tools to write, explain, debug, and improve code. Teams remain responsible for understanding, testing, and explaining their implementation.

Keep hands clear while the arm moves. Stop the match and notify the instructor if intervention is needed.

## Tournament

The instructor draws a single-elimination bracket. If needed, some teams will advance automatically to the second round without playing a first-round match. Each match winner advances; the final winner is champion.


### 13-group competition bracket

[Open the interactive bracket](https://hoanbklucky.github.io/eel4664-robotic-arm-project-miniArm/competition/bracket.html). The draw gives Groups 2, 8, and 14 first-round byes. Students can use **Refresh published results** during the tournament. If GitHub Pages is unavailable, download [bracket.html](bracket.html) and open it in a browser.

**Instructor scoring with one-click publishing**

On the scoring computer, install Python 3 and [GitHub CLI](https://cli.github.com/), then sign in once with a GitHub account that can write to this repository. From an up-to-date checkout, run:

```powershell
gh auth login --hostname github.com --web
py competition/bracket_publisher.py
```

On macOS or Linux, use `python3` in place of `py`. Keep the terminal open while scoring. The local instructor bracket opens automatically at [127.0.0.1:8765](http://127.0.0.1:8765/).

Enter the scores and times, then select **Save & Publish** on the match. The bracket makes the GitHub commit automatically. When it confirms publication, students can click **Refresh published results** on the public bracket. If a publish fails, the local draft remains available for retry. If someone else changed the scores, reload the published bracket before applying your change again.

**Manual publishing from the public bracket**

1. Select **Instructor scoring**. Enter each group's block count (0–3) and the elapsed time in seconds when it placed its last counted block. If tied scores cannot be resolved using the recorded times, select the one-block playoff winner.
2. Select **Save result**. The winner fills their slot in the next round. The final winner appears as champion. A correction that changes later matchups prompts you before clearing the affected results.
3. Select **Copy results**, then **Open GitHub results editor**. Replace the file contents with the copied JSON and commit to `main` using an account with write access. After the commit succeeds, students can click **Refresh published results** to check for the latest scores.

Drafts are saved in the scoring browser. Only results committed to [bracket-results.json](bracket-results.json) are shared with students.
