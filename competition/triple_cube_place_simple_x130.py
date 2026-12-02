"""triple_cube_place_simple_x130.py - 3 reachable cube spots, all on the table at once,
with every cube centre kept within X = -130..+130 mm (X_LIMIT below).

SIMPLE version: one file, no other project files and no calibration needed.
Type YOUR arm's measurements in the SETTINGS block below, then run:

    python triple_cube_place_simple_x130.py

Enter a seed and press CALCULATE. Same seed + same settings = same layout.

What it checks (a quick geometric model of the arm, not the real controller):
  * every cube is in front of the base, clear of the base and the cup, and at
    least SPACING_MM from every other cube;
  * the claw can reach each cube (grip point = cube centre) and the point
    LIFT_MM above it, with all joints inside the angle limits below and the
    elbow and wrist above the table;
  * the cup release point is reachable.
It does NOT check servo calibration, smooth paths, or whether the arm brushes
the other cubes on the way - use triple_cube_place_calibrated.py for that.
Needs only Python 3 (tkinter is included with the standard Windows/Mac installer).
"""
import math
import random
import tkinter as tk

# =============================================================================
# SETTINGS - edit for your arm (mm and degrees)
# World frame: X right, Y forward, Z up, origin on the table under the base axis.
# =============================================================================
H = 120.0          # table surface to the shoulder (S4) shaft centre
L1 = 56.5          # shoulder shaft to elbow shaft
L2 = 61.5          # elbow shaft to wrist shaft
L3 = 100.0         # wrist shaft to the grip point (middle of the claw fingers), along the claw
L3_OFFSET = 10.0   # grip point sideways from the claw line (+ = claw's top side); 0 if none

# Joint angle limits (DH angles, degrees). If your calibration can't reach the
# full range (e.g. base only to 153), narrow these. Shoulder: 0 = horizontal
# forward, 90 = upright. Elbow/wrist: 0 = straight, negative = bends forward/down.
BASE_LIMITS = (0.0, 180.0)      # 0 = pointing right (+X), 90 = forward, 180 = left
SHOULDER_LIMITS = (0.0, 180.0)
ELBOW_LIMITS = (-90.0, 90.0)
WRIST_LIMITS = (-90.0, 90.0)

DEFAULT_SEED = 42
NUM_CUBES = 3
CUBE_SIZE = 35.0           # cube edge length
SPACING_MM = 70.0          # minimum distance between ANY two cubes, centre to centre
LIFT_MM = 40.0             # the claw must also reach this far above each cube

CUP_X, CUP_Y = 125.0, 0.0  # cup centre on the table
CUP_RIM_Z = 125.0          # height of the cup rim
CUP_DIAMETER = 101.6       # cup opening diameter
CUP_CLEARANCE = 10.0       # extra gap between the cup wall and a cube
RELEASE_ABOVE_RIM = 40.0   # grip point height above the rim when releasing

BASE_RADIUS = 55.0         # keep cubes outside this circle around the base axis
FLOOR_MARGIN = 10.0        # elbow and wrist shafts must stay this far above the table

X_LIMIT = 130.0            # cube centres stay within -X_LIMIT..+X_LIMIT
SEARCH_X = (-X_LIMIT, X_LIMIT)  # random cube centres are drawn from this box
SEARCH_Y = (0.0, 220.0)
GRID_MM = 5                # X and Y are multiples of this
MAX_TRIES = 3000           # random candidates before giving up
# =============================================================================

CUBE_R = CUBE_SIZE / math.sqrt(2)          # cube footprint radius (any rotation)
GRIP_Z = CUBE_SIZE / 2                     # grip at the cube centre
TOOL = math.hypot(L3, L3_OFFSET)           # wrist shaft -> grip point, straight line
TILT = math.degrees(math.atan2(L3_OFFSET, L3))


def within(value, limits):
    return limits[0] - 1e-9 <= value <= limits[1] + 1e-9


def arm_solution(x, y, z):
    """Joint angles [base, shoulder, elbow, wrist] (deg) reaching grip point x,y,z, or None.

    Tries claw pitches from pointing straight down to level, both elbow branches.
    """
    r, base = math.hypot(x, y), math.degrees(math.atan2(y, x))
    if not within(base, BASE_LIMITS):
        return None
    for pitch in range(-90, 1, 2):                       # claw direction, deg from level
        line = math.radians(pitch + TILT)                # wrist -> grip point direction
        wr, wz = r - TOOL * math.cos(line), z - TOOL * math.sin(line)
        dx, dz = wr, wz - H
        d = math.hypot(dx, dz)
        if d > L1 + L2 or d < abs(L1 - L2) or wz < FLOOR_MARGIN:
            continue
        c = max(-1.0, min(1.0, (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)))
        for e in (-math.acos(c), math.acos(c)):
            s = math.atan2(dz, dx) - math.atan2(L2 * math.sin(e), L1 + L2 * math.cos(e))
            sd, ed = math.degrees(s), math.degrees(e)
            wd = pitch - sd - ed
            if not (within(sd, SHOULDER_LIMITS) and within(ed, ELBOW_LIMITS)
                    and within(wd, WRIST_LIMITS)):
                continue
            if H + L1 * math.sin(s) < FLOOR_MARGIN:      # elbow above the table
                continue
            return [base, sd, ed, wd]
    return None


def table_ok(x, y, chosen):
    if abs(x) > X_LIMIT:                                             # inside the X limit
        return False
    if y - CUBE_R <= 0:                                              # in front of the base
        return False
    if math.hypot(x, y) < BASE_RADIUS + CUBE_R:                      # clear of the base
        return False
    if math.hypot(x - CUP_X, y - CUP_Y) < CUP_DIAMETER / 2 + CUP_CLEARANCE + CUBE_R:
        return False                                                 # clear of the cup
    return all(math.hypot(x - cx, y - cy) >= SPACING_MM for cx, cy, _ in chosen)


def generate(seed):
    release = (CUP_X, CUP_Y, CUP_RIM_Z + RELEASE_ABOVE_RIM)
    if arm_solution(*release) is None:
        raise ValueError(f'The cup release point {release} is out of reach for these '
                         'link lengths. Move the cup or check the settings.')
    rng = random.Random(seed)
    chosen = []
    for _ in range(MAX_TRIES):
        x = GRID_MM * round(rng.uniform(*SEARCH_X) / GRID_MM)
        y = GRID_MM * round(rng.uniform(*SEARCH_Y) / GRID_MM)
        if not table_ok(x, y, chosen):
            continue
        if arm_solution(x, y, GRIP_Z) and arm_solution(x, y, GRIP_Z + LIFT_MM):
            chosen.append((x, y, GRIP_Z))
            if len(chosen) == NUM_CUBES:
                return chosen
    raise ValueError(f'Only {len(chosen)} of {NUM_CUBES} spots found. Try another seed, '
                     'a smaller SPACING_MM, or check the link lengths.')


class App:
    def __init__(self, root):
        root.title(f'Triple cube place (simple, X within +/-{X_LIMIT:g})')
        root.minsize(520, 330)
        top = tk.Frame(root); top.pack(fill='x', padx=8, pady=8)
        tk.Label(top, text='Seed', font=('Segoe UI', 11)).pack(side='left')
        self.seed = tk.Entry(top, width=10, font=('Segoe UI', 11))
        self.seed.insert(0, str(DEFAULT_SEED)); self.seed.pack(side='left', padx=8)
        self.seed.bind('<Return>', lambda _e: self.calculate())
        tk.Label(top, text=f'{NUM_CUBES} cubes on the table at once', fg='#555').pack(side='left', padx=12)
        tk.Button(root, text='CALCULATE', width=28, height=2,
                  command=self.calculate).pack(pady=6)
        self.status = tk.StringVar()
        tk.Label(root, textvariable=self.status, fg='#555', wraplength=500).pack()
        self.out = tk.Text(root, height=8, font=('Consolas', 11), relief='solid', bd=2)
        self.out.pack(fill='both', expand=True, padx=8, pady=8)
        self.out.config(state='disabled')

    def show(self, text):
        self.out.config(state='normal'); self.out.delete('1.0', 'end')
        self.out.insert('1.0', text); self.out.config(state='disabled')

    def calculate(self):
        text = self.seed.get().strip()
        try:
            seed = int(text)
        except ValueError:
            self.status.set(''); self.show('Error: enter a seed (any whole number).'); return
        try:
            spots = generate(seed)
        except ValueError as e:
            self.status.set(''); self.show('Error: ' + str(e)); return
        self.show('\n'.join(f'Cube {i}: [{x:4.0f}, {y:4.0f}, {z:5.1f}] xyz'
                            for i, (x, y, z) in enumerate(spots, 1)))
        self.status.set(f'Seed {seed}: reach check only (simple model). Z = grip point (cube centre).')


if __name__ == '__main__':
    root = tk.Tk()
    App(root)
    root.mainloop()
