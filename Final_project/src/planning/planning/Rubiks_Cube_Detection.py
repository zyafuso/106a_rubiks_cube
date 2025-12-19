# Run this code independently, not in the launch file, to create modularity.

import cv2
import numpy as np
import json
import twophase.solver as sv

HUE_TOLERANCE = 8
SAT_TOLERANCE = 40
VAL_TOLERANCE = 70

mode = 'CALIBRATE'

COLORS_TO_CALIBRATE = ['W', 'R', 'G', 'B', 'O', 'Y']
FACES_TO_SCAN = ['U', 'R', 'F', 'D', 'L', 'B']

current_color_index = 0
current_face_index = 0

calibration_data = {}
scanned_faces = {}

grid_top_left = (100, 100)
grid_square_size = 50
is_dragging = False
drag_start_pos = (0, 0)

UI_WHITE = (255, 255, 255)
UI_GREEN = (0, 255, 0)
UI_RED = (0, 0, 255)

def get_grid_points():
    points = np.zeros((3, 3), dtype=tuple)
    x_start, y_start = grid_top_left
    size = grid_square_size
    half_size = size // 2

    for i in range(3):
        for j in range(3):
            points[i, j] = (x_start + (j * size) + half_size, y_start + (i * size) + half_size)
    return points

def draw_grid(frame):
    x_start, y_start = grid_top_left
    size = grid_square_size
    points = get_grid_points()

    for i in range(3):
        for j in range(3):
            top_left = (x_start + j * size, y_start + i * size)
            bottom_right = (top_left[0] + size, top_left[1] + size)
            cv2.rectangle(frame, top_left, bottom_right, UI_GREEN, 2)
            cv2.circle(frame, points[i, j], 5, UI_RED, -1)

            if calibration_data:
                try:
                    hsv_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
                    hsv_pixel = hsv_frame[center[1], center[0]]
                    color_char = find_color(hsv_pixel)
                    cv2.putText(frame, color_char, (top_left[0] + 5, bottom_right[1] - 5),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, UI_WHITE, 2)
                except Exception:
                    pass

def draw_instructions(frame):
    global current_color_index, current_face_index
    cv2.putText(frame, "RubikTwoPhase Scanner", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, UI_WHITE, 2)

    if mode == 'CALIBRATE':
        color = COLORS_TO_CALIBRATE[current_color_index]
        cv2.putText(frame, f"CALIBRATE: {color}", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.putText(frame, f"1. Place '{color}' center in MIDDLE", (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, UI_WHITE, 1)
        cv2.putText(frame, "2. 'c': capture | 'n': next | 'v': save", (10, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.5, UI_WHITE, 1)
        cv2.putText(frame, "3. 's': START SCANNING", (10, 160), cv2.FONT_HERSHEY_SIMPLEX, 0.5, UI_GREEN, 1)

    elif mode == 'SCAN':
        face = FACES_TO_SCAN[current_face_index]
        cv2.putText(frame, f"SCAN: {face}", (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(frame, f"1. Align '{face}' center with grid", (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.5, UI_WHITE, 1)
        cv2.putText(frame, "2. 's': scan face | 'r': reset", (10, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.5, UI_WHITE, 1)
        cv2.putText(frame, "3. SPACEBAR: SOLVE", (10, 170), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

def adjust_grid(event, x, y, flags, param):
    global grid_top_left, grid_square_size, is_dragging, drag_start_pos
    if event == cv2.EVENT_LBUTTONDOWN:
        x_start, y_start = grid_top_left
        if x_start <= x <= x_start + grid_square_size*3:
            is_dragging = True
            drag_start_pos = (x - grid_top_left[0], y - grid_top_left[1])
    elif event == cv2.EVENT_MOUSEMOVE and is_dragging:
        grid_top_left = (x - drag_start_pos[0], y - drag_start_pos[1])
    elif event == cv2.EVENT_LBUTTONUP:
        is_dragging = False
    elif event == cv2.EVENT_MOUSEWHEEL:
        if flags > 0: grid_square_size += 2
        else: grid_square_size = max(10, grid_square_size - 2)

def calibrate_color(hsv_frame):
    global current_color_index, calibration_data
    color_char = COLORS_TO_CALIBRATE[current_color_index]
    center_point = get_grid_points()[1, 1]
    x, y = center_point

    try:
        sample = hsv_frame[y-5:y+5, x-5:x+5]
        h, s, v = np.mean(sample, axis=(0, 1))

        if color_char == 'W':
            min_hsv = np.array([0, 0, max(0, v - 80)])
            max_hsv = np.array([179, 80, 255])
        elif color_char == 'Y':
            min_hsv = np.array([max(0, h - HUE_TOLERANCE), max(81, s - SAT_TOLERANCE), max(0, v - VAL_TOLERANCE)])
            max_hsv = np.array([min(179, h + HUE_TOLERANCE), min(255, s + SAT_TOLERANCE), min(255, v + VAL_TOLERANCE)])
        else:
            min_hsv = np.array([max(0, h - HUE_TOLERANCE), max(0, s - SAT_TOLERANCE), max(0, v - VAL_TOLERANCE)])
            max_hsv = np.array([min(179, h + HUE_TOLERANCE), min(255, s + SAT_TOLERANCE), min(255, v + VAL_TOLERANCE)])

        calibration_data[color_char] = (min_hsv.astype(int), max_hsv.astype(int))
        print(f"Calibrated {color_char}")

    except Exception as e:
        print(f"Error sampling color: {e}")

SOLUTION_FILE = "/home/cc/ee106a/fa25/class/ee106a-aba/ros_workspaces2/106a-labs/Final_project/src/cube_solution.json"
CALIBRATION_FILE = "/home/cc/ee106a/fa25/class/ee106a-aba/ros_workspaces2/106a-labs/Final_project/src/cube_calibration.json"

def save_calibration():
    """Saves HSV ranges to a JSON file."""
    if not calibration_data:
        print("No calibration data to save.")
        return

    data = {k: (v[0].tolist(), v[1].tolist()) for k, v in calibration_data.items()}

    try:
        with open(CALIBRATION_FILE, 'w') as f:
            json.dump(data, f, indent=4)
        print(f"Calibration saved to {CALIBRATION_FILE}")
    except Exception as e:
        print(f"Error saving calibration: {e}")

def load_calibration():
    """Loads HSV ranges from JSON and converts them back to numpy arrays."""
    global calibration_data
    try:
        with open(CALIBRATION_FILE, 'r') as f:
            data = json.load(f)
            calibration_data = {k: (np.array(v[0]), np.array(v[1])) for k, v in data.items()}
            print(f"Calibration loaded from {CALIBRATION_FILE}")
            return True
    except FileNotFoundError:
        print("No calibration file found.")
        return False
    except Exception as e:
        print(f"Error loading calibration: {e}")
        return False

def save_solution(solution_list):
    """Saves the move list (tuples) to a JSON file."""
    try:
        with open(SOLUTION_FILE, 'w') as f:
            json.dump(solution_list, f, indent=4)
        print(f"Solution saved to {SOLUTION_FILE}")
    except Exception as e:
        print(f"Error saving solution: {e}")

def load_solution():
    """Loads the last saved solution from JSON."""
    try:
        with open(SOLUTION_FILE, 'r') as f:
            solution_list = json.load(f)
            solution_list = [tuple(move) for move in solution_list]

            print("\n" + "="*40)
            print(f"LOADED SOLUTION FROM FILE ({SOLUTION_FILE}):")
            print(solution_list)
            print("="*40 + "\n")
            return solution_list
    except FileNotFoundError:
        print("No solution file found.")
        return []

def find_color(hsv_pixel):
    if not calibration_data: return '?' #?
    h, s, v = hsv_pixel

    if 'W' in calibration_data:
        w_min, w_max = calibration_data['W']
        if w_min[1] <= s <= w_max[1] and w_min[2] <= v <= w_max[2]: return 'W'

    for color, (min_c, max_c) in calibration_data.items():
        if color == 'W': continue
        if min_c[0] <= h <= max_c[0] and min_c[1] <= s <= max_c[1] and min_c[2] <= v <= max_c[2]:
            return color
    return '?' #?

def scan_face(hsv_frame):
    global current_face_index, scanned_faces
    face_char = FACES_TO_SCAN[current_face_index]
    face_colors = []
    points = get_grid_points()

    for i in range(3):
        row_colors = []

        for j in range(3):
            try:

                color = find_color(hsv_frame[points[i,j][1], points[i,j][0]])
                row_colors.append(color)
            except:
                row_colors.append('R') #?

        row_colors = row_colors[::-1]

        face_colors.extend(row_colors)

    scanned_faces[face_char] = face_colors
    print(f"Scanned {face_char}: {face_colors}")
    current_face_index = (current_face_index + 1) % len(FACES_TO_SCAN)

def get_moves_list(rubik_two_phase_str):

    if rubik_two_phase_str.startswith('Error'):
        print(f"SOLVER FAILED: {rubik_two_phase_str}")
        return []

    clean_str = rubik_two_phase_str.split('(')[0].strip()
    moves = clean_str.split()

    formatted_moves = []

    for m in moves:
        face = m[0]
        power = m[1]

        degrees = 0
        if power == '1':
            degrees = 90
        elif power == '2':
            degrees = 180
        elif power == '3':
            degrees = -90

        formatted_moves.append((face, degrees))

    return formatted_moves

def solve_cube_algorithm():
    print("\nSOLVING")
    required = ['U', 'R', 'F', 'D', 'L', 'B']

    for f in required:
        if f not in scanned_faces:
            print(f"Missing face {f}")
            return

    color_map = {}
    try:
        for face in required:
            center_color = scanned_faces[face][4]
            color_map[center_color] = face
    except Exception as e:
        print(f"Error creating color map: {e}")
        return

    solve_string = ""
    try:
        for face in required:
            for color in scanned_faces[face]:
                solve_string += color_map[color]
    except KeyError as e:
        print(f"Error: Scanned color {e} not found in centers. Check calibration.")
        return

    print(f"Cube String: {solve_string}")

    try:
        raw_solution = sv.solve(solve_string, 20, 2)

        if "Error" in raw_solution:
            print(f"SOLVER FAILED: {raw_solution}")
            return

        solution_list = get_moves_list(raw_solution)

        print("\n" + "="*40)
        print("SOLUTION FOUND:")
        print(solution_list)
        print("="*40 + "\n")

        save_solution(solution_list)
        return solution_list

    except Exception as e:
        print(f"Solver Exception: {e}")

def save_calibration():
    if not calibration_data: return
    data = {k: (v[0].tolist(), v[1].tolist()) for k, v in calibration_data.items()}
    with open('cube_calibration.json', 'w') as f: json.dump(data, f)
    print("Saved.")

def load_calibration():
    global calibration_data
    try:
        with open('cube_calibration.json', 'r') as f:
            data = json.load(f)
            calibration_data = {k: (np.array(v[0]), np.array(v[1])) for k, v in data.items()}
            print("Loaded.")
    except: print("No file.")

def main():
    global mode, current_color_index
    cap = cv2.VideoCapture(0)
    cv2.namedWindow('Scanner')
    cv2.setMouseCallback('Scanner', adjust_grid)

    while True:
        ret, frame = cap.read()
        if not ret: break
        frame = cv2.flip(frame, 1)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        display = frame.copy()
        draw_grid(display)
        draw_instructions(display)
        cv2.imshow('Scanner', display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'): break
        if mode == 'CALIBRATE':
            if key == ord('c'): calibrate_color(hsv)
            elif key == ord('n'): current_color_index = (current_color_index+1)%6
            elif key == ord('v'): save_calibration()
            elif key == ord('l'): load_calibration()
            elif key == ord('s') and len(calibration_data)==6: mode = 'SCAN'
        elif mode == 'SCAN':
            if key == ord('s'): scan_face(hsv)
            elif key == ord(' '): solve_cube_algorithm()
            elif key == ord('r'):
                scanned_faces.clear()
                print("Reset")

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
