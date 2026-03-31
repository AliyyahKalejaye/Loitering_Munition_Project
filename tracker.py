import cv2
import time
from pymavlink import mavutil

# ======================================
# CONFIGURATION
# ======================================
CAMERA_INDEX = 1
MAVLINK_UDP = "udp:172.25.0.1:14551"

TAKEOFF_ALT = 5.0

# Deadbands
PIXEL_DEADBAND = 5          # pixels
DISTANCE_DEADBAND = 1.0     # meters

# Velocity gains (tunable)
VY_GAIN = 0.001             # lateral correction gain
VZ_GAIN = 0.001             # vertical correction gain
VX_GAIN = 0.5               # forward speed gain

# Velocity limits
MAX_VEL = 0.5               # m/s

# Ultrasonic update rate
ULTRASONIC_RATE = 0.1       # 10 Hz (0.1s)

# ======================================
# GLOBALS
# ======================================
drawing = False
ix, iy = -1, -1
roi_box = None
tracker = None
roi_selected = False
frame = None

# ======================================
# ULTRASONIC SENSOR (PLACEHOLDER)
# Replace with actual sensor reading later
# ======================================
def get_distance():
    """
    Simulated ultrasonic distance reading (meters).
    Replace with real sensor logic later.
    """
    return 2.0  # Assume constant 2m for SITL testing


# ======================================
# CONNECT TO SITL
# ======================================
print("[INFO] Connecting to SITL...")
master = mavutil.mavlink_connection(MAVLINK_UDP)
master.wait_heartbeat()
print("[INFO] Connected")

# ======================================
# SET GUIDED MODE
# ======================================
mode_id = master.mode_mapping()['GUIDED']
master.mav.set_mode_send(
    master.target_system,
    mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
    mode_id
)
time.sleep(1)

# ======================================
# ARM
# ======================================
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
    0, 1, 0, 0, 0, 0, 0, 0
)
time.sleep(2)
print("[INFO] Armed")

# ======================================
# TAKEOFF
# ======================================
master.mav.command_long_send(
    master.target_system,
    master.target_component,
    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
    0, 0, 0, 0, 0, 0, 0, TAKEOFF_ALT
)
print(f"[INFO] Taking off to {TAKEOFF_ALT} m")

# Wait until altitude reached
while True:
    msg = master.recv_match(type='GLOBAL_POSITION_INT', blocking=True)
    alt = msg.relative_alt / 1000.0
    if alt >= TAKEOFF_ALT - 0.3:
        print(f"[INFO] Reached {alt:.1f} m")
        break

start_time = time.time()

# ======================================
# ROI MOUSE CALLBACK
# ======================================
def draw_roi(event, x, y, flags, param):
    global ix, iy, drawing, roi_box, tracker, roi_selected, frame

    if event == cv2.EVENT_LBUTTONDOWN:
        drawing = True
        ix, iy = x, y

    elif event == cv2.EVENT_MOUSEMOVE and drawing:
        roi_box = (ix, iy, x - ix, y - iy)

    elif event == cv2.EVENT_LBUTTONUP:
        drawing = False
        roi_box = (ix, iy, x - ix, y - iy)

        if roi_box[2] > 0 and roi_box[3] > 0:
            if hasattr(cv2, "legacy"):
                tracker = cv2.legacy.TrackerMOSSE_create()
            else:
                tracker = cv2.TrackerMOSSE_create()

            tracker.init(frame, roi_box)
            roi_selected = True
            print("[INFO] ROI selected. Tracking started.")

# ======================================
# CAMERA INIT
# ======================================
cap = cv2.VideoCapture(CAMERA_INDEX)
if not cap.isOpened():
    raise RuntimeError("Camera not found")

cv2.namedWindow("Live Feed")
cv2.setMouseCallback("Live Feed", draw_roi)

print("[INFO] Drag to select ROI. ESC to exit.")

# ======================================
# MAIN LOOP
# ======================================
last_ultrasonic_time = time.time()

while True:
    ret, frame = cap.read()
    if not ret:
        continue

    display = frame.copy()

    # Draw ROI while selecting
    if drawing and roi_box is not None:
        x, y, w, h = roi_box
        cv2.rectangle(display, (x, y), (x+w, y+h), (255, 0, 0), 2)

    # ======================================
    # TRACKING LOGIC
    # ======================================
    if roi_selected and tracker is not None:
        success, box = tracker.update(frame)

        if success:
            x, y, w, h = [int(v) for v in box]
            cv2.rectangle(display, (x, y), (x+w, y+h), (0, 255, 0), 2)

            # P1: Object center
            x1 = x + w // 2
            y1 = y + h // 2
            cv2.circle(display, (x1, y1), 5, (0, 0, 255), -1)

            # P2: Frame center
            x2 = frame.shape[1] // 2
            y2 = frame.shape[0] // 2
            cv2.circle(display, (x2, y2), 5, (255, 0, 0), -1)

            # ============================
            # POSITION ERROR WITH DEADBAND
            # ============================
            err_x = x1 - x2
            err_y = y1 - y2

            if abs(err_x) < PIXEL_DEADBAND:
                err_x = 0
            if abs(err_y) < PIXEL_DEADBAND:
                err_y = 0

            # ============================
            # VELOCITY CONTROL
            # ============================

            # Vx from ultrasonic (forward/back distance)
            if time.time() - last_ultrasonic_time > ULTRASONIC_RATE:
                distance = get_distance()
                last_ultrasonic_time = time.time()

            if abs(distance - DISTANCE_DEADBAND) < DISTANCE_DEADBAND:
                vx = 0
            else:
                vx = VX_GAIN * (distance - DISTANCE_DEADBAND)

            # Vy lateral correction
            vy = -VY_GAIN * err_x

            # Vz vertical correction
            vz = -VZ_GAIN * err_y

            # Clamp velocities
            vx = max(min(vx, MAX_VEL), -MAX_VEL)
            vy = max(min(vy, MAX_VEL), -MAX_VEL)
            vz = max(min(vz, MAX_VEL), -MAX_VEL)

        else:
            # Target lost → Loiter (zero velocity)
            vx, vy, vz = 0, 0, 0
            print("[INFO] Target lost → Loitering")

        # ============================
        # SEND MAVLINK VELOCITY COMMAND
        # ============================
        time_boot_ms = int((time.time() - start_time) * 1000)
        master.mav.set_position_target_local_ned_send(
            time_boot_ms,
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111000111,
            0, 0, 0,
            float(vx), float(vy), float(vz),
            0, 0, 0,
            0, 0
        )

    cv2.imshow("Live Feed", display)
    key = cv2.waitKey(1) & 0xFF
    if key == 27:
        break

cap.release()
cv2.destroyAllWindows()
print("[INFO] Shutdown complete.")