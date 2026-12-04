"""
this simulation is only made to detect the end effektor position and it does not force it to stay inside the reachable region
"""

import math
import pygame

# -----------------------------
# Robot dimensions
# -----------------------------
L0x = 14.0
L0z = 36.0
L1  = 120.0
L2  = 120.0
L3  = 100.0

# phi toggle values
PHI_VALUES = [0.0, -math.pi / 4.0, -math.pi / 2.0]
phi_index = 1
phi = PHI_VALUES[phi_index]

# -----------------------------
# Window / drawing settings
# -----------------------------
W, H = 1400, 800
VIEW_H = 560
INFO_Y = VIEW_H + 15

SCALE = 2.5 / 3.0

WHITE  = (245, 245, 245)
BLACK  = (25, 25, 25)
GRAY   = (160, 160, 160)
LIGHT_GRAY = (205, 205, 205)
RED    = (220, 60, 60)
BLUE   = (70, 120, 220)
GREEN  = (60, 170, 90)
ORANGE = (255, 140, 0)
PURPLE = (150, 90, 200)

TOP_CENTER  = (W // 4, VIEW_H // 2)
SIDE_CENTER = (3 * W // 4, VIEW_H // 2)


# -----------------------------
# IK
# returns:
#   (th1, th2, th3, th4, reachable)
# D is clamped, but we still report reachable/unreachable
# -----------------------------
def solve_ik(px, py, pz, phi, elbow_up=False):
    th1 = math.atan2(py, px)

    rho = math.sqrt(px * px + py * py)

    rw = (rho - L0x) - L3 * math.cos(phi)
    zw = (pz  - L0z) - L3 * math.sin(phi)

    num = rw * rw + zw * zw - L1 * L1 - L2 * L2
    den = 2.0 * L1 * L2

    if abs(den) < 1e-9:
        return None

    D_raw = num / den
    reachable = (-1.0 <= D_raw <= 1.0)

    D = max(-1.0, min(1.0, D_raw))

    s3 = math.sqrt(max(0.0, 1.0 - D * D))

    if elbow_up:
        th3 = math.atan2(-s3, D)
    else:
        th3 = math.atan2(s3, D)

    th2 = math.atan2(zw, rw) - math.atan2(L2 * math.sin(th3), L1 + L2 * math.cos(th3))
    th4 = phi - th2 - th3

    return th1, th2, th3, th4, reachable


# -----------------------------
# FK
# -----------------------------
def forward_kinematics(th1, th2, th3, th4):
    a23 = th2 + th3
    a234 = th2 + th3 + th4

    p0_rz = (0.0, 0.0)
    p1_rz = (L0x, L0z)

    p2_rz = (
        L0x + L1 * math.cos(th2),
        L0z + L1 * math.sin(th2)
    )

    p3_rz = (
        p2_rz[0] + L2 * math.cos(a23),
        p2_rz[1] + L2 * math.sin(a23)
    )

    p4_rz = (
        p3_rz[0] + L3 * math.cos(a234),
        p3_rz[1] + L3 * math.sin(a234)
    )

    rz_points = [p0_rz, p1_rz, p2_rz, p3_rz, p4_rz]

    xyz_points = []
    for r, z in rz_points:
        x = r * math.cos(th1)
        y = r * math.sin(th1)
        xyz_points.append((x, y, z))

    return rz_points, xyz_points


# -----------------------------
# Convert between wrist and end-effector
# -----------------------------
def wrist_to_ee(wx, wy, wz, phi):
    th1 = math.atan2(wy, wx)
    px = wx + L3 * math.cos(phi) * math.cos(th1)
    py = wy + L3 * math.cos(phi) * math.sin(th1)
    pz = wz + L3 * math.sin(phi)
    return px, py, pz

def ee_to_wrist(px, py, pz, phi):
    th1 = math.atan2(py, px)
    wx = px - L3 * math.cos(phi) * math.cos(th1)
    wy = py - L3 * math.cos(phi) * math.sin(th1)
    wz = pz - L3 * math.sin(phi)
    return wx, wy, wz


# -----------------------------
# Default starting pose
# theta1 = 90 deg
# theta2 = 90 deg
# theta3 = 0 deg
# theta4 = phi
# -----------------------------
def default_pose(phi):
    t1_init = math.radians(90.0)
    t2_init = math.radians(90.0)
    t3_init = math.radians(0.0)
    t4_init = phi
    return t1_init, t2_init, t3_init, t4_init

t1_init, t2_init, t3_init, t4_init = default_pose(phi)
rz_init, xyz_init = forward_kinematics(t1_init, t2_init, t3_init, t4_init)
px, py, pz = xyz_init[-1]

control_mode = "ee"


# -----------------------------
# Pygame setup
# -----------------------------
pygame.init()
screen = pygame.display.set_mode((W, H))
pygame.display.set_caption("Robot Arm IK Simulator")

clock = pygame.time.Clock()
font = pygame.font.SysFont(None, 28)
small_font = pygame.font.SysFont(None, 24)


# -----------------------------
# Drawing helpers
# -----------------------------
def top_to_screen(x, y):
    cx, cy = TOP_CENTER
    return int(cx + x * SCALE), int(cy - y * SCALE)

def side_to_screen(r, z):
    cx, cy = SIDE_CENTER
    return int(cx + r * SCALE), int(cy - z * SCALE)

def draw_axes():
    pygame.draw.line(screen, GRAY, (0, VIEW_H), (W, VIEW_H), 2)

    cx, cy = TOP_CENTER
    pygame.draw.line(screen, GRAY, (cx - 260, cy), (cx + 260, cy), 1)
    pygame.draw.line(screen, GRAY, (cx, cy - 220), (cx, cy + 220), 1)
    screen.blit(font.render("Top view (x, y)", True, BLACK), (30, 20))

    cx, cy = SIDE_CENTER
    pygame.draw.line(screen, GRAY, (cx - 260, cy), (cx + 260, cy), 1)
    pygame.draw.line(screen, GRAY, (cx, cy - 220), (cx, cy + 220), 1)
    screen.blit(font.render("Side view (r, z)", True, BLACK), (W // 2 + 30, 20))

def draw_reachable_area(phi):
    cx_r = L0x + L3 * math.cos(phi)
    cz_r = L0z + L3 * math.sin(phi)

    outer = L1 + L2
    inner = abs(L1 - L2)

    center = side_to_screen(cx_r, cz_r)

    pygame.draw.circle(screen, LIGHT_GRAY, center, max(1, int(outer * SCALE)), 1)
    if inner > 0:
        pygame.draw.circle(screen, LIGHT_GRAY, center, max(1, int(inner * SCALE)), 1)

    pygame.draw.circle(screen, PURPLE, center, 4)

def draw_robot(rz_points, xyz_points):
    top_pts = [top_to_screen(x, y) for x, y, z in xyz_points]
    pygame.draw.lines(screen, BLUE, False, top_pts, 4)
    for p in top_pts:
        pygame.draw.circle(screen, BLACK, p, 5)

    side_pts = [side_to_screen(r, z) for r, z in rz_points]
    pygame.draw.lines(screen, GREEN, False, side_pts, 4)
    for p in side_pts:
        pygame.draw.circle(screen, BLACK, p, 5)

def draw_marker_top(x, y, color, radius=6):
    pygame.draw.circle(screen, color, top_to_screen(x, y), radius)

def draw_marker_side_from_xyz(x, y, z, color, radius=6):
    rho = math.sqrt(x * x + y * y)
    pygame.draw.circle(screen, color, side_to_screen(rho, z), radius)

def draw_info(lines):
    y = INFO_Y
    for line, color in lines:
        txt = small_font.render(line, True, color)
        screen.blit(txt, (20, y))
        y += 28


# -----------------------------
# Main loop
# -----------------------------
running = True
elbow_up = False

while running:
    dt = clock.tick(60) / 1000.0
    speed = 140.0 * dt

    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

        elif event.type == pygame.KEYDOWN:
            if event.key == pygame.K_SPACE:
                elbow_up = not elbow_up

            elif event.key == pygame.K_p:
                old_mode = control_mode

                if control_mode == "ee":
                    ee_x, ee_y, ee_z = px, py, pz
                else:
                    ee_x, ee_y, ee_z = wrist_to_ee(px, py, pz, phi)

                phi_index = (phi_index + 1) % len(PHI_VALUES)
                phi = PHI_VALUES[phi_index]

                if old_mode == "ee":
                    px, py, pz = ee_x, ee_y, ee_z
                else:
                    px, py, pz = ee_to_wrist(ee_x, ee_y, ee_z, phi)

                t1_init, t2_init, t3_init, t4_init = default_pose(phi)

    keys = pygame.key.get_pressed()

    if keys[pygame.K_LEFT]:
        px -= speed
    if keys[pygame.K_RIGHT]:
        px += speed
    if keys[pygame.K_UP]:
        pz += speed
    if keys[pygame.K_DOWN]:
        pz -= speed
    if keys[pygame.K_a]:
        py -= speed
    if keys[pygame.K_d]:
        py += speed

    if control_mode == "ee":
        target_x, target_y, target_z = px, py, pz

        sol_test = solve_ik(target_x, target_y, target_z, phi, elbow_up)

        if sol_test is None:
            sol = None
            wrist_x, wrist_y, wrist_z = ee_to_wrist(target_x, target_y, target_z, phi)
        else:
            _, _, _, _, reachable = sol_test

            if reachable:
                sol = sol_test
                wrist_x, wrist_y, wrist_z = ee_to_wrist(target_x, target_y, target_z, phi)
            else:
                wrist_x, wrist_y, wrist_z = ee_to_wrist(target_x, target_y, target_z, phi)
                px, py, pz = wrist_x, wrist_y, wrist_z
                control_mode = "wrist"

                target_x, target_y, target_z = wrist_to_ee(px, py, pz, phi)
                sol = solve_ik(target_x, target_y, target_z, phi, elbow_up)

    else:
        wrist_x, wrist_y, wrist_z = px, py, pz
        target_x, target_y, target_z = wrist_to_ee(wrist_x, wrist_y, wrist_z, phi)

        sol_test = solve_ik(target_x, target_y, target_z, phi, elbow_up)

        if sol_test is None:
            sol = None
        else:
            _, _, _, _, reachable = sol_test

            if reachable:
                px, py, pz = target_x, target_y, target_z
                control_mode = "ee"
                sol = sol_test
            else:
                sol = sol_test

    screen.fill(WHITE)
    draw_axes()
    draw_reachable_area(phi)

    if sol is not None:
        t1, t2, t3, t4, reachable = sol
        rz_points, xyz_points = forward_kinematics(t1, t2, t3, t4)

        draw_robot(rz_points, xyz_points)

        ex, ey, ez = xyz_points[-1]
        wx_fk, wy_fk, wz_fk = xyz_points[-2]

        draw_marker_top(target_x, target_y, RED, 6)
        draw_marker_side_from_xyz(target_x, target_y, target_z, RED, 6)

        if control_mode == "wrist":
            draw_marker_top(wrist_x, wrist_y, ORANGE, 6)
            draw_marker_side_from_xyz(wrist_x, wrist_y, wrist_z, ORANGE, 6)

        ee_err = math.sqrt((ex - target_x) ** 2 + (ey - target_y) ** 2 + (ez - target_z) ** 2)
        wrist_err = math.sqrt((wx_fk - wrist_x) ** 2 + (wy_fk - wrist_y) ** 2 + (wz_fk - wrist_z) ** 2)

        mode_text = "End-effector control" if control_mode == "ee" else "Wrist control"
        status_text = "Reachable" if reachable else "Unreachable (auto wrist mode)"
        status_color = BLACK if reachable else RED

        phi_deg = round(math.degrees(phi))

        lines = [
            (f"Mode: {mode_text}", BLACK),
            (f"phi = {phi_deg} deg   (press P to toggle 0 / -45 / -90)", BLACK),
            (f"End-effector target: ({target_x:.1f}, {target_y:.1f}, {target_z:.1f})", BLACK),
            (f"End-effector FK: ({ex:.1f}, {ey:.1f}, {ez:.1f})", BLACK),
            (f"EE error: {ee_err:.3f}", BLACK),
            (f"Wrist target: ({wrist_x:.1f}, {wrist_y:.1f}, {wrist_z:.1f})", BLACK),
            (f"Wrist FK: ({wx_fk:.1f}, {wy_fk:.1f}, {wz_fk:.1f})", BLACK),
            (f"Wrist error: {wrist_err:.3f}", BLACK),
            (f"Status: {status_text}", status_color),
            (f"theta1 = {math.degrees(t1):.1f} deg", BLACK),
            (f"theta2 = {math.degrees(t2):.1f} deg", BLACK),
            (f"theta3 = {math.degrees(t3):.1f} deg", BLACK),
            (f"theta4 = {math.degrees(t4):.1f} deg", BLACK),
            ("Controls: arrows = X/Z, A/D = Y, P = phi, SPACE = elbow", BLACK),
        ]
    else:
        rz_points, xyz_points = forward_kinematics(t1_init, t2_init, t3_init, t4_init)
        draw_robot(rz_points, xyz_points)

        lines = [
            ("Solver failed", RED),
            (f"phi = {round(math.degrees(phi))} deg   (press P to toggle 0 / -45 / -90)", BLACK),
            ("Controls: arrows = X/Z, A/D = Y, P = phi, SPACE = elbow", BLACK),
        ]

    draw_info(lines)
    pygame.display.flip()

pygame.quit()