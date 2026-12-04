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

# -----------------------------
# Safety limits
# -----------------------------
GROUND_Z = -25.0  # mm

# -----------------------------
# phi toggle values
# -----------------------------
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

WHITE      = (245, 245, 245)
BLACK      = (25, 25, 25)
GRAY       = (160, 160, 160)
LIGHT_GRAY = (205, 205, 205)
RED        = (220, 60, 60)
BLUE       = (70, 120, 220)
GREEN      = (60, 170, 90)
ORANGE     = (255, 140, 0)
PURPLE     = (150, 90, 200)
BROWN      = (120, 80, 50)

# -----------------------------
# Link colors
# -----------------------------
LINK1_COLOR = (220, 60, 60)    # red
LINK2_COLOR = (60, 170, 90)    # green
LINK3_COLOR = (70, 120, 220)   # blue
LINK4_COLOR = (255, 140, 0)    # orange
JOINT_COLOR = BLACK

TOP_CENTER  = (W // 4, VIEW_H // 2)
SIDE_CENTER = (3 * W // 4, VIEW_H // 2)

OUTER_R = L1 + L2
INNER_R = abs(L1 - L2)

# -----------------------------
# IK
# This assumes target is already reachable enough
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

    D = num / den
    D = max(-1.0, min(1.0, D))

    s3 = math.sqrt(max(0.0, 1.0 - D * D))

    if elbow_up:
        th3 = math.atan2(-s3, D)
    else:
        th3 = math.atan2(s3, D)

    th2 = math.atan2(zw, rw) - math.atan2(L2 * math.sin(th3), L1 + L2 * math.cos(th3))
    th4 = phi - th2 - th3

    return th1, th2, th3, th4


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
# Coordinate conversion helpers
# -----------------------------
def ee_to_wrist(px, py, pz, phi):
    th1 = math.atan2(py, px)
    wx = px - L3 * math.cos(phi) * math.cos(th1)
    wy = py - L3 * math.cos(phi) * math.sin(th1)
    wz = pz - L3 * math.sin(phi)
    return wx, wy, wz

def wrist_to_ee(wx, wy, wz, phi):
    th1 = math.atan2(wy, wx)
    px = wx + L3 * math.cos(phi) * math.cos(th1)
    py = wy + L3 * math.cos(phi) * math.sin(th1)
    pz = wz + L3 * math.sin(phi)
    return px, py, pz


# -----------------------------
# Clamp desired EE target:
# 1) ground limit
# 2) wrist reachable annulus
# -----------------------------
def clamp_ee_target(px_des, py_des, pz_des, phi):
    # ground clamp first
    pz_des_ground = max(pz_des, GROUND_Z)
    hit_ground = (pz_des_ground != pz_des)

    # desired yaw from commanded EE point
    th1 = math.atan2(py_des, px_des)

    # desired wrist point after ground clamp
    wx_des, wy_des, wz_des = ee_to_wrist(px_des, py_des, pz_des_ground, phi)

    # wrist in arm plane
    rho_w_des = math.sqrt(wx_des * wx_des + wy_des * wy_des)
    rw = rho_w_des - L0x
    zw = wz_des - L0z

    d = math.sqrt(rw * rw + zw * zw)

    clamped_workspace = False

    if d > OUTER_R:
        scale = OUTER_R / d
        rw *= scale
        zw *= scale
        clamped_workspace = True
    elif d < INNER_R:
        if d < 1e-9:
            rw = INNER_R
            zw = 0.0
        else:
            scale = INNER_R / d
            rw *= scale
            zw *= scale
        clamped_workspace = True

    rho_w = L0x + rw
    z_w = L0z + zw

    # clamped wrist back to xyz
    wx = rho_w * math.cos(th1)
    wy = rho_w * math.sin(th1)
    wz = z_w

    # actual EE from clamped wrist
    rho_ee = rho_w + L3 * math.cos(phi)
    z_ee = z_w + L3 * math.sin(phi)

    px = rho_ee * math.cos(th1)
    py = rho_ee * math.sin(th1)
    pz = z_ee

    # final safety check on actual EE too
    if pz < GROUND_Z:
        pz = GROUND_Z
        hit_ground = True
        wx, wy, wz = ee_to_wrist(px, py, pz, phi)

        rho_w = math.sqrt(wx * wx + wy * wy)
        rw = rho_w - L0x
        zw = wz - L0z
        d = math.sqrt(rw * rw + zw * zw)

        if d > OUTER_R:
            scale = OUTER_R / d
            rw *= scale
            zw *= scale
            clamped_workspace = True
        elif d < INNER_R:
            if d < 1e-9:
                rw = INNER_R
                zw = 0.0
            else:
                scale = INNER_R / d
                rw *= scale
                zw *= scale
            clamped_workspace = True

        rho_w = L0x + rw
        z_w = L0z + zw

        wx = rho_w * math.cos(th1)
        wy = rho_w * math.sin(th1)
        wz = z_w

        rho_ee = rho_w + L3 * math.cos(phi)
        z_ee = z_w + L3 * math.sin(phi)

        px = rho_ee * math.cos(th1)
        py = rho_ee * math.sin(th1)
        pz = max(z_ee, GROUND_Z)

    return {
        "px": px, "py": py, "pz": pz,
        "wx": wx, "wy": wy, "wz": wz,
        "px_des": px_des, "py_des": py_des, "pz_des": pz_des,
        "clamped_workspace": clamped_workspace,
        "hit_ground": hit_ground
    }


# -----------------------------
# Default starting pose
# -----------------------------
def default_pose(phi):
    t1_init = math.radians(90.0)
    t2_init = math.radians(90.0)
    t3_init = math.radians(0.0)
    t4_init = phi
    return t1_init, t2_init, t3_init, t4_init

t1_init, t2_init, t3_init, t4_init = default_pose(phi)
rz_init, xyz_init = forward_kinematics(t1_init, t2_init, t3_init, t4_init)

# user commanded EE position
px_cmd, py_cmd, pz_cmd = xyz_init[-1]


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

    center = side_to_screen(cx_r, cz_r)

    pygame.draw.circle(screen, LIGHT_GRAY, center, max(1, int(OUTER_R * SCALE)), 1)
    if INNER_R > 0:
        pygame.draw.circle(screen, LIGHT_GRAY, center, max(1, int(INNER_R * SCALE)), 1)

    pygame.draw.circle(screen, PURPLE, center, 4)

def draw_reachable_area_top(phi):
    # XY view shows the projection of the EE reachability onto the horizontal plane.
    # For a fixed phi, the reachable horizontal radius rho lies between:
    #   rho_min = max(0, (L0x + L3*cos(phi)) - OUTER_R)
    #   rho_max =        (L0x + L3*cos(phi)) + OUTER_R
    rho_center = L0x + L3 * math.cos(phi)
    rho_min = max(0.0, rho_center - OUTER_R)
    rho_max = rho_center + OUTER_R

    cx, cy = TOP_CENTER

    pygame.draw.circle(screen, LIGHT_GRAY, (cx, cy), max(1, int(rho_max * SCALE)), 1)
    if rho_min > 1e-9:
        pygame.draw.circle(screen, LIGHT_GRAY, (cx, cy), max(1, int(rho_min * SCALE)), 1)

def draw_ground_limit():
    x1 = SIDE_CENTER[0] - 300
    x2 = SIDE_CENTER[0] + 300
    y = side_to_screen(0, GROUND_Z)[1]

    pygame.draw.line(screen, BROWN, (x1, y), (x2, y), 3)
    label = small_font.render(f"ground z = {GROUND_Z:.1f} mm", True, BROWN)
    screen.blit(label, (x1, y - 24))

def draw_robot(rz_points, xyz_points):
    top_pts = [top_to_screen(x, y) for x, y, z in xyz_points]
    side_pts = [side_to_screen(r, z) for r, z in rz_points]

    link_colors = [LINK1_COLOR, LINK2_COLOR, LINK3_COLOR, LINK4_COLOR]

    for i in range(len(top_pts) - 1):
        pygame.draw.line(screen, link_colors[i], top_pts[i], top_pts[i + 1], 5)

    for i in range(len(side_pts) - 1):
        pygame.draw.line(screen, link_colors[i], side_pts[i], side_pts[i + 1], 5)

    for p in top_pts:
        pygame.draw.circle(screen, JOINT_COLOR, p, 5)

    for p in side_pts:
        pygame.draw.circle(screen, JOINT_COLOR, p, 5)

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
elbow_up = True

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
                current = clamp_ee_target(px_cmd, py_cmd, pz_cmd, phi)
                ee_x = current["px"]
                ee_y = current["py"]
                ee_z = current["pz"]

                phi_index = (phi_index + 1) % len(PHI_VALUES)
                phi = PHI_VALUES[phi_index]

                px_cmd, py_cmd, pz_cmd = ee_x, ee_y, ee_z
                t1_init, t2_init, t3_init, t4_init = default_pose(phi)

    keys = pygame.key.get_pressed()

    if keys[pygame.K_LEFT]:
        px_cmd -= speed
    if keys[pygame.K_RIGHT]:
        px_cmd += speed
    if keys[pygame.K_UP]:
        pz_cmd += speed
    if keys[pygame.K_DOWN]:
        pz_cmd -= speed
    if keys[pygame.K_a]:
        py_cmd -= speed
    if keys[pygame.K_d]:
        py_cmd += speed

    target = clamp_ee_target(px_cmd, py_cmd, pz_cmd, phi)

    target_x = target["px"]
    target_y = target["py"]
    target_z = target["pz"]

    wrist_x = target["wx"]
    wrist_y = target["wy"]
    wrist_z = target["wz"]

    clamped_workspace = target["clamped_workspace"]
    hit_ground = target["hit_ground"]

    sol = solve_ik(target_x, target_y, target_z, phi, elbow_up)

    screen.fill(WHITE)
    draw_axes()
    draw_reachable_area_top(phi)
    draw_reachable_area(phi)
    draw_ground_limit()

    if sol is not None:
        t1, t2, t3, t4 = sol
        rz_points, xyz_points = forward_kinematics(t1, t2, t3, t4)

        draw_robot(rz_points, xyz_points)

        ex, ey, ez = xyz_points[-1]
        wx_fk, wy_fk, wz_fk = xyz_points[-2]

        # actual EE
        draw_marker_top(target_x, target_y, RED, 6)
        draw_marker_side_from_xyz(target_x, target_y, target_z, RED, 6)

        # wrist
        draw_marker_top(wrist_x, wrist_y, ORANGE, 5)
        draw_marker_side_from_xyz(wrist_x, wrist_y, wrist_z, ORANGE, 5)

        # draw desired command if different
        if clamped_workspace or hit_ground:
            draw_marker_top(px_cmd, py_cmd, GRAY, 4)
            draw_marker_side_from_xyz(px_cmd, py_cmd, pz_cmd, GRAY, 4)

        ee_err = math.sqrt((ex - target_x) ** 2 + (ey - target_y) ** 2 + (ez - target_z) ** 2)
        wrist_err = math.sqrt((wx_fk - wrist_x) ** 2 + (wy_fk - wrist_y) ** 2 + (wz_fk - wrist_z) ** 2)

        phi_deg = round(math.degrees(phi))

        states = []
        if clamped_workspace:
            states.append("workspace limit")
        if hit_ground:
            states.append("ground limit")
        if not states:
            states.append("free motion")

        status_text = ", ".join(states)
        status_color = RED if (clamped_workspace or hit_ground) else BLACK

        rho_center = L0x + L3 * math.cos(phi)
        rho_min = max(0.0, rho_center - OUTER_R)
        rho_max = rho_center + OUTER_R

        lines = [
            (f"phi = {phi_deg} deg   (press P to toggle 0 / -45 / -90)", BLACK),
            (f"Desired EE command: ({px_cmd:.1f}, {py_cmd:.1f}, {pz_cmd:.1f})", BLACK),
            (f"Actual EE target:   ({target_x:.1f}, {target_y:.1f}, {target_z:.1f})", BLACK),
            (f"Actual EE FK:       ({ex:.1f}, {ey:.1f}, {ez:.1f})", BLACK),
            (f"EE error: {ee_err:.3f}", BLACK),
            (f"Wrist target: ({wrist_x:.1f}, {wrist_y:.1f}, {wrist_z:.1f})", BLACK),
            (f"Wrist FK:     ({wx_fk:.1f}, {wy_fk:.1f}, {wz_fk:.1f})", BLACK),
            (f"Wrist error: {wrist_err:.3f}", BLACK),
            (f"Status: {status_text}", status_color),
            (f"Ground limit: z >= {GROUND_Z:.1f} mm", BLACK),
            (f"XY reach radius: {rho_min:.1f} <= rho <= {rho_max:.1f} mm", BLACK),
            (f"theta1 = {math.degrees(t1):.1f} deg", BLACK),
            (f"theta2 = {math.degrees(t2):.1f} deg", BLACK),
            (f"theta3 = {math.degrees(t3):.1f} deg", BLACK),
            (f"theta4 = {math.degrees(t4):.1f} deg", BLACK),
            ("Controls: arrows = X/Z, A/D = Y, P = phi, SPACE = elbow", BLACK),
            ("Link colors: L1=red, L2=green, L3=blue, L4=orange", BLACK),
            ("Gray circles = projected reachability in XY, Red = EE, Orange = wrist, Gray dot = blocked command", BLACK),
        ]
    else:
        rz_points, xyz_points = forward_kinematics(t1_init, t2_init, t3_init, t4_init)
        draw_robot(rz_points, xyz_points)

        lines = [
            ("Solver failed", RED),
            ("Controls: arrows = X/Z, A/D = Y, P = phi, SPACE = elbow", BLACK),
            ("Link colors: L1=red, L2=green, L3=blue, L4=orange", BLACK),
        ]

    draw_info(lines)
    pygame.display.flip()

pygame.quit()