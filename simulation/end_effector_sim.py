import pygame
import math

# Arm parameters
L1 = 100.0
L2 = 100.0

# Initial end-effector target
x, y, z = 120.0, 0.0, 50.0

# Initialize pygame
pygame.init()
WIDTH, HEIGHT = 800, 600
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("3DOF Robot Arm Simulation (Keyboard Control)")
font = pygame.font.Font(None, 26)
clock = pygame.time.Clock()

# Movement settings
speed_xy = 40.0  # mm/s
speed_z = 25.0
dt = 0.05  # time step (s)

def clamp(v, a, b): return max(a, min(b, v))

def ik_2link(x, y, z, L1, L2):
    """Inverse kinematics for 2-link planar arm + base rotation"""
    theta_base = math.atan2(y, x)
    r = math.hypot(x, y)
    s = math.hypot(r, z)
    s = clamp(s, abs(L1 - L2) + 1e-6, L1 + L2 - 1e-6)
    cos_phi = (s*s - L1*L1 - L2*L2) / (2*L1*L2)
    phi = math.acos(clamp(cos_phi, -1, 1))
    alpha = math.atan2(z, r)
    beta = math.atan2(L2 * math.sin(phi), L1 + L2 * math.cos(phi))
    theta_shoulder = alpha - beta
    theta_elbow = phi
    return theta_base, theta_shoulder, theta_elbow

def forward_kinematics(theta_base, theta_shoulder, theta_elbow):
    """Returns 3D joint coordinates"""
    r1 = L1 * math.cos(theta_shoulder)
    z1 = L1 * math.sin(theta_shoulder)
    r2 = L2 * math.cos(theta_shoulder + theta_elbow)
    z2 = L2 * math.sin(theta_shoulder + theta_elbow)

    # Base rotation
    x1 = r1 * math.cos(theta_base)
    y1 = r1 * math.sin(theta_base)
    x2 = (r1 + r2) * math.cos(theta_base)
    y2 = (r1 + r2) * math.sin(theta_base)
    z2_total = z1 + z2
    return (0, 0, 0), (x1, y1, z1), (x2, y2, z2_total)

running = True
while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    keys = pygame.key.get_pressed()
    dx = dy = dz = 0.0
    if keys[pygame.K_LEFT]:  dx -= speed_xy * dt
    if keys[pygame.K_RIGHT]: dx += speed_xy * dt
    if keys[pygame.K_UP]:    dy += speed_xy * dt
    if keys[pygame.K_DOWN]:  dy -= speed_xy * dt
    if keys[pygame.K_a] or keys[pygame.K_PLUS]: dz += speed_z * dt
    if keys[pygame.K_q]: dz -= speed_z * dt

    x += dx
    y += dy
    z += dz

    # Compute IK + FK
    theta_base, theta_shoulder, theta_elbow = ik_2link(x, y, z, L1, L2)
    p0, p1, p2 = forward_kinematics(theta_base, theta_shoulder, theta_elbow)

    # Clear screen
    screen.fill((15, 15, 20))

    # --- Top-down view (X–Y plane) ---
    cx, cy = WIDTH // 3, HEIGHT // 2
    scale = 2
    top_color = (120, 180, 255)
    pygame.draw.circle(screen, (80, 80, 100), (cx, cy), 4)
    pygame.draw.line(screen, top_color,
                     (cx, cy),
                     (cx + int(p1[0]*scale), cy - int(p1[1]*scale)), 4)
    pygame.draw.line(screen, top_color,
                     (cx + int(p1[0]*scale), cy - int(p1[1]*scale)),
                     (cx + int(p2[0]*scale), cy - int(p2[1]*scale)), 4)
    pygame.draw.circle(screen, (255, 100, 100),
                       (cx + int(p2[0]*scale), cy - int(p2[1]*scale)), 6)
    pygame.draw.rect(screen, (200, 200, 200), (cx - 150, cy - 150, 300, 300), 1)
    label1 = font.render("Top View (X–Y)", True, (200, 200, 200))
    screen.blit(label1, (cx - 70, cy - 180))

    # --- Side view (X–Z plane) ---
    cx2, cy2 = 2*WIDTH // 3, HEIGHT // 2
    pygame.draw.circle(screen, (80, 80, 100), (cx2, cy2), 4)
    pygame.draw.line(screen, (255, 255, 150),
                     (cx2, cy2 - int(p0[2]*scale)),
                     (cx2 + int(p1[0]*scale), cy2 - int(p1[2]*scale)), 4)
    pygame.draw.line(screen, (255, 255, 150),
                     (cx2 + int(p1[0]*scale), cy2 - int(p1[2]*scale)),
                     (cx2 + int(p2[0]*scale), cy2 - int(p2[2]*scale)), 4)
    pygame.draw.circle(screen, (255, 100, 100),
                       (cx2 + int(p2[0]*scale), cy2 - int(p2[2]*scale)), 6)
    pygame.draw.rect(screen, (200, 200, 200), (cx2 - 150, cy2 - 150, 300, 300), 1)
    label2 = font.render("Side View (X–Z)", True, (200, 200, 200))
    screen.blit(label2, (cx2 - 70, cy2 - 180))

    # Info text
    info = font.render(f"x={x:.1f}  y={y:.1f}  z={z:.1f}", True, (200, 200, 200))
    screen.blit(info, (20, 20))
    pygame.display.flip()
    clock.tick(1 / dt)

pygame.quit()
