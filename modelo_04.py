# billar.py - Billar 3D con PyOpenGL, física básica y sombras proyectadas.
from OpenGL.GL import *
from OpenGL.GLU import *
from OpenGL.GLUT import *
import sys, math, time
import numpy as np

# 1. Estado global y constantes
win_w, win_h = 1000, 640
cam_angle_x, cam_angle_y, cam_dist = 25.0, -90.0, 18.0
mouse_down = dragging = paused = False
mx0 = my0 = 0
TABLE_WIDTH, TABLE_LENGTH, CUSHION = 10.0, 18.0, 0.5
BALL_RADIUS, BALL_MASS, FRICTION = 0.4, 1.0, 0.992
TIME_STEP = 1.0 / 60.0
light_pos = np.array([-5.0, 10.0, 5.0, 1.0])
plane = (0.0, 1.0, 0.0, 0.0)
balls = []

# 2. Inicialización y utilidades
def reset_balls():
    global balls
    balls = [{'pos': np.array([0.0, BALL_RADIUS, -5.0]),
              'vel': np.zeros(3), 'col': (1.0, 1.0, 1.0)}]
    colors = [(1, 0, 0), (0, 0, 1), (1, .5, 0),
              (0, 1, 0), (1, 1, 0), (.6, 0, .6)]
    spacing = BALL_RADIUS * 2.05
    for r in range(5):
        for c in range(r + 1):
            x = (c - r / 2) * spacing
            z = 4.0 + r * spacing * .87
            balls.append({'pos': np.array([x, BALL_RADIUS, z]),
                          'vel': np.zeros(3), 'col': colors[(r*(r+1)//2+c) % len(colors)]})

def length(v):
    return math.sqrt(np.dot(v, v))

def normalize(v):
    n = length(v)
    return v if n == 0 else v / n

def shadow_matrix(plane, light):
    a, b, c, d = plane
    lx, ly, lz, lw = light
    dot = a*lx + b*ly + c*lz + d*lw
    mat = np.zeros((4, 4), dtype=np.float32)
    p, L = (a, b, c, d), (lx, ly, lz, lw)
    for i in range(4):
        for j in range(4):
            mat[i, j] = (dot if i == j else 0) - L[i]*p[j]
    return mat.T

# 3. Configuración de OpenGL
def init_gl():
    glClearColor(.05, .07, .05, 1)
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_NORMALIZE)
    glShadeModel(GL_SMOOTH)
    glEnable(GL_COLOR_MATERIAL)
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE)
    glEnable(GL_LIGHTING)
    glEnable(GL_LIGHT0)
    glLightfv(GL_LIGHT0, GL_POSITION, light_pos)
    glLightfv(GL_LIGHT0, GL_AMBIENT, [.06, .06, .06, 1])
    glLightfv(GL_LIGHT0, GL_DIFFUSE, [1, 1, .95, 1])
    glLightfv(GL_LIGHT0, GL_SPECULAR, [.8, .8, .8, 1])
    glMaterialfv(GL_FRONT, GL_SPECULAR, [.8, .8, .8, 1])
    glMaterialf(GL_FRONT, GL_SHININESS, 64)

# 4. Dibujo de la mesa, bolas y sombras
def draw_table():
    hw, hl = TABLE_WIDTH / 2, TABLE_LENGTH / 2
    glNormal3f(0, 1, 0)
    glColor3f(.05, .45, .05)
    glBegin(GL_QUADS)
    for x, y, z in [(-hw+CUSHION,.001,-hl+CUSHION),
                    (hw-CUSHION,.001,-hl+CUSHION),
                    (hw-CUSHION,.001,hl-CUSHION),
                    (-hw+CUSHION,.001,hl-CUSHION)]:
        glVertex3f(x, y, z)
    glEnd()
    glColor3f(.12, .07, .03)
    glBegin(GL_QUADS)
    glNormal3f(0, 0, 1)
    vertices = [
        (-hw,0,-hl), (-hw+CUSHION,0,-hl), (-hw+CUSHION,.6,hl), (-hw,.6,hl),
        (hw-CUSHION,0,-hl), (hw,0,-hl), (hw,.6,hl), (hw-CUSHION,.6,hl),
        (-hw,0,hl-CUSHION), (hw,0,hl-CUSHION), (hw,.6,hl), (-hw,.6,hl),
        (-hw,0,-hl), (hw,0,-hl), (hw,.6,-hl+CUSHION), (-hw,.6,-hl+CUSHION)]
    for v in vertices:
        glVertex3f(*v)
    glEnd()

def draw_ball(ball):
    glPushMatrix()
    glTranslatef(*ball['pos'])
    glColor3f(*ball['col'])
    glutSolidSphere(BALL_RADIUS, 40, 40)
    glPopMatrix()

def draw_shadow_for_ball(ball, matrix):
    glPushMatrix()
    glMultMatrixf(matrix)
    x, _, z = ball['pos']
    glTranslatef(x, .001, z)
    glScalef(1, .01, 1)
    glColor4f(0, 0, 0, .6)
    glDisable(GL_LIGHTING)
    glutSolidSphere(BALL_RADIUS, 20, 20)
    glEnable(GL_LIGHTING)
    glPopMatrix()

# 5. Motor de física y colisiones
def step_physics(dt):
    for b in balls:
        b['pos'] += b['vel'] * dt
        b['vel'] *= FRICTION

    hw = TABLE_WIDTH/2 - CUSHION - BALL_RADIUS
    hl = TABLE_LENGTH/2 - CUSHION - BALL_RADIUS
    for b in balls:
        for axis, limit in ((0, hw), (2, hl)):
            if b['pos'][axis] < -limit:
                b['pos'][axis], b['vel'][axis] = -limit, -b['vel'][axis]*.9
            elif b['pos'][axis] > limit:
                b['pos'][axis], b['vel'][axis] = limit, -b['vel'][axis]*.9

    for i in range(len(balls)):
        for j in range(i+1, len(balls)):
            a, b = balls[i], balls[j]
            dp = a['pos'] - b['pos']
            dp[1] = 0
            dist = length(dp)
            min_dist = BALL_RADIUS * 2
            if 1e-6 < dist < min_dist:
                direction = dp / dist
                overlap = (min_dist - dist) * .5
                a['pos'] += direction * overlap
                b['pos'] -= direction * overlap
                va, vb = a['vel'], b['vel']
                na, nb = np.dot(va, direction), np.dot(vb, direction)
                a['vel'] += (nb - na) * direction
                b['vel'] += (na - nb) * direction

# 6. Controles: mouse y teclado
def mouse(button, state, x, y):
    global mouse_down, mx0, my0, dragging
    if button != GLUT_LEFT_BUTTON:
        return
    if state == GLUT_DOWN:
        mouse_down, dragging = True, True
        mx0, my0 = x, y
    else:
        mouse_down = False
        if dragging and balls:
            dx, dz = x - mx0, y - my0
            power = math.sqrt(dx*dx + dz*dz) * .03
            direction = normalize(np.array([-dx*.02, 0, dz*.02]))
            if length(direction) < 1e-4:
                direction = np.array([0.0, 0.0, 1.0])
            balls[0]['vel'] += direction * power
        dragging = False

def keyboard(key, x, y):
    global cam_dist, paused
    k = key.decode('utf-8')
    if k == 'q' or key == b'\x1b':
        sys.exit(0)
    if k == 'p':
        paused = not paused
    elif k == 'r':
        reset_balls()
    elif k == '+':
        cam_dist = max(3, cam_dist - 1)
    elif k == '-':
        cam_dist = min(60, cam_dist + 1)

def special(key, x, y):
    global cam_angle_x, cam_angle_y
    if key == GLUT_KEY_LEFT:
        cam_angle_y -= 4
    elif key == GLUT_KEY_RIGHT:
        cam_angle_y += 4
    elif key == GLUT_KEY_UP:
        cam_angle_x = min(89, cam_angle_x + 4)
    elif key == GLUT_KEY_DOWN:
        cam_angle_x = max(-89, cam_angle_x - 4)

# 7. Renderizado y cámara
last_time, accum = time.time(), 0.0

def display():
    global last_time, accum
    now = time.time()
    dt = min(now - last_time, .05)
    last_time = now
    if not paused:
        accum += dt
        while accum >= TIME_STEP:
            step_physics(TIME_STEP)
            accum -= TIME_STEP

    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
    glMatrixMode(GL_MODELVIEW)
    glLoadIdentity()
    ax, ay = math.radians(cam_angle_x), math.radians(cam_angle_y)
    ex = cam_dist * math.cos(ay) * math.cos(ax)
    ey = cam_dist * math.sin(ax)
    ez = cam_dist * math.sin(ay) * math.cos(ax)
    gluLookAt(ex, ey, ez, 0, .5, 0, 0, 1, 0)
    glLightfv(GL_LIGHT0, GL_POSITION, light_pos)
    draw_table()

    matrix = shadow_matrix(plane, light_pos)
    glEnable(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
    glPushAttrib(GL_ENABLE_BIT | GL_COLOR_BUFFER_BIT | GL_LIGHTING_BIT)
    glDisable(GL_DEPTH_TEST)
    for ball in balls:
        draw_shadow_for_ball(ball, matrix)
    glEnable(GL_DEPTH_TEST)
    glPopAttrib()
    glDisable(GL_BLEND)
    for ball in balls:
        draw_ball(ball)
    glutSwapBuffers()
    glutPostRedisplay()

# 8. Ajuste de ventana e inicio
def reshape(w, h):
    global win_w, win_h
    win_w, win_h = w, h
    glViewport(0, 0, w, h)
    glMatrixMode(GL_PROJECTION)
    glLoadIdentity()
    gluPerspective(45, float(w) / float(h or 1), .1, 100)
    glMatrixMode(GL_MODELVIEW)

def main():
    glutInit(sys.argv)
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGBA | GLUT_DEPTH)
    glutInitWindowSize(win_w, win_h)
    glutCreateWindow(b"Billar 3D - sombras por proyeccion (OpenGL fijo)")
    init_gl()
    glutDisplayFunc(display)
    glutReshapeFunc(reshape)
    glutMouseFunc(mouse)
    glutKeyboardFunc(keyboard)
    glutSpecialFunc(special)
    print("Arrastra y suelta para golpear; flechas: camara; p: pausa; r: reiniciar.")
    glutMainLoop()

if __name__ == '__main__':
    reset_balls()
    main()
