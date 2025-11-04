from controller import Robot
import math

# --- Parámetros del robot ---
L1 = 0.5  # longitud del primer eslabón
L2 = 0.5  # longitud del segundo eslabón

# --- Inicialización del robot ---
robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Obtener motores y sensores
motor1 = robot.getDevice("motor1")
motor2 = robot.getDevice("motor2")
joint1_sensor = robot.getDevice("joint1")
joint2_sensor = robot.getDevice("joint2")

joint1_sensor.enable(timestep)
joint2_sensor.enable(timestep)

# --- Funciones cinemáticas ---

def cinematica_directa(theta1, theta2):
    """ Devuelve (x, y) del efector final dado theta1, theta2 en radianes """
    x = L1 * math.cos(theta1) + L2 * math.cos(theta1 + theta2)
    y = L1 * math.sin(theta1) + L2 * math.sin(theta1 + theta2)
    return (x, y)

def cinematica_inversa(x, y):
    """ Devuelve (theta1, theta2) dados (x, y) """
    # Ley del coseno
    cos_theta2 = (x**2 + y**2 - L1**2 - L2**2) / (2 * L1 * L2)
    cos_theta2 = max(min(cos_theta2, 1), -1)  # limitar errores numéricos
    theta2 = math.acos(cos_theta2)
    # theta1
    k1 = L1 + L2 * math.cos(theta2)
    k2 = L2 * math.sin(theta2)
    theta1 = math.atan2(y, x) - math.atan2(k2, k1)
    return (theta1, theta2)

# --- Prueba de movimiento ---
# Objetivo del efector final (x, y)
objetivos = [
    (0.7, 0.0),
    (0.5, 0.5),
    (0.3, 0.7),
    (0.6, -0.2)
]
i = 0

print("Controlador iniciado. Moviendo el brazo a posiciones de prueba...")

while robot.step(timestep) != -1:
    # Obtener el objetivo actual
    x, y = objetivos[i]

    try:
        theta1, theta2 = cinematica_inversa(x, y)
    except ValueError:
        print(f"Posición fuera de alcance: ({x:.2f}, {y:.2f})")
        i = (i + 1) % len(objetivos)
        continue

    # Mover motores
    motor1.setPosition(theta1)
    motor2.setPosition(theta2)

    # Leer posición actual
    t1 = joint1_sensor.getValue()
    t2 = joint2_sensor.getValue()
    x_real, y_real = cinematica_directa(t1, t2)

    print(f"Objetivo: ({x:.2f}, {y:.2f}) | Real: ({x_real:.2f}, {y_real:.2f})")

    # Cambiar objetivo cada cierto tiempo
    if robot.getTime() % 5 < 0.05:
        i = (i + 1) % len(objetivos)
