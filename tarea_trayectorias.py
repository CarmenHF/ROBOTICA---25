import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# Importamos tu clase original (asegúrate de que scara_kinematics.py esté en la misma carpeta)
from scara_kinematics import ScaraRobot

# ==========================================
# 1. FUNCIÓN DE INTERPOLACIÓN CARTESIANA
# ==========================================
def generar_linea_recta(p_inicio, p_fin, pasos=50):
    """
    Genera una lista de coordenadas (x,y,z) que forman una línea recta perfecta.
    """
    x_vals = np.linspace(p_inicio[0], p_fin[0], pasos)
    y_vals = np.linspace(p_inicio[1], p_fin[1], pasos)
    z_vals = np.linspace(p_inicio[2], p_fin[2], pasos)
    
    # Empaquetamos en una lista de puntos
    trayectoria = []
    for i in range(pasos):
        trayectoria.append((x_vals[i], y_vals[i], z_vals[i]))
    
    return trayectoria

# ==========================================
# 2. DEFINICIÓN DE LA TAREA (PUNTOS)
# ==========================================
# Definimos 3 Puntos en el espacio (Dentro del alcance del robot: 16.5cm < R < 41.4cm)
P1 = (30, 10, 8)    # Punto inicial
P2 = (30, -10, 8)   # Desplazamiento lateral (Línea recta en Y)
P3 = (20, -5, 5)    # Movimiento hacia adentro y abajo

# Instanciamos el robot
robot = ScaraRobot()

# Generamos la nube de puntos cartesiana (La "Meta" ideal)
ruta_tramo_1 = generar_linea_recta(P1, P2, pasos=30)
ruta_tramo_2 = generar_linea_recta(P2, P3, pasos=30)
ruta_completa_ideal = ruta_tramo_1 + ruta_tramo_2

# ==========================================
# 3. SOLVER: CÁLCULO DE CINEMÁTICA INVERSA
# ==========================================
# Aquí guardaremos los resultados para graficar
simulacion_x = []
simulacion_y = []
simulacion_z = []

q1_log = []
q2_log = []
d3_log = []

print("--- INICIANDO CÁLCULO DE TRAYECTORIA LINEAL ---")
print(f"Total de puntos a calcular: {len(ruta_completa_ideal)}")

for i, punto in enumerate(ruta_completa_ideal):
    target_x, target_y, target_z = punto
    
    # Calculamos la IK para este punto específico de la línea
    resultado_ik = robot.inverse_kinematics(target_x, target_y, target_z)
    
    if resultado_ik:
        q1, q2, d3 = resultado_ik
        
        # Guardamos los ángulos (para enviarlos a los servos en el robot real)
        q1_log.append(q1)
        q2_log.append(q2)
        d3_log.append(d3)
        
        # VERIFICACIÓN: Usamos FK para ver dónde cae realmente el robot
        # (Debería caer exactamente en la línea si la matemática es correcta)
        pos_real = robot.forward_kinematics(q1, q2, d3)
        
        simulacion_x.append(pos_real['final']['x'])
        simulacion_y.append(pos_real['final']['y'])
        simulacion_z.append(pos_real['final']['z'])
    else:
        print(f"¡ALERTA! Punto {i} fuera del espacio de trabajo: {punto}")

# ==========================================
# 4. GENERACIÓN DE REPORTE D-H
# ==========================================
def imprimir_tabla_dh():
    print("\n" + "="*40)
    print(" TABLA DE PARÁMETROS DENAVIT-HARTENBERG")
    print("="*40)
    print(f"{'Eslabón (i)':<12} | {'ai (Longitud)':<15} | {'alphai (Torsión)':<18} | {'di (Offset)':<12} | {'thetai (Ángulo)':<15}")
    print("-" * 80)
    # Basado en tu geometría SCARA estándar
    print(f"{'1 (Brazo 1)':<12} | {robot.L1:<15.4f} | {'0°':<18} | {robot.D1_OFFSET:<12.4f} | {'q1 (Var)'}")
    print(f"{'2 (Brazo 2)':<12} | {robot.L2:<15.4f} | {'180° (Invertir Z)':<18} | {'0':<12} | {'q2 (Var)'}")
    print(f"{'3 (Prisma)':<12} | {'0':<15} | {'0°':<18} | {'d3 (Var)':<12} | {'0°'}")
    print("-" * 80)

imprimir_tabla_dh()

# ==========================================
# 5. VISUALIZACIÓN 3D
# ==========================================
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection='3d')

# 5.1 Dibujar la Trayectoria Calculada (Puntos Azules)
ax.scatter(simulacion_x, simulacion_y, simulacion_z, c='blue', s=10, label='Trayectoria Lineal (Robot)')

# 5.2 Dibujar Puntos Clave (Rojos)
puntos_clave = [P1, P2, P3]
px = [p[0] for p in puntos_clave]
py = [p[1] for p in puntos_clave]
pz = [p[2] for p in puntos_clave]
ax.scatter(px, py, pz, c='red', s=50, marker='X', label='Waypoints (P1, P2, P3)')

# 5.3 Dibujar el Robot en la POSICIÓN FINAL
# Recuperamos la última posición válida calculada
if q1_log:
    # Usamos FK para obtener las coordenadas de los eslabones
    # Nota: Tu FK devuelve "codo" y "final". Asumimos base en (0,0,D1) para simplificar visualización
    ultimo_fk = robot.forward_kinematics(q1_log[-1], q2_log[-1], d3_log[-1])
    
    # Coordenadas para el "esqueleto" del robot
    robot_x = [0, ultimo_fk['codo']['x'], ultimo_fk['final']['x']]
    robot_y = [0, ultimo_fk['codo']['y'], ultimo_fk['final']['y']]
    # El eje Z es más complejo en SCARA, simplificamos visualmente: Base -> Codo -> Final
    # Asumimos que todo el brazo se mueve en el plano Z actual excepto la base
    z_actual = ultimo_fk['final']['z']
    robot_z = [robot.D1_OFFSET, robot.D1_OFFSET, z_actual] 
    
    ax.plot(robot_x, robot_y, robot_z, c='black', linewidth=4, label='Estructura Robot (Posición Final)')

# Configuración de la Gráfica
ax.set_xlabel('X (cm)')
ax.set_ylabel('Y (cm)')
ax.set_zlabel('Z (cm)')
ax.set_title(f'Simulación de Trayectoria Lineal SCARA\nInterpolación Cartesiana (CP)')
ax.legend()

# Forzar escala igualitaria (para que no se vea deformado)
max_range = np.array([max(simulacion_x)-min(simulacion_x), max(simulacion_y)-min(simulacion_y), max(simulacion_z)-min(simulacion_z)]).max() / 2.0
mid_x = (max(simulacion_x)+min(simulacion_x)) * 0.5
mid_y = (max(simulacion_y)+min(simulacion_y)) * 0.5
mid_z = (max(simulacion_z)+min(simulacion_z)) * 0.5
ax.set_xlim(mid_x - max_range, mid_x + max_range)
ax.set_ylim(mid_y - max_range, mid_y + max_range)
ax.set_zlim(mid_z - max_range, mid_z + max_range)

plt.show()

# ==========================================
# 6. EXPORTAR DATOS (Opcional)
# ==========================================
# Imprimir los primeros 5 comandos para ver qué enviarías a Arduino
print("\nEJEMPLO DE DATOS PARA ARDUINO (Primeros 5 pasos):")
print("Format: Q1(deg), Q2(deg), Z(mm)")
for i in range(5):
    print(f"Paso {i}: {q1_log[i]:.2f}, {q2_log[i]:.2f}, {d3_log[i]*10:.1f}")