"""Contrato de los mensajes entre nodos (std_msgs/Float32MultiArray).

Se usa un arreglo con índices fijos para no depender de un paquete de
interfaces propio; los índices se documentan aquí y en la sección 7.

/rv/percepcion  (rv_perception -> rv_control)
"""
# --- /rv/percepcion -------------------------------------------------------
P_VALIDA = 0          # 1.0 si se estimó el eje de la pista
P_Y_CENTRO = 1        # eje de la pista a la distancia de anticipación, m (+ izquierda)
P_OFFSET = 2          # posición del robot respecto del eje en x = 0, m (+ izquierda)
P_ANGULO = 3          # orientación del eje respecto del robot, rad (+ izquierda)
P_POL_A = 4           # eje: y = a + b·x + c·x²  (marco del robot, m)
P_POL_B = 5
P_POL_C = 6
P_N_LINEAS = 7        # 0, 1 o 2 líneas detectadas
P_OBS_DET = 8         # 1.0 si hay obstáculo en el cuadro
P_OBS_DIST = 9        # distancia X al borde inferior del obstáculo, m
P_OBS_LAT = 10        # posición Y del obstáculo, m (+ izquierda)
P_OBS_AREA = 11       # área del contorno, px
P_T_PROC_MS = 12      # tiempo de procesamiento del cuadro, ms
P_LARGO = 13

# --- /rv/referencia  (decision -> control) -------------------------------
R_P_REF = 0           # posición lateral deseada respecto del eje, m (+ izquierda)
R_V_REF = 1           # velocidad lineal de referencia, m/s
R_ESTADO = 2          # id del estado de la FSM
R_W_BUSQUEDA = 3      # velocidad angular en modo búsqueda, rad/s
R_LARGO = 4

ESTADOS = ("SEGUIR", "EVADIR", "PASAR", "RETORNAR", "PERDIDA")


def eval_eje(msg_data, x):
    a, b, c = msg_data[P_POL_A], msg_data[P_POL_B], msg_data[P_POL_C]
    return a + b * x + c * x * x
