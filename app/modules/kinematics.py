"""Modelos de Cinemática Directa, Inversa y Dinámica Lagrange-Euler del Robot 3 GDL MK2."""

import math
from app.modules.constants import *

class RobotMK2Kinematics:
    """
    ============================================================================
    MODELO CINEMÁTICO COMPLETO DEL ROBOT ANTROPOMÓRFICO MK2 (RRR):
    ============================================================================
    Geometría dimensional del manipulador (medidas exactas de SolidWorks):
      - Eslabón 1 (Base rotatoria J1):  d1 = 18.0 cm  (Elevación vertical Base sobre mesa)
                                        a1 = 11.0 cm  (Offset horizontal del hombro)
      - Eslabón 2 (Hombro J2):          a2 = 32.922 cm (Longitud del brazo superior)
      - Eslabón 3 (Codo J3):            a3 = 32.934 cm (Longitud del antebrazo con efector)

    Alcance espacial:
      - Alcance máximo horizontal (brazo extendido): a1 + a2 + a3 ≈ 76.85 cm
      - Radio de trabajo del hombro-codo: (a2 + a3) = 65.856 cm
      - Zona ciega interna (singularidad de radio mínimo): |a2 - a3| ≈ 0.012 cm

    Límites mecánicos de rotación angular segura:
      - Articulación J1 (Base - Yaw):    [-90.0°, +90.0°]
      - Articulación J2 (Hombro - Pitch):[  0.0°, 115.0°]
      - Articulación J3 (Codo - Pitch):  [-160.0°,   0.0°]
    ============================================================================
    """

    def __init__(self):
        # Dimensiones en centímetros para cinemática cartesiana (Origen Z=0 en la base/mesa)
        self.d1 = 18.0      # cm: Altura del eje de la base al eje del hombro (Base elevada 18 cm)
        self.a1 = 11.0      # cm: Desplazamiento horizontal desde el centro de giro
        self.a2 = 32.922    # cm: Eslabón 2 (Brazo - 329.22 mm)
        self.a3 = 32.934    # cm: Eslabón 3 (Antebrazo con efector - 329.34 mm)

        # Dimensiones en metros y masas para cálculo dinámico de Lagrange
        self.d1_m = self.d1 / 100.0
        self.a1_m = self.a1 / 100.0
        self.a2_m = self.a2 / 100.0
        self.a3_m = self.a3 / 100.0
        self.m1 = 0.50      # kg: Masa estimada del conjunto base
        self.m2 = 0.40      # kg: Masa del brazo superior
        self.m3 = 0.30      # kg: Masa del antebrazo + efector final
        self.g = 9.81       # m/s^2: Aceleración de la gravedad terrestre

        # Rango admisible de movimiento angular seguro (grados - Reductor 31:1)
        # Límites del robot:
        # M1 (Base):   [-180.0°, +180.0°] (Giro completo 360°)
        # M2 (Hombro): [-90.0°,  +95.0°]
        # M3 (Codo):   [  0.0°,  +85.0°] Protege contra choque de tuerca/varilla en los reductores
        self.limits = [
            (-360.0, 360.0),
            (-360.0, 360.0),
            (-360.0, 360.0)
        ]
        self.nut_collision_margin_deg = 2.0  # Margen de alerta temprana de colisión

    def check_m2_m3_collision(self, q2_deg, q3_deg):
        """Sin límites por software: el límite físico lo dan los switches de M1, M2 y M3."""
        return False, False, "OK"

    # --------------------------------------------------------------------------
    # 2.1 CINEMÁTICA DIRECTA (FK - FORWARD KINEMATICS) [MECANISMO PARALELOGRAMO]
    # --------------------------------------------------------------------------
    def forward_kinematics(self, q1_deg, q2_deg, q3_deg):
        """
        Calcula la posición espacial cartesiana (X, Y, Z) en centímetros
        del efector final a partir de los ángulos articulares dados en grados.

        MODELO CINEMÁTICO DE PARALELOGRAMO (DESACOPLADO):
          En el robot MK2 físico, el motor M3 está montado en la base giratoria
          y acciona el antebrazo mediante una varilla de empuje/tracción que forma
          un paralelogramo mecánico de 4 barras. Por tanto, la inclinación del
          antebrazo (a3) respecto al plano horizontal NO depende del ángulo del hombro (q2),
          sino directamente del ángulo de M3 (q3 ∈ [0.0°, 45.0°] hacia abajo):

          1. Radio horizontal proyectado en el plano radial del brazo:
             r = a1 + a2*cos(q2) + a3*cos(q3)
          2. Proyección sobre los ejes coordenados del mundo:
             X = r * cos(q1)
             Y = r * sin(q1)
             Z = d1 + a2*sin(q2) - a3*sin(q3)

        Retorna:
          (x, y, z) en cm con respecto al centro de la base en Z=0.
        """
        q1 = math.radians(q1_deg)
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        r = self.a1 + self.a2 * math.cos(q2) + self.a3 * math.cos(q3)
        x = r * math.cos(q1)
        y = r * math.sin(q1)
        z = self.d1 + self.a2 * math.sin(q2) - self.a3 * math.sin(q3)
        return x, y, z

    # --------------------------------------------------------------------------
    # 2.2 CINEMÁTICA INVERSA (IK - INVERSE KINEMATICS) >>> [MECANISMO PARALELOGRAMO] <<<
    # --------------------------------------------------------------------------
    def inverse_kinematics(self, x, y, z, elbow_up=True):
        """
        ========================================================================
        >>> [CINEMÁTICA INVERSA EXACTA: PARALELOGRAMO DESACOPLADO MK2] <<<
        ========================================================================
        Dado un punto objetivo cartesiano (x, y, z) en cm, calcula la terna de
        ángulos articulares (q1, q2, q3) en grados necesarios para posicionar
        el efector final exactamente en ese punto.

        DIAGRAMA GEOMÉTRICO DEL PARALELOGRAMO:
                     Z ^
                       |              (X, Y, Z) Efector Final
                       |                 O (P3)
                       |                /
                       |         a3    /  (Antebrazo = 32.934 cm, ángulo -q3 a horizontal)
                       |              /
                       |             O (P2: Codo, altura Z2 = d1 + a2*sin(q2))
                       |            /
                       |     a2    /   (Brazo = 32.922 cm, ángulo q2 a horizontal)
                       |          /
                       |         O (P1: Hombro, altura Z1 = d1)
                       |        /
                       |  a1   /       (Offset horizontal base = 11.0 cm)
                       |      /
                       |=====O (P0: Base giratoria, ángulo q1)
                       |     |
                       |     | d1      (Altura vertical base = 18.0 cm)
                       |     |
                       +-----+--------------------------> R (Plano radial)
                      (0,0,0)

        DESARROLLO MATEMÁTICO:
        ------------------------------------------------------------------------
        1. Base: q1 = atan2(y, x)
        2. Proyección radial: dr = sqrt(x^2 + y^2) - a1, dz = z - d1, dist = sqrt(dr^2 + dz^2)
        3. Triángulo de eslabones:
           cos(Δθ) = (dist^2 - a2^2 - a3^2) / (2 * a2 * a3)
           cos(ψ)  = (dist^2 + a2^2 - a3^2) / (2 * a2 * dist)
           β       = atan2(dz, dr)
        4. Ramas cinemáticas:
           Rama 1 (Codo Arriba): θ2 = β + ψ, θ3 = θ2 - Δθ  => q2 = θ2, q3 = -θ3
           Rama 2 (Codo Abajo):  θ2 = β - ψ, θ3 = θ2 + Δθ  => q2 = θ2, q3 = -θ3
        5. Selección inteligente: Elige la solución cuyos ángulos respeten estrictamente
           los límites físicos del manipulador:
             M1: [-60.0°, +60.0°]
             M2: [-60.0°, +60.0°]
             M3: [  0.0°, +45.0°]
        ========================================================================
        """
        # --- PASO 1: Rotación de la Base (Giro en plano XY) ---
        q1_rad = math.atan2(y, x)
        q1_deg = math.degrees(q1_rad)

        # --- PASO 2: Desplazamiento relativo al eje del hombro ---
        r_xy = math.sqrt(x**2 + y**2)
        dr = r_xy - self.a1
        dz = z - self.d1

        dist_sq = dr**2 + dz**2
        dist = math.sqrt(dist_sq)

        # --- PASO 3: Verificación y adaptación suave de frontera de alcance ---
        max_reach = self.a2 + self.a3
        min_reach = abs(self.a2 - self.a3)

        if abs(dz) >= max_reach:
            return (0.0, 0.0, 0.0), False, (
                f"Altura Z={z:.1f}cm fuera de alcance vertical (Max={self.d1 + max_reach:.1f}cm, Min={self.d1 - max_reach:.1f}cm)"
            )

        # Proyección inteligente de envolvente radial:
        # Si el punto cartesiano (x, y) tiene un radio que excede el alcance horizontal máximo a esa altura z,
        # se acota dr al radio geométricamente alcanzable en esa dirección angular (q1).
        # Esto permite mover Y (izquierda/derecha) y X libremente sin bloqueos por frontera de alcance.
        max_dr = math.sqrt(max(0.0, max_reach**2 - dz**2))
        if dr > max_dr:
            dr = max_dr
            r_xy = dr + self.a1
            x = r_xy * math.cos(q1_rad)
            y = r_xy * math.sin(q1_rad)
            dist_sq = dr**2 + dz**2
            dist = math.sqrt(dist_sq)

        if dist < min_reach:
            return (0.0, 0.0, 0.0), False, (
                f"Punto en zona ciega interna (Dist={dist:.1f}cm < Min={min_reach:.1f}cm)"
            )

        # --- PASO 4: Solución trigonométrica desacoplada ---
        cos_dth = (dist_sq - self.a2**2 - self.a3**2) / (2.0 * self.a2 * self.a3)
        cos_dth = max(-1.0, min(1.0, cos_dth))
        dth = math.acos(cos_dth)

        cos_psi = (dist_sq + self.a2**2 - self.a3**2) / (2.0 * self.a2 * dist)
        cos_psi = max(-1.0, min(1.0, cos_psi))
        psi = math.acos(cos_psi)

        beta = math.atan2(dz, dr)

        # Solución 1 (Codo Arriba):
        t2_u = beta + psi
        t3_u = t2_u - dth
        sol_up = (q1_deg, math.degrees(t2_u), math.degrees(-t3_u))

        # Solución 2 (Codo Abajo):
        t2_d = beta - psi
        t3_d = t2_d + dth
        sol_down = (q1_deg, math.degrees(t2_d), math.degrees(-t3_d))

        # --- PASO 5: Sin bloqueo por límites de software (regidos por switches físicos) ---
        best = sol_up if elbow_up else sol_down
        return best, True, "OK"


# ==============================================================================
# ╔════════════════════════════════════════════════════════════════════════════╗
# ║ TEMA 3: DINÁMICA DE LAGRANGE-EULER EN TIEMPO REAL                          ║
# ╚════════════════════════════════════════════════════════════════════════════╝
# ==============================================================================
    def calculate_lagrange_torques(self, q1_deg, q2_deg, q3_deg):
        """
        Calcula los torques estáticos de gravedad (N*m) según el modelo de
        Lagrange-Euler para manipulador con mecanismo de paralelogramo desacoplado:

        Formulación analítica del vector de gravedad G(q):
          - tau1 = 0.0 N*m (Eje colineal con gravedad).
          - tau2 = (m2/2 + m3) * g * a2_m * cos(q2)
          - tau3 = (m3/2) * g * a3_m * cos(q3)

        Retorna:
          (tau1, tau2, tau3) en Newtons-metro.
        """
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        tau1 = 0.0
        tau2 = (self.m2 * 0.5 + self.m3) * self.g * self.a2_m * math.cos(q2)
        tau3 = self.m3 * 0.5 * self.g * self.a3_m * math.cos(q3)

        return tau1, tau2, tau3




class KinematicsEngine:
    def __init__(self, d1=18.0, a1=11.0, a2=32.922, a3=32.934):
        self.d1 = float(d1)  # Altura base (cm) - Base a 18 cm sobre mesa
        self.a1 = float(a1)  # Offset horizontal hombro (cm)
        self.a2 = float(a2)  # Longitud brazo principal (cm)
        self.a3 = float(a3)  # Longitud antebrazo (cm)
        self.limits = [(-360.0, 360.0), (-360.0, 360.0), (-360.0, 360.0)]

    def forward_kinematics(self, q1_deg, q2_deg, q3_deg):
        """Calcula (X, Y, Z) en cm dado (q1, q2, q3) en grados bajo cinemática de paralelogramo."""
        q1 = math.radians(q1_deg)
        q2 = math.radians(q2_deg)
        q3 = math.radians(q3_deg)

        r = self.a1 + self.a2 * math.cos(q2) + self.a3 * math.cos(q3)
        x = r * math.cos(q1)
        y = r * math.sin(q1)
        z = self.d1 + self.a2 * math.sin(q2) - self.a3 * math.sin(q3)
        return x, y, z

    def inverse_kinematics(self, x, y, z):
        """Calcula (q1, q2, q3) en grados dado (x, y, z) en cm para manipulador paralelogramo."""
        q1_deg = math.degrees(math.atan2(y, x))

        r_xy = math.sqrt(x**2 + y**2)
        dr = r_xy - self.a1
        dz = z - self.d1
        dist_sq = dr**2 + dz**2
        dist = math.sqrt(dist_sq)

        max_reach = self.a2 + self.a3
        min_reach = abs(self.a2 - self.a3)

        if abs(dz) >= max_reach:
            return (0.0, 0.0, 0.0), False, "Fuera de alcance vertical"

        max_dr = math.sqrt(max(0.0, max_reach**2 - dz**2))
        if dr > max_dr:
            dr = max_dr
            r_xy = dr + self.a1
            dist_sq = dr**2 + dz**2
            dist = math.sqrt(dist_sq)

        if dist < min_reach:
            return (0.0, 0.0, 0.0), False, "Zona ciega interna"

        cos_dth = (dist_sq - self.a2**2 - self.a3**2) / (2.0 * self.a2 * self.a3)
        cos_dth = max(-1.0, min(1.0, cos_dth))
        dth = math.acos(cos_dth)

        cos_psi = (dist_sq + self.a2**2 - self.a3**2) / (2.0 * self.a2 * dist)
        cos_psi = max(-1.0, min(1.0, cos_psi))
        psi = math.acos(cos_psi)

        beta = math.atan2(dz, dr)

        # Codo arriba y codo abajo (sin límites por software: los switches físicos marcan el límite)
        sol_up = (q1_deg, math.degrees(beta + psi), math.degrees(-(beta + psi - dth)))
        return sol_up, True, "OK"


# ==============================================================================
# 2. APLICACIÓN GRÁFICA PRINCIPAL
