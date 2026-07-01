#!/usr/bin/env python3
"""
capytown_lidar_nav / lidar_nav_node.py

Navegacion autonoma de pasillo para el reto CapyTown (ESAN x INEN, Robotica 2026-I).

Estrategia:
  1) Modo CENTRADO: usa distancias LiDAR a izquierda/derecha para mantenerse
     al centro del jiron (control P+D sobre el error lateral), igual filosofia
     que el PID de lane-following de RC-2 pero con LiDAR en vez de camara.
  2) Modo EVASION: si el sector frontal detecta un obstaculo (caja o pared de
     la isla) por debajo de D_SAFETY, se busca el hueco mas ancho dentro de un
     cono frontal y se gira hacia ese lado a velocidad reducida.
  3) Odometria (/odom_raw) es SOLO respaldo:
       - Si el scan llega invalido (muchos inf/nan) se sigue recto y lento
         usando el ultimo comando valido, en vez de detenerse en seco.
       - Si se detecta atasco (se pide avanzar pero la odometria no marca
         desplazamiento) se dispara una maniobra de recuperacion.

Topicos (todos remapeables via parametros / launch, ver README):
  Sub:  scan_topic  (sensor_msgs/LaserScan)   default: /scan
        odom_topic  (nav_msgs/Odometry)       default: /odom_raw
  Pub:  cmd_vel_topic (geometry_msgs/Twist)   default: /cmd_vel
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class LidarNavNode(Node):

    def __init__(self):
        super().__init__('lidar_nav_node')

        # ---------------- Parametros ----------------
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        self.declare_parameter('v_nom', 0.15)          # m/s, recto
        self.declare_parameter('v_curve', 0.10)         # m/s, girando fuerte
        self.declare_parameter('v_slow', 0.08)          # m/s, evadiendo caja
        self.declare_parameter('v_recovery', -0.08)     # m/s, retroceso en atasco

        self.declare_parameter('kp', 1.2)
        self.declare_parameter('kd', 0.4)
        self.declare_parameter('w_max', 0.8)            # rad/s
        self.declare_parameter('w_curve_threshold', 0.35)  # rad/s -> activa v_curve
        self.declare_parameter('w_avoid', 0.6)          # rad/s al esquivar

        self.declare_parameter('d_safety', 0.28)        # m, umbral frontal evasion
        self.declare_parameter('d_side_max', 1.20)      # m, saturar lecturas laterales
        self.declare_parameter('min_valid_range', 0.02)  # m

        self.declare_parameter('front_half_angle_deg', 15.0)
        self.declare_parameter('front_side_start_deg', 15.0)
        self.declare_parameter('front_side_end_deg', 55.0)
        self.declare_parameter('side_start_deg', 60.0)
        self.declare_parameter('side_end_deg', 120.0)
        self.declare_parameter('avoid_cone_deg', 70.0)   # cono de busqueda de hueco
        self.declare_parameter('avoid_gap_step_deg', 5.0)

        self.declare_parameter('control_period', 0.05)  # s (20 Hz)

        self.declare_parameter('scan_invalid_ratio', 0.5)   # % inf/nan -> modo respaldo
        self.declare_parameter('scan_timeout', 0.5)          # s sin /scan -> detener

        self.declare_parameter('stuck_check_period', 1.5)    # s
        self.declare_parameter('stuck_dist_threshold', 0.03)  # m
        self.declare_parameter('recovery_duration', 1.2)      # s

        p = self.get_parameter
        self.scan_topic = p('scan_topic').value
        self.odom_topic = p('odom_topic').value
        self.cmd_vel_topic = p('cmd_vel_topic').value

        self.v_nom = p('v_nom').value
        self.v_curve = p('v_curve').value
        self.v_slow = p('v_slow').value
        self.v_recovery = p('v_recovery').value

        self.kp = p('kp').value
        self.kd = p('kd').value
        self.w_max = p('w_max').value
        self.w_curve_threshold = p('w_curve_threshold').value
        self.w_avoid = p('w_avoid').value

        self.d_safety = p('d_safety').value
        self.d_side_max = p('d_side_max').value
        self.min_valid_range = p('min_valid_range').value

        self.front_half_angle = math.radians(p('front_half_angle_deg').value)
        self.front_side_start = math.radians(p('front_side_start_deg').value)
        self.front_side_end = math.radians(p('front_side_end_deg').value)
        self.side_start = math.radians(p('side_start_deg').value)
        self.side_end = math.radians(p('side_end_deg').value)
        self.avoid_cone = math.radians(p('avoid_cone_deg').value)
        self.avoid_gap_step = math.radians(p('avoid_gap_step_deg').value)

        self.control_period = p('control_period').value

        self.scan_invalid_ratio = p('scan_invalid_ratio').value
        self.scan_timeout = p('scan_timeout').value

        self.stuck_check_period = p('stuck_check_period').value
        self.stuck_dist_threshold = p('stuck_dist_threshold').value
        self.recovery_duration = p('recovery_duration').value

        # ---------------- Estado interno ----------------
        self.last_scan = None
        self.last_scan_time = None
        self.error_prev = 0.0
        self.last_cmd = Twist()

        self.odom_pos = None          # (x, y) actual
        self.odom_last_check_pos = None
        self.odom_last_check_time = None
        self.recovering_until = None
        self.recovery_phase = None    # 'back' | 'turn'

        # ---------------- Pub / Sub ----------------
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.create_subscription(
            LaserScan, self.scan_topic, self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, 10)

        self.timer = self.create_timer(self.control_period, self.control_loop)

        self.get_logger().info(
            f'lidar_nav_node listo. scan={self.scan_topic} odom={self.odom_topic} '
            f'cmd_vel={self.cmd_vel_topic}')

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def scan_cb(self, msg: LaserScan):
        self.last_scan = msg
        self.last_scan_time = time.time()

    def odom_cb(self, msg: Odometry):
        self.odom_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.odom_last_check_pos is None:
            self.odom_last_check_pos = self.odom_pos
            self.odom_last_check_time = time.time()

    # ------------------------------------------------------------------
    # Utilidades LiDAR
    # ------------------------------------------------------------------
    def _valid_ranges_in(self, msg: LaserScan, a_start, a_end):
        """Devuelve lista de (angulo, distancia) validos dentro de [a_start, a_end] rad,
        medidos simetricos respecto al frente (0 rad = adelante del robot)."""
        out = []
        n = len(msg.ranges)
        for i in range(n):
            ang = msg.angle_min + i * msg.angle_increment
            if a_start <= ang <= a_end:
                r = msg.ranges[i]
                if math.isfinite(r) and r > self.min_valid_range:
                    out.append((ang, r))
        return out

    def sector_min(self, msg: LaserScan, a_start, a_end, default=float('inf')):
        vals = self._valid_ranges_in(msg, a_start, a_end)
        if not vals:
            return default
        return min(r for _, r in vals)

    def scan_validity_ratio(self, msg: LaserScan):
        """Fraccion de lecturas validas (0..1) sobre todo el scan."""
        n = len(msg.ranges)
        if n == 0:
            return 0.0
        valid = sum(1 for r in msg.ranges if math.isfinite(r) and r > self.min_valid_range)
        return valid / n

    def find_widest_gap_direction(self, msg: LaserScan):
        """Busca, dentro de +-avoid_cone, el angulo cuyo entorno tiene mayor
        distancia libre sostenida (evita apuntar a huecos angostos entre
        pared y caja). Devuelve angulo en rad (signo: + = izquierda)."""
        best_ang = 0.0
        best_score = -1.0
        ang = -self.avoid_cone
        while ang <= self.avoid_cone:
            window = self._valid_ranges_in(
                msg, ang - self.avoid_gap_step, ang + self.avoid_gap_step)
            if window:
                score = min(r for _, r in window)  # el "cuello de botella" del hueco
                if score > best_score:
                    best_score = score
                    best_ang = ang
            ang += self.avoid_gap_step
        return best_ang

    # ------------------------------------------------------------------
    # Recuperacion (respaldo con odometria)
    # ------------------------------------------------------------------
    def odom_distance_since_last_check(self):
        if self.odom_pos is None or self.odom_last_check_pos is None:
            return None
        dx = self.odom_pos[0] - self.odom_last_check_pos[0]
        dy = self.odom_pos[1] - self.odom_last_check_pos[1]
        return math.hypot(dx, dy)

    def check_stuck_and_maybe_trigger_recovery(self, now, cmd_forward):
        if self.odom_last_check_time is None:
            return
        if now - self.odom_last_check_time < self.stuck_check_period:
            return
        dist = self.odom_distance_since_last_check()
        if dist is not None and cmd_forward and dist < self.stuck_dist_threshold:
            self.get_logger().warn('Atasco detectado (odom). Iniciando recuperacion.')
            self.recovering_until = now + self.recovery_duration
            self.recovery_phase = 'back'
        self.odom_last_check_pos = self.odom_pos
        self.odom_last_check_time = now

    def recovery_twist(self, now):
        t = Twist()
        half = self.recovery_duration / 2.0
        remaining = self.recovering_until - now
        if remaining > half:
            t.linear.x = self.v_recovery
            t.angular.z = 0.0
        else:
            t.linear.x = 0.0
            t.angular.z = self.w_avoid
        if now >= self.recovering_until:
            self.recovering_until = None
            self.recovery_phase = None
        return t

    # ------------------------------------------------------------------
    # Loop principal de control
    # ------------------------------------------------------------------
    def control_loop(self):
        now = time.time()
        cmd = Twist()

        # --- Recuperacion en curso: tiene prioridad total ---
        if self.recovering_until is not None:
            cmd = self.recovery_twist(now)
            self.cmd_pub.publish(cmd)
            self.last_cmd = cmd
            return

        # --- Sin scan reciente: detener por seguridad ---
        if self.last_scan is None or (now - self.last_scan_time) > self.scan_timeout:
            self.cmd_pub.publish(Twist())  # cero
            self.last_cmd = Twist()
            return

        msg = self.last_scan
        validity = self.scan_validity_ratio(msg)

        # --- Scan muy degradado: modo respaldo (recto lento con ultimo cmd) ---
        if validity < (1.0 - self.scan_invalid_ratio):
            cmd.linear.x = self.v_slow
            cmd.angular.z = self.last_cmd.angular.z * 0.5
            self.cmd_pub.publish(cmd)
            self.last_cmd = cmd
            self.check_stuck_and_maybe_trigger_recovery(now, cmd.linear.x > 0)
            return

        # --- Sectores ---
        front = self.sector_min(msg, -self.front_half_angle, self.front_half_angle)
        left = self.sector_min(msg, self.side_start, self.side_end, self.d_side_max)
        right = self.sector_min(msg, -self.side_end, -self.side_start, self.d_side_max)
        left = min(left, self.d_side_max)
        right = min(right, self.d_side_max)

        if front < self.d_safety:
            # --- Modo EVASION: buscar hueco mas ancho y girar hacia el ---
            gap_ang = self.find_widest_gap_direction(msg)
            cmd.linear.x = self.v_slow
            cmd.angular.z = clamp(
                math.copysign(self.w_avoid, gap_ang) if gap_ang != 0.0 else self.w_avoid,
                -self.w_max, self.w_max)
        else:
            # --- Modo CENTRADO: control P+D sobre error lateral ---
            error = right - left  # >0 -> mas espacio a la derecha -> girar derecha (signo -)
            derror = (error - self.error_prev) / self.control_period
            self.error_prev = error

            w = -(self.kp * error + self.kd * derror)
            w = clamp(w, -self.w_max, self.w_max)

            v = self.v_curve if abs(w) > self.w_curve_threshold else self.v_nom

            cmd.linear.x = v
            cmd.angular.z = w

        self.cmd_pub.publish(cmd)
        self.last_cmd = cmd
        self.check_stuck_and_maybe_trigger_recovery(now, cmd.linear.x > 0)

    # ------------------------------------------------------------------
    def stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = LidarNavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
