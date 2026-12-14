#!/usr/bin/env python3
"""Publica una velocidad constante en /cmd_vel durante un tiempo y luego detiene el vehículo.
Uso: python3 mover.py <lineal_m_s> <angular_rad_s> <segundos>
Espera a que el puente esté suscrito antes de empezar a contar el tiempo."""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist

v, w, t = (float(x) for x in sys.argv[1:4])
rclpy.init()
nodo = rclpy.create_node("mover_prueba")
pub = nodo.create_publisher(Twist, "/cmd_vel", 10)
t0 = time.time()
while pub.get_subscription_count() == 0 and time.time() - t0 < 10:
    rclpy.spin_once(nodo, timeout_sec=0.1)
msg = Twist(); msg.linear.x = v; msg.angular.z = w
t0 = time.time()
while time.time() - t0 < t:
    pub.publish(msg); time.sleep(0.05)
pub.publish(Twist()); time.sleep(0.2); pub.publish(Twist())
print(f"Publicado v={v} m/s, ω={w} rad/s durante {t} s (suscriptores: {pub.get_subscription_count()})")
