#!/usr/bin/env python3

import argparse
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class WebcamPublisher(Node):
    def __init__(self, topic: str, rate_hz: float):
        super().__init__('webcam_publisher')
        self.publisher = self.create_publisher(Image, topic, 10)
        self.topic = topic
        self.period = 1.0 / rate_hz if rate_hz > 0.0 else 0.1
        self.cap = None
        self.running = False

    def open_camera(self, camera_index: int):
        self.close_camera()

        cap = cv2.VideoCapture(camera_index)
        if not cap.isOpened():
            raise RuntimeError(f'No se pudo abrir la cámara index={camera_index}')

        self.cap = cap
        self.running = True
        self.get_logger().info(f'Publicando cámara {camera_index} en {self.topic}')

    def close_camera(self):
        self.running = False
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def publish_once(self):
        if self.cap is None or not self.running:
            return

        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('No se pudo leer frame de la cámara')
            return

        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = frame.tobytes()

        self.publisher.publish(msg)

    def destroy_node(self):
        self.close_camera()
        super().destroy_node()


def detect_cameras(max_index=10):
    cameras = []

    for i in range(max_index):
        cap = cv2.VideoCapture(i)
        if cap.isOpened():
            cameras.append(i)
            cap.release()

    return cameras


class CameraUI:
    def __init__(self, node: WebcamPublisher):
        self.node = node
        self.root = tk.Tk()
        self.root.title('Webcam Publisher')

        self.camera_var = tk.StringVar()

        ttk.Label(self.root, text='Selecciona cámara:').pack(padx=10, pady=5)

        self.combo = ttk.Combobox(
            self.root,
            textvariable=self.camera_var,
            state='readonly'
        )
        self.combo.pack(padx=10, pady=5)

        ttk.Button(self.root, text='Actualizar cámaras', command=self.refresh_cameras).pack(padx=10, pady=5)
        ttk.Button(self.root, text='Iniciar publicación', command=self.start_camera).pack(padx=10, pady=5)
        ttk.Button(self.root, text='Detener', command=self.stop_camera).pack(padx=10, pady=5)

        self.status = ttk.Label(self.root, text='Estado: detenido')
        self.status.pack(padx=10, pady=10)

        self.root.protocol('WM_DELETE_WINDOW', self.on_close)

        self.refresh_cameras()

    def refresh_cameras(self):
        cameras = detect_cameras()
        self.combo['values'] = [str(c) for c in cameras]

        if cameras:
            self.camera_var.set(str(cameras[0]))
            self.status.config(text=f'Cámaras detectadas: {cameras}')
        else:
            self.camera_var.set('')
            self.status.config(text='No se detectaron cámaras')

    def start_camera(self):
        if not self.camera_var.get():
            messagebox.showerror('Error', 'No hay cámara seleccionada')
            return

        try:
            camera_index = int(self.camera_var.get())
            self.node.open_camera(camera_index)
            self.status.config(text=f'Publicando cámara {camera_index} en {self.node.topic}')
        except Exception as e:
            messagebox.showerror('Error', str(e))

    def stop_camera(self):
        self.node.close_camera()
        self.status.config(text='Estado: detenido')

    def on_close(self):
        self.node.close_camera()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def ros_loop(node: WebcamPublisher):
    while rclpy.ok():
        node.publish_once()
        rclpy.spin_once(node, timeout_sec=0.001)
        time.sleep(node.period)


def main():
    parser = argparse.ArgumentParser(description='Publish webcam frames as sensor_msgs/Image with basic UI.')
    parser.add_argument('--topic', default='/camera/image_raw', help='Output image topic')
    parser.add_argument('--rate', type=float, default=10.0, help='Publish rate in Hz')
    args = parser.parse_args()

    rclpy.init()
    node = WebcamPublisher(args.topic, args.rate)

    thread = threading.Thread(target=ros_loop, args=(node,), daemon=True)
    thread.start()

    ui = CameraUI(node)

    try:
        ui.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
