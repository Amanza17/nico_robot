#!/usr/bin/env python3
"""/analyze_image_service: tell the person what the camera sees.

Gemini describes the picture if it answers in time. Without connection or quota, the object detector and the LiDAR
of the dog do it. The free distance ahead always comes from the LiDAR, never from a picture.
"""
import base64
import os
import threading
import time

import cv2
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from simple_hri.gemini_generate import GeminiApiError, generate_content
from simple_hri_interfaces.srv import AnalyzeImage
from vision_msgs.msg import Detection2DArray, Detection3DArray

from crossing_images import ColourImages
from describe_core import clean, describe, free_ahead, merge, only_seen, say_free

RULES = ('Eres los ojos de una persona ciega que va con un perro guía robot. La cámara está a la altura del perro. '
         'Contesta en español, en dos frases cortas como mucho, para leerlas en voz alta: sin listas ni símbolos. '
         'Di solo lo que se ve con claridad y dónde está (izquierda, delante, derecha). No digas si es seguro '
         'avanzar o cruzar ni des distancias: de eso se encarga el robot.')


class DescribeScene(Node):
    def __init__(self):
        super().__init__('describe_scene')
        for name, value in dict(image_topic='/go2/camera/image_raw', detections_topic='/detections_3d', labels_topic='/detections_2d',
                                scan_topic='/scan', model=os.getenv('GEMINI_VISION_MODEL', 'gemini-3.5-flash'),
                                gemini_time=9.0, patience=5.0, frames=3).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        self.group, self.images = ReentrantCallbackGroup(), ColourImages()
        self.create_service(AnalyzeImage, 'analyze_image_service', self.serve, callback_group=self.group)

    def listen(self, kind, topic, store):
        return self.create_subscription(kind, topic, store.append, qos_profile_sensor_data, callback_group=self.group)

    def ask_gemini(self, prompt, message, answer):
        try:
            image = self.images.imgmsg_to_cv2(message)
            image = cv2.resize(image, (960, round(960*image.shape[0]/image.shape[1])), interpolation=cv2.INTER_AREA)
            data = base64.b64encode(cv2.imencode('.jpg', image)[1].tobytes()).decode('ascii')
            answer.append(clean(generate_content(
                os.getenv('GEMINI_API_KEY'), self.p('model'), RULES,
                [{'text': prompt}, {'inline_data': {'mime_type': 'image/jpeg', 'data': data}}],
                max_output_tokens=400, temperature=0.1, timeout=self.p('gemini_time'))))
        except (GeminiApiError, ValueError, OSError, cv2.error) as error:
            self.get_logger().warning(f'Gemini no describe la imagen ({error}): lo hace el detector')
            answer.append('')

    def serve(self, request, response):
        begin = time.monotonic()
        images, detections, flat, scans, answer = [], [], [], [], []
        # Listening only now: the detector sleeps while nobody needs it.
        subscriptions = [self.listen(Image, self.p('image_topic'), images),
                         self.listen(Detection3DArray, self.p('detections_topic'), detections),
                         self.listen(Detection2DArray, self.p('labels_topic'), flat),
                         self.listen(LaserScan, self.p('scan_topic'), scans)]
        try:
            while not images and time.monotonic()-begin < 4.0:
                time.sleep(0.05)
            if not images:
                response.result = 'Ahora mismo no me llega la imagen de la cámara.'
                return response
            threading.Thread(target=self.ask_gemini, args=(request.prompt, images[-1], answer), daemon=True).start()

            # Give Gemini a few seconds; after that, as soon as the detector has seen enough.
            while not (answer and answer[0]) and time.monotonic()-begin < self.p('gemini_time')+1.0:
                if len(detections) >= self.p('frames') and (answer or time.monotonic()-begin > self.p('patience')):
                    break
                time.sleep(0.05)
        finally:
            for subscription in subscriptions:
                self.destroy_subscription(subscription)
        if answer and answer[0]:
            text = answer[0]
        else:
            frames = [[(d.results[0].hypothesis.class_id, d.bbox.center.position.x, d.bbox.center.position.z)
                       for d in m.detections if d.results] for m in detections]
            labels = [[d.results[0].hypothesis.class_id for d in m.detections if d.results] for m in flat]
            text = describe(merge(frames)) if frames else only_seen(labels) if labels else \
                'No puedo reconocer objetos ahora mismo.'
        if scans:
            s = scans[-1]
            text += ' '+say_free(free_ahead(s.ranges, s.angle_min, s.angle_increment))
        response.result = text
        source = 'Gemini' if answer and answer[0] else 'detector'
        self.get_logger().info(f'{source}, {time.monotonic()-begin:.1f} s: {text}')
        return response


def main():
    rclpy.init()
    node = DescribeScene()
    executor = MultiThreadedExecutor(4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
