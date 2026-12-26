#!/usr/bin/env python3
"""/extract_service: what the person asked for, from a fast classifier checked by the language model.

Descriptions and small talk are answered at once. Orders that move the robot wait for the second opinion
(/extract_service_llm); if both disagree, or it does not answer, the result carries a 'question' and the next
phrase is taken as its answer.
"""
import json
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from simple_hri_interfaces.srv import Extract
from std_msgs.msg import String

from intent_core import FastIntent, join, yes_or_no


class IntentService(Node):
    def __init__(self):
        super().__init__('intent_service')
        self.declare_parameter('model', str(Path(get_package_share_directory('robot_nico'))/'config/intent.npz'))
        self.declare_parameter('second_opinion', '/extract_service_llm')
        self.declare_parameter('timeout', 8.0)  # the first request also loads the model
        self.declare_parameter('answer_time', 60.0)
        # Big mode, chosen when starting: 'in' or 'out'. Empty: guess it from each phrase.
        self.declare_parameter('entorno', '')
        self.p = lambda name: self.get_parameter(name).value
        self.classify = FastIntent(self.p('model'))
        self.pending, self.asked = None, 0.0
        self.details = self.create_publisher(String, '/nico/intent/details', 10)  # for debugging
        group = ReentrantCallbackGroup()
        self.client = self.create_client(Extract, self.p('second_opinion'), callback_group=group)
        self.create_service(Extract, 'extract_service', self.serve, callback_group=group)

    def second_opinion(self, text):
        if not self.client.service_is_ready():
            return None
        ready = threading.Event()
        future = self.client.call_async(Extract.Request(interest='acción, lugar y entorno', text=text))
        future.add_done_callback(lambda _: ready.set())
        if not ready.wait(self.p('timeout')):
            self.client.remove_pending_request(future)
            return None
        try:
            data = json.loads(future.result().result)
            return {key: str(data[key]) for key in ('action', 'place', 'environment')}
        except (ValueError, KeyError, TypeError):
            return None  # ERROR_...

    def understand(self, text):
        pending, self.pending = self.pending, None
        if pending and time.monotonic()-self.asked < self.p('answer_time'):
            answer = yes_or_no(text)
            self.seen = dict(respuesta={True: 'sí', False: 'no', None: 'otra cosa'}[answer], pendiente=pending)
            if answer:
                return pending, ''
            if answer is False and len(text.split()) == 1:
                return dict(action='desconocido', place='', environment='unknown'), 'Vale. ¿Qué quieres que haga?'
        begin = time.monotonic()
        small, big = self.classify(text), None
        middle = time.monotonic()
        if small['action'] in ('guiado', 'busqueda') or small['confidence'] < 0.7:
            big = self.second_opinion(text)
        self.seen.update(clasificador=small, clasificador_ms=round(1000*(middle-begin), 1), qwen=big,
                         qwen_ms=round(1000*(time.monotonic()-middle)) if big else None)
        return join(small, big, text)

    def serve(self, request, response):
        if not request.text.strip():
            response.result = 'NONE'
            return response
        begin, self.seen = time.monotonic(), {}
        order, question = self.understand(request.text)
        if self.p('entorno') and order['action'] == 'guiado':
            order = dict(order, environment=self.p('entorno'))
        if question and order['place']:
            self.pending, self.asked = order, time.monotonic()
        result = {key: order[key] for key in ('action', 'place', 'environment')}
        response.result = json.dumps(dict(result, question=question), ensure_ascii=False)
        self.details.publish(String(data=json.dumps(dict(
            texto=request.text, **self.seen, final=json.loads(response.result)), ensure_ascii=False)))
        self.get_logger().info(f'{request.text!r} -> {response.result} ({1000*(time.monotonic()-begin):.0f} ms)')
        return response


def main():
    rclpy.init()
    node = IntentService()
    executor = MultiThreadedExecutor(3)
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
