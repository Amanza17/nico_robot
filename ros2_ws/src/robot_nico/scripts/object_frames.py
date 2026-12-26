"""Observation TFs, not persistent tracked object identities."""
import re
from geometry_msgs.msg import TransformStamped


def object_frames(message):
    transforms = []
    for index, detection in enumerate(message.detections):
        if not detection.results:
            continue
        result = max(detection.results, key=lambda item: item.hypothesis.score)
        label = re.sub('[^a-z0-9_]', '_', result.hypothesis.class_id.lower()).strip('_')
        if not label:
            continue
        transform = TransformStamped()
        transform.header = detection.header
        transform.child_frame_id = f'observed/{label}_{index}'
        p = detection.bbox.center.position
        transform.transform.translation.x = p.x
        transform.transform.translation.y = p.y
        transform.transform.translation.z = p.z
        transform.transform.rotation = detection.bbox.center.orientation
        transforms.append(transform)
    return transforms
