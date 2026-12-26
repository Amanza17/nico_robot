"""Short walk along the real street of the outdoor scene, only to be watched.

  python3 city_walk.py NAME OUTPUT_DIR [seconds]
Google does not allow machine analysis of its 3D tiles, so nothing here uses a camera, the LiDAR or a
detector: the robot follows a straight line with its own simulated pose. Keep the attribution in the video.
"""
import json
import sys

from geometry_msgs.msg import Twist

from isaac_mission import Mission

name, output, seconds = sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 22.0
mission = Mission(name, output, seconds+10)
result = dict(success=False, target='paseo')
try:
    mission.isaac('--scene', 'out', '--tiles', '--no-camera', '--chase=-4.2,-1.6,2.3')
    drive = mission.node.create_publisher(Twist, '/cmd_vel', 10)
    mission.until(lambda: mission.pose, 220, 'Isaac publishes the robot pose')
    start = mission.now()

    def step():
        _, y, yaw, _ = mission.pose
        command = Twist()
        if 1.5 < mission.now()-start < seconds-1.5:
            command.linear.x, command.angular.z = 0.6, max(-0.6, min(0.6, -1.2*yaw-0.4*y))
        drive.publish(command)
    mission.node.create_timer(0.05, step)
    mission.until(lambda: mission.now()-start > seconds or mission.pose[3] < 0.18, 400, 'walk finished')
    result.update(success=mission.pose[3] > 0.18, start=start, end=mission.now(), final=mission.pose)
except Exception as error:  # pylint: disable=broad-except
    result['error'] = str(error)
finally:
    mission.close(**result)
print(json.dumps(result))
