import json, time
import paho.mqtt.client as mqtt
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import math
import queue

broker = "xxxxx.s1.eu.hivemq.cloud"
username = "xxx"
password = "xxx"

goal_q  = queue.Queue()

def make_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    yaw = math.radians(yaw_deg)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p

def on_connect(cli, userdata, flags, rc, properties=None):
    print("Connected: ", rc)
    cli.subscribe("robot/goal")

def on_message(cli, userdata, msg):
    print(f"Get {msg.topic} --> {msg.payload.decode()}")
    if msg.topic =="robot/goal":
        g = json.loads(msg.payload)
        goal = {"x": float(g["x"]), "y":float(g["y"]),
                "yaw": float(g["yaw"]) }
        goal_q.put(goal)
def main():
    rclpy.init()
    nav = BasicNavigator()

    cli = mqtt.Client()
    cli.tls_set()
    cli.username_pw_set(username, password)

    cli.on_connect = on_connect
    cli.on_message = on_message
    cli.connect(broker, 8883, 60)
    cli.loop_start()

    cli.publish("robot/state", "READY", qos = 1, retain = True)

    try:
        while True:
            g = goal_q.get()
            cli.publish("robot/state","NAVIGATING", qos=1)
            nav.goToPose(make_pose(nav, g["x"], g["y"],g["yaw"]))

            preempted = False
            while not nav.isTaskComplete():
                if not goal_q.empty():
                    preempted = True
                    break
                time.sleep(0.1)
            if preempted:
                continue
            result = nav.getResult()
            if result == TaskResult.SUCCEEDED:
                state = "SUCCEEDED"
            else:
                state = "FAILED"
            print("result: ", state)
            cli.publish("robot/state", state, qos = 1, retain=True)
    except KeyboardInterrupt:
        pass
    cli.loop_stop()
    cli.disconnect()
    rclpy.shutdown()
    print("bye")


if __name__ == '__main__':
    main()
