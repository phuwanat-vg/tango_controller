import json, time
import paho.mqtt.client as mqtt

broker = "xxxxx.s1.eu.hivemq.cloud"
username = "xxx"
password = "xxx"


def on_connect(cli, userdata, flags, rc, properties=None):
    print("Connected: ", rc)
    cli.subscribe("robot/command")

def on_message(cli, userdata, msg):
    print(f"Get {msg.topic} --> {msg.payload.decode()}")

def main():
    cli = mqtt.Client()
    cli.tls_set()
    cli.username_pw_set(username, password)

    cli.on_connect = on_connect
    cli.on_message = on_message
    cli.connect(broker, 8883, 60)
    cli.loop_start()

    try:
        while True:
            goal = {"x": 2.0, "y": 1.0, "yaw": 0.0}
            cli.publish("robot_stat", json.dumps(goal), qos=1)
            print(f"-> sent {goal}")
            time.sleep(2)

    except KeyboardInterrupt:
        cli.loop_stop()
        cli.disconnect()
        print("bye")


if __name__ == '__main__':
    main()
