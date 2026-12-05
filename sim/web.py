#!/usr/bin/env python3
"""Веб-панель: http://localhost:8000"""
import json
import os
import subprocess
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rospy
from mavros_msgs.srv import CommandLong
from std_msgs.msg import Empty, String

HERE = os.path.dirname(os.path.abspath(__file__))
records = {}
process = None


def running():
    return process is not None and process.poll() is None


def on_record(msg):
    r = json.loads(msg.data)
    records[(r["tower_id"], r["number"])] = r


def command(name):
    global process
    if name == "start" and not running():
        records.clear()
        print("run: python3 sim/mission.py", flush=True)
        process = subprocess.Popen([sys.executable, os.path.join(HERE, "mission.py")])
    elif name == "stop":
        stop_pub.publish(Empty())
    elif name == "kill":
        if running():
            process.kill()
        # принудительный дизарм (MAV_CMD_COMPONENT_ARM_DISARM, 21196)
        rospy.ServiceProxy("mavros/cmd/command", CommandLong)(command=400, param1=0, param2=21196)


def state():
    wires = []
    path = os.path.join(HERE, "..", "wires.json")
    if os.path.exists(path):
        with open(path) as fh:
            wires = json.load(fh)
    return {"running": running(), "wires": wires,
            "insulators": [records[k] for k in sorted(list(records))]}


class Handler(BaseHTTPRequestHandler):
    def reply(self, body, kind):
        self.send_response(200)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.end_headers()
        self.wfile.write(body.encode())

    def do_GET(self):
        if self.path == "/state":
            self.reply(json.dumps(state()), "application/json")
        else:
            with open(os.path.join(HERE, "index.html"), encoding="utf-8") as fh:
                self.reply(fh.read(), "text/html")

    def do_POST(self):
        command(self.path.strip("/"))
        self.reply("ok", "text/plain")

    def log_message(self, *args):
        pass


if __name__ == "__main__":
    rospy.init_node("lep_web")
    stop_pub = rospy.Publisher("/mission/stop", Empty, queue_size=1)
    rospy.Subscriber("/insulators", String, on_record)
    print("Откройте http://localhost:8000")
    ThreadingHTTPServer(("127.0.0.1", 8000), Handler).serve_forever()
