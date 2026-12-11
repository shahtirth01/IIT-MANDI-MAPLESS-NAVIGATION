"""Generate a reviewable odometry command-timeout patch, without touching live files."""
import argparse
import ast
from pathlib import Path

def patch(source):
    marker="        self.angular_z = 0.0\n        self.pose_yaw = 0"
    callback="    def cmd_vel_callback(self, msg):\n"
    loop="            self.current_time = time.time()"
    if any(source.count(x)!=1 for x in (marker,callback,loop)):
        raise ValueError("Unexpected controller source; no patch applied")
    source=source.replace(marker,"        self.angular_z = 0.0\n        self._cmd_lock = threading.RLock()\n        self._last_cmd = None\n        self.pose_yaw = 0")
    # Serialize motor callback and integration velocity snapshots.
    start=source.index(callback)+len(callback)
    end=source.index("    def cal_odom_fun(self):",start)
    body=source[start:end].rstrip("\n")
    source=source[:start]+"        with self._cmd_lock:\n            self._last_cmd = time.monotonic()\n"+"\n".join("    "+line if line.strip() else line for line in body.splitlines())+"\n\n"+source[end:]
    # Stop integrating stale velocity; send zero through the normal callback.
    source=source.replace(loop,"""            with self._cmd_lock:
                if self._last_cmd is not None and time.monotonic()-self._last_cmd >= 0.25:
                    self.cmd_vel_callback(Twist())
                    self._last_cmd = None
                vx, vy, wz = self.linear_x, self.linear_y, self.angular_z
"""+loop)
    for old,new in [
        ("delta_x = self.linear_x * self.dt","delta_x = vx * self.dt"),
        ("delta_y = self.linear_x * self.dt","delta_y = vx * self.dt"),
        ("delta_yaw = self.angular_z * self.dt","delta_yaw = wz * self.dt"),
        ("self.odom.twist.twist.linear.x = self.linear_x","self.odom.twist.twist.linear.x = vx"),
        ("self.odom.twist.twist.linear.y = self.linear_y","self.odom.twist.twist.linear.y = vy"),
        ("self.odom.twist.twist.angular.z = self.angular_z","self.odom.twist.twist.angular.z = wz")]:
        if source.count(old)!=1:
            raise ValueError("Unexpected integration code: "+old)
        source=source.replace(old,new)
    ast.parse(source)
    return source

def main():
    p=argparse.ArgumentParser()
    p.add_argument("source",type=Path)
    a=p.parse_args()
    result=patch(a.source.read_text())
    out=a.source.with_name(a.source.stem+".timeout_preview.py")
    with out.open("x") as f:
        f.write(result)
    print("Preview only:",out)
if __name__=="__main__":
    main()
