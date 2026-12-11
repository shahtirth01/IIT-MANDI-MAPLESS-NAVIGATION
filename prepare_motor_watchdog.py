"""Prepare a reversible motor-driver watchdog patch; never starts motors or ROS.
Apply only with robot power isolated and driver stopped. Verify installed module
and restart using the normal manufacturer procedure before bench testing.
"""
import argparse
import ast
from pathlib import Path

def patch(source):
    old = """    def set_motor_state(self, msg):
        data = []
        for i in msg.data:
            data.extend([[i.id, i.rps]])
        self.board.set_motor_speed(data)
"""
    new = """    def set_motor_state(self, msg):
        data = [[i.id, i.rps] for i in msg.data]
        if sorted(i[0] for i in data) != [1, 2, 3, 4] or not all(math.isfinite(i[1]) for i in data):
            self.board.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])
            self._motor_last_command = None
            return
        self.board.set_motor_speed(data)
        self._motor_last_command = time.monotonic()

    def _motor_watchdog(self):
        if self._motor_last_command is not None and time.monotonic() - self._motor_last_command >= 0.30:
            self.board.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])
            self._motor_last_command = None
            self.get_logger().warn('Motor command timeout: zero speed sent')
"""
    marker = "        self.clock = self.get_clock()"
    if source.count(old) != 1 or source.count(marker) != 1:
        raise ValueError("Driver source differs from reviewed version; no patch applied")
    if "_motor_watchdog" in source:
        raise ValueError("Watchdog already present")
    out = source.replace(old,new).replace(marker,
        "        self._motor_last_command = None\n"
        "        self._motor_watchdog_timer = self.create_timer(0.05, self._motor_watchdog)\n"+marker)
    ast.parse(out)
    return out

def main():
    p=argparse.ArgumentParser()
    p.add_argument("source",type=Path)
    args=p.parse_args()
    out=args.source.with_name(args.source.stem+".watchdog_preview.py")
    with out.open("x") as f:
        f.write(patch(args.source.read_text()))
    print("Preview only:",out)
    print("Original driver unchanged. Review diff and test with wheels raised before deployment.")
if __name__=="__main__":
    main()
