"""Local, single-use operator gate for the supervised straight trial."""
import select
import sys


def read_line():
    if not sys.stdin.isatty():
        raise RuntimeError('interactive terminal required')
    if not select.select([sys.stdin],[],[],0)[0]:
        return None
    line = sys.stdin.readline()
    if not line:
        raise KeyboardInterrupt
    return line.strip()


class StartGate:
    def __init__(self):
        self.clear()

    def clear(self):
        self.ready_at = None
        self.requested = None

    def poll(self,now):
        line = read_line()
        if line=='START':
            if self.ready_at is not None and 0<=now-self.ready_at<=.18:
                self.requested = now
            else:
                print('WAIT | START ignored. Wait for READY.',flush=True)

    def confirm(self,now):
        # Called only on a newly accepted scan after three consecutive passes.
        if self.ready_at is None or not 0<=now-self.ready_at<=.18:
            self.clear()
            print('READY | type START and press Enter to move | Ctrl+C cancels',flush=True)
        self.ready_at = now
        if self.requested is not None:
            age = now-self.requested
            self.requested = None
            if 0<=age<=.18:
                self.clear()
                return True
            print('START expired. Type START again when ready.',flush=True)
        return False
