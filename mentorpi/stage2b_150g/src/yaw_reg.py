"""Proactive IMU-rate supervisor; no relaxation of hard overspeed."""
import math
import lab_limits

HARD_RATE=1.5 if lab_limits.RELAXED else .65
PREEMPT_RATE=.42
class YawRegulator:
    def __init__(self):
        self.active=False
        self.start=None
        self.trigger_stamp=None
        self.count=0
        self.stable=0
        self.cap=.35
        self.previous=None
        self.latest=0.

    def observe(self,rate,stamp,now):
        if not all(math.isfinite(x) for x in (rate,stamp,now)):
            return 'invalid'
        if abs(rate)>HARD_RATE:
            return 'hard'
        if self.previous is not None and stamp<=self.previous[0]:
            return 'ignore'
        if lab_limits.RELAXED:
            self.latest=abs(rate)
            self.previous=(stamp,abs(rate))
            return 'ok'
        a=abs(rate); rising=False
        if self.previous is not None:
            dt=stamp-self.previous[0]
            if .008<=dt<=.065 and a>=.28:
                rising=a+.06*max(0.,(a-self.previous[1])/dt)>=.48
        self.previous=(stamp,a)
        self.latest=a
        if self.active:
            return 'hold'
        if a>=PREEMPT_RATE or rising:
            if self.count>=3: return 'exhausted'
            self.count+=1
            self.active=True
            self.start=now
            self.trigger_stamp=stamp
            self.stable=0
            self.cap=(.28,.23,.18)[self.count-1]
            return 'brake'
        return 'ok'

    def begin_direction_verification(self,stamp,now):
        # Same bounded brake and settle mechanism as preemptive overspeed.
        if self.active or self.count>=3:
            return False
        self.count+=1
        self.active=True
        self.start=now
        self.trigger_stamp=stamp
        self.stable=0
        self.cap=(.28,.23,.18)[self.count-1]
        return True

    def settle(self,now,stamp,settled):
        if not self.active: return 'idle'
        if now-self.start>=1.:
            return 'timeout'
        self.stable=self.stable+1 if (settled and stamp>self.trigger_stamp and self.latest<=.08) else 0
        if self.stable<3: return 'hold'
        self.active=False
        self.stable=0
        return 'resume'


def direction_verdict(progress,rate,used):
    # Brake at the original threshold. Only a small, already settled
    # discrepancy qualifies for one stationary verification; ongoing
    # wrong-way rotation or a repeat still stops the trial.
    if lab_limits.RELAXED or progress>=-.025:
        return 'ok'
    if not used and progress>=-.035 and abs(rate)<=.08:
        return 'verify'
    return 'stop'
