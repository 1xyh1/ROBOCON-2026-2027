"""Pure transition policy: sample continuity, simulation time and hysteresis."""
import math


class Thresholds:
    def __init__(self,ground_to_l1=0.34,up_to_l2=0.78,down_from_l1=0.26,down_from_l2=0.72):
        self.ground_to_l1=ground_to_l1
        self.up_to_l2=up_to_l2
        self.down_from_l1=down_from_l1
        self.down_from_l2=down_from_l2
        if not (0<down_from_l1<ground_to_l1<down_from_l2<up_to_l2<1.2):
            raise ValueError('Thresholds must satisfy 0<down_from_l1<ground_to_l1<down_from_l2<up_to_l2')


def target_layer(current,z,thresholds=None):
    t=thresholds or Thresholds()
    if current=='ground':
        return 'l2' if z>t.up_to_l2 else ('l1' if z>t.ground_to_l1 else current)
    if current=='l1':
        return 'l2' if z>t.up_to_l2 else ('ground' if z<t.down_from_l1 else current)
    # current=='l2'
    return 'ground' if z<t.down_from_l1 else ('l1' if z<t.down_from_l2 else current)


class LayerGate:
    def __init__(self,current,stable=0.8,min_samples=5,max_gap=0.3,cooldown=1.0,thresholds=None):
        self.current=current
        self.stable=stable
        self.min_samples=min_samples
        self.max_gap=max_gap
        self.cooldown=cooldown
        self.thresholds=thresholds or Thresholds()
        self.last_stamp=None
        self.until=-math.inf
        self.reset()

    def reset(self):
        self.candidate=None
        self.started=None
        self.samples=0
        self.ready=None

    def commit(self,layer,stamp):
        self.current=layer
        self.until=stamp+self.cooldown
        self.reset()

    def ingest(self,z,stamp):
        if not math.isfinite(z) or not math.isfinite(stamp) or not -0.1<=z<=1.2:
            self.reset()
            return
        if self.last_stamp is not None:
            delta=stamp-self.last_stamp
            if delta<=0 or delta>self.max_gap+1e-9:
                self.reset()
                if delta<0: self.until=-math.inf
                self.last_stamp=stamp
                return
        self.last_stamp=stamp
        if stamp<self.until:
            self.reset()
            return
        layer=target_layer(self.current,z,self.thresholds)
        if layer==self.current:
            self.reset()
            return
        if layer!=self.candidate:
            self.candidate=layer
            self.started=stamp
            self.samples=0
            self.ready=None
        self.samples+=1
        if stamp-self.started>=self.stable and self.samples>=self.min_samples:
            self.ready=layer
