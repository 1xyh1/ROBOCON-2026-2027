#!/usr/bin/env python3
"""Single-BR scenario replay. Run only in simulation."""
import argparse
import json
from pathlib import Path
import subprocess
import time

import rclpy
from br_skills import BrSkills
import field_points as fp

ASSETS = Path(__file__).with_name('match_ai')
IDS = dict(zip(
    'R1 R2 B1 B2 C1 C2 H1 H2 H3 H4'.split(),
    'L1_1 L1_2 L1_5 L1_6 L1_3 L1_4 L2_1 L2_3 L2_2 L2_4'.split(),
))


class Interrupted(Exception):
    """The replay reached a changed target or the match deadline."""


class ReplaySkills(BrSkills):
    guard = None

    def _dwell(self, task):
        if self.guard:
            self.guard()
        super()._dwell(task)
        if self.guard:
            self.guard()


class Replay:
    def __init__(self, node, scenario, rpc, output):
        self.node, self.rpc, self.output = node, rpc, output
        self.scenario = scenario
        self.state = self.call(op='init', scenario=scenario)
        self.events = iter(scenario['events'])
        self.pending = next(self.events, None)
        self.started = time.monotonic()
        self.active = None
        self.cancelled = False
        self.result = None
        self.event_version = 0
        self.trace = []
        self.navigation_cooldowns = {}
        self.timer = node.create_timer(.2, self.on_tick)

    def call(self, **message):
        self.rpc.stdin.write(json.dumps(message) + '\n')
        self.rpc.stdin.flush()
        line = self.rpc.stdout.readline()
        if not line:
            raise RuntimeError('推理进程已退出')
        reply = json.loads(line)
        if 'error' in reply:
            raise RuntimeError(reply['error'])
        return reply

    def sync_towers(self):
        for tower in self.state['towers']:
            live = self.node.towers[IDS[tower['id']]]
            live.update(base=bool(tower['base']), middle=bool(tower['mid']), cap=tower['cap'],
                        base_owner=tower['base'], middle_owner=tower['mid'])
        self.node.unlocked = self.state['teams']['red']['unlocked']
        self.node.stone_placed = bool(self.state['stoneWinner'])

    def log_event(self, item):
        event = item['event']
        kind = event['kind']
        side = '对手' if kind in ('tower', 'enemy_delivery', 'stone_placed') else '我方'
        if kind == 'tower':
            pieces = []
            for key, label in (('base', '塔基'), ('mid', '中段'), ('cap', '塔顶')):
                if key in event and event[key]:
                    face = {'red':'红', 'blue':'蓝', 'neutral':'双色'}[event[key]]
                    pieces.append(f'{label}={face}')
            detail = f"{event['target']} " + ('、'.join(pieces) or '移除部件')
        elif kind == 'supply':
            detail = f"交接区补料，大地 +{event.get('block',0)}、天空 +{event.get('cap',0)}"
        elif kind == 'enemy_delivery':
            detail = f"完成 {event['count']} 件搬运"
        else:
            detail = '安放五色石' if kind == 'stone_placed' else '可交接五色石'
        status = '已更新' if item['applied'] else '前提未满足，已跳过'
        print(f"[{event['at']:03d}s][{side}进度] {detail} · {status}", flush=True)

    def update(self, rank=False):
        self.state['time'] = min(180, int(time.monotonic() - self.started))
        events = []
        while self.pending and self.pending['at'] <= self.state['time']:
            events.append(self.pending)
            self.trace.append({'scheduled_event': self.pending})
            self.pending = next(self.events, None)
        if events:
            self.event_version += 1
        br = self.state['robots']['redBR']
        x, y = fp.map_to_nominal(*self.node.pose[:2])
        br['pos'] = [5500-y, 5500+x]
        br['enteredL1'] = self.node.entered_l1_once or self.node.layer in ('l1', 'l2')
        br['held'] = {kind: self.node.cargo.count(kind) for kind in ('block', 'cap')}
        br['stone'] = 'stone' in self.node.cargo
        old_towers = self.state['towers']
        reply = self.call(op='update', state=self.state, events=events,
                          action=self.active, skipRank=not rank)
        self.state = reply['state']
        # Only write objects affected by injected events. BR commands own local mutations.
        for before, after in zip(old_towers, self.state['towers']):
            if before != after:
                live = self.node.towers[IDS[after['id']]]
                live.update(base=bool(after['base']), middle=bool(after['mid']),
                            cap=after['cap'], base_owner=after['base'], middle_owner=after['mid'])
        self.node.unlocked = self.state['teams']['red']['unlocked']
        self.node.stone_placed = bool(self.state['stoneWinner'])
        self.result = reply
        for item in reply['eventResults']:
            self.trace.append({'event_result':item})
            self.log_event(item)
        if events:
            scores = reply['score']
            print(f"[{self.state['time']:03d}s][比分] 红 {scores['red']['total']} : 蓝 {scores['blue']['total']}", flush=True)
        return reply

    def on_tick(self):
        # Skill methods spin this node themselves. Keep updates in that same thread.
        if self.pending and self.pending['at'] <= time.monotonic()-self.started or time.monotonic()-self.started >= 180:
            reply = self.update()
            if not reply['valid'] or self.state['time'] >= 180:
                self.cancelled = True
                # Let a running Nav2 goal settle before a new skill starts.

    def guard(self):
        reply = self.update()
        if self.cancelled or not reply['valid'] or self.state['time'] >= 180:
            raise Interrupted('目标前提变化或终场')

    def skill(self, method, *args):
        self.guard()
        arguments = ', '.join(map(str,args))
        print(f"[{self.state['time']:03d}s][我方执行] {method}({arguments})", flush=True)
        self.node.nav_timeout = min(self.nav_timeout, max(1, 180-self.state['time']))
        feedback = getattr(self.node, method)(*args)
        feedback['completed_at'] = min(180, int(time.monotonic()-self.started))
        self.trace.append({'at':self.state['time'], 'method':method, 'args':args, 'feedback':feedback})
        detail = feedback.get('reason') or ''
        if feedback.get('waypoint'):
            detail = f"{feedback['waypoint']} · {detail}"
        print(f"[{feedback['completed_at']:03d}s][我方结果] {method} · {feedback['status']} · {detail}", flush=True)
        return feedback['status']=='SUCCEEDED'

    def layer(self, wanted):
        if self.node.layer != wanted:
            method = 'climb_to_l2' if wanted == 'l2' else 'descend_to_l1'
            if not self.skill(method):
                return False
        return self.node.layer == wanted

    def execute(self, action):
        kind, target = action['kind'], action['towerId']
        if kind == 'wait':
            version = self.event_version
            deadline = time.monotonic() + action['seconds']
            while time.monotonic() < deadline and version == self.event_version:
                self.guard()
                rclpy.spin_once(self.node, timeout_sec=.2)
            feedback = self.node.observe_or_wait('TRANSFER_RED', 0.0)
            self.trace.append({'at':self.state['time'], 'method':'observe_or_wait', 'feedback':feedback})
            return feedback['status']=='SUCCEEDED'
        if kind == 'coordinateStone':
            if self.layer('l1') and self.skill('receive_stone_direct','TRANSFER_RED'):
                self.state['stoneOffered'] = False
                self.state['teams']['red']['delivered'] += 1
                return True
            return False
        if kind == 'placeStone':
            if self.layer('l2') and self.skill('place_stone','CENTER'):
                self.state['stoneWinner'] = 'red'
                return True
            return False
        if kind == 'build' and not action['fromHeld']:
            item = action['item']
            if not self.layer('l1') or not self.skill('pick_cap_from_transfer' if item=='cap' else 'pick_block_from_transfer','TRANSFER_RED'):
                return False
            self.state['teams']['red']['inventory'][item] -= 1
        if not self.layer(target.split('_')[0].lower()):
            return False
        if kind == 'flip':
            success = self.skill('flip_cap', target, 'red')
        else:
            method = {'base':'place_base','mid':'place_middle','cap':'place_cap'}[action['piece']]
            success = self.skill(method,target)
        if success:
            tower = next(t for t in self.state['towers'] if IDS[t['id']]==target)
            tower['cap' if kind=='flip' else action['piece']] = 'red'
        return success

    def run(self):
        self.nav_timeout = self.node.nav_timeout
        self.node.guard = self.guard
        self.sync_towers()
        print(f"[000s][场景] {self.scenario['id']} · {self.scenario['summary']}", flush=True)
        try:
            if self.node.layer == 'ground' and not self.skill('enter_l1'):
                raise RuntimeError('BR 未能进入 L1，请检查 Nav2 和分层地图')
            while rclpy.ok() and self.state['time'] < 180:
                ranked = self.update(rank=True)['ranked']
                if self.state['time'] >= 180:
                    break
                ranked = [a for a in ranked if self.navigation_cooldowns.get(
                    (a['kind'], a['towerId'], a.get('piece')), 0) <= self.state['time']]
                if not ranked:
                    rclpy.spin_once(self.node, timeout_sec=.2)
                    continue
                self.active = ranked[0]
                self.trace.append({'at':self.state['time'], 'selected':self.active,'ranked':ranked})
                print(f"[{self.state['time']:03d}s][我方决策] 选 {self.active['label']} · "
                      f"预计终场分差 {self.active['prediction']:+.1f} · 估计 {self.active['seconds']} 秒", flush=True)
                for a in ranked[1:3]:
                    print(f"      备选 {a['label']} · {a['prediction']:+.1f}", flush=True)
                try:
                    ok = self.execute(self.active)
                    if not ok:
                        key = (self.active['kind'], self.active['towerId'], self.active.get('piece'))
                        retry_at = int(time.monotonic()-self.started)+12
                        self.navigation_cooldowns[key] = retry_at
                        self.trace.append({'deferred':key,'retry_after':retry_at})
                        rclpy.spin_once(self.node, timeout_sec=.2)
                except Interrupted as exc:
                    self.trace.append({'at':self.state['time'], 'invalidated':str(exc)})
                    print(f"[{self.state['time']:03d}s][重新判断] {exc}", flush=True)
                finally:
                    self.active = None
                    self.cancelled = False
        finally:
            self.node.guard = None
            self.node.destroy_timer(self.timer)
            self.node.stop_match()
            result = self.update()
            complete = self.state['time'] == 180
            report = dict(id=self.scenario['id'], score=result['score'],
                          result=result['result'] if complete else None,
                          elapsed=self.state['time'], complete=complete, trace=self.trace)
            self.output.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf8')
            red = report['score']['red']['total']
            blue = report['score']['blue']['total']
            label = '终场' if complete else '提前中止'
            print(f"[{report['elapsed']:03d}s][{label}] 红 {red} : 蓝 {blue} · 报告 {self.output}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario')
    parser.add_argument('--output',type=Path,default=Path('match_ros.json'))
    args, ros = parser.parse_known_args()
    scenario = next((s for s in json.loads((ASSETS/'scenarios.json').read_text(encoding='utf8'))['scenarios']
                     if s['id']==args.scenario), None)
    if scenario is None:
        parser.error('场景编号必须在 S01 到 S64 之间')
    rclpy.init(args=ros)
    node = ReplaySkills()
    try:
        if node.team != 'red':
            parser.error('首版回放以红方 BR 为我方')
        with subprocess.Popen(['node',str(ASSETS/'replay.cjs'),'--rpc'], stdin=subprocess.PIPE,
                              stdout=subprocess.PIPE, text=True, encoding='utf8') as rpc:
            try:
                Replay(node,scenario,rpc,args.output).run()
            finally:
                rpc.stdin.close()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
