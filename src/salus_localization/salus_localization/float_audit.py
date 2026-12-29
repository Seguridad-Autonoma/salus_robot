"""Passive, per-episode evidence. No authority over admission or pause."""
import math


class FloatAudit:
    def __init__(self):
        self.start = None
        self.ended = None
        self.positions = self.headings = self.goal_positions = 0

    def update(self, now, values, *, floating, fixed):
        """Emit one bounded snapshot on significant edges and every 30 s."""
        if not floating and self.start is None:
            return None
        opening = floating and (self.start is None or self.ended is not None)
        if opening:
            self.start = self.last_report = now
            self.ended = None
            self.positions = self.headings = self.goal_positions = 0
            self.peak_distance = 0.
            self.peak_error = self.return_error = None
            self.admission = None
            self.reasons = set()
            self.paused = self.published = self.eligible = False
            self.first_position = None
            self.last_gate = 'unknown'
        event = None
        if self.ended is None and not floating:
            self.ended = now
            event = 'END'
        elif self.ended is None:
            self.peak_distance = max(self.peak_distance, values['unverified_distance_m'])
            gate = self.last_gate = values['float_reason']
            if self.positions and not self.published:
                self.first_position = round(now-self.start, 3)
            if values['route_ready'] and self.admission is None:
                self.admission = round(now-self.start, 3)
            if opening:
                event = 'START'
            elif values['pause_latched'] and not self.paused:
                event = 'PAUSE'
            elif self.positions and not self.published:
                event = 'POSITION'
            elif values['float_navigation'] != self.eligible:
                event = 'ELIGIBLE' if values['float_navigation'] else 'REVOKED'
            elif gate not in self.reasons and gate not in ('collecting_status', 'collecting_fixes'):
                event = 'REJECT'
            elif now-self.last_report >= 30.:
                event = 'UPDATE'
            self.reasons.add(gate)
            self.eligible = values['float_navigation']
            self.published = bool(self.positions)
        elif fixed and values['state'] == 'TRACKING' and not values['pause_latched']:
            event = 'TRACKING'
        elif values['pause_latched'] and not self.paused:
            event = 'PAUSE'
        elif now-self.ended >= 600.:
            event = 'UNRESOLVED'
        self.paused |= values['pause_latched']
        if not event:
            return None
        self.last_report = now
        snapshot = {
            'float_event': event, 'episode_ns': int(self.start*1e9),
            'duration_s': round((self.ended if self.ended is not None else now)-self.start, 3),
            'elapsed_s': round(now-self.start, 3), 'float_positions': self.positions,
            'float_headings': self.headings, 'first_position_s': self.first_position,
            'goal_positions': self.goal_positions, 'first_ready_s': self.admission,
            'fixed_residual_m': self.return_error,
            'peak_unverified_m': round(self.peak_distance, 3), 'peak_residual_m': self.peak_error,
            'ever_paused': self.paused, 'last_float_reason': self.last_gate,
        }
        if self.ended is not None:
            snapshot['outcome'] = ('pause_observed' if self.paused else
                                   'published_on_goal' if self.goal_positions else
                                   'published' if self.positions else 'no_position')
        if event in ('TRACKING', 'UNRESOLVED'):
            self.start = None
        return snapshot

    def position(self, residual, goal=False):
        self.positions += 1
        self.goal_positions += int(goal is True)
        if residual is not None and math.isfinite(residual):
            self.peak_error = round(max(self.peak_error or 0., residual), 3)
