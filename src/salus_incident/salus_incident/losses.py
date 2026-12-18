"""Bounded counters. Recorder holds byte_lock during updates and handoff."""
from collections import Counter

from .costmaps import FULL_COSTMAPS, PATCHES


class Losses:
    def __init__(self):
        self.counts = Counter()
        # Immutable snapshots travel with queue entries. Dropping a map must
        # invalidate the chain only AFTER already queued messages are consumed.
        self.epochs = dict.fromkeys(FULL_COSTMAPS, 0)

    def add(self, topic, reason):
        self.counts[topic, reason] += 1
        base = PATCHES.get(topic, topic)
        if base in self.epochs:
            self.epochs = {**self.epochs, base: self.epochs[base] + 1}

    def drain(self):
        totals = Counter()
        reasons = {}
        for (topic, reason), count in self.counts.items():
            totals[topic] += count
            reasons.setdefault(topic, {})[reason] = count
        self.counts.clear()
        return dict(totals), reasons
