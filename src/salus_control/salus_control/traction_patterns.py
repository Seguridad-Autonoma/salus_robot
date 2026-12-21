"""Small, bounded exposure table for comparable Hall rejection rates."""
from collections import Counter


class HallPatterns:
    def __init__(self):
        self.previous = None
        self.bins = {}
        self.skipped = 0

    def add(self, row):
        old, self.previous = self.previous, row
        if (not old or row['delta'] is None or row['boot'] != old['boot']
                or row['epoch'] != old['epoch'] or (row['seq'] - old['seq']) % 65536 != 1
                or max(old['drive_age_ms'], row['drive_age_ms']) > 100 or row['target'] is None
                or old['target'] is None or row['steer_deg'] is None or old['steer_deg'] is None):
            self.skipped += 1
            return
        span = (row['ms'] - old['ms']) % (2**32)
        if not 0 < span <= 3000:
            self.skipped += 1
            return
        if 'switching' in row['flags']:
            phase = 'switch'
        elif row['brake']:
            phase = 'brake'
        elif row['target'] != old['target']:
            phase = 'command_change'
        elif not row['target']:
            phase = 'coast' if row['delta']['ok'] else 'idle'
        else:
            phase = 'reverse' if row['target'] < 0 else 'forward'
        key = phase + ('/steering_change' if abs(row['steer_deg']-old['steer_deg']) >= 2
                       else '/small_change')
        bucket = self.bins.setdefault(key, Counter())
        bucket.update(row['delta'])
        bucket['ms'] += span
        bucket['windows'] += 1

    def flush(self):
        result = {}
        for key, counts in self.bins.items():
            bad = sum(counts[k] for k in ('repeat', 'zero', 'seven', 'jump'))
            total = counts['ok'] + bad
            rate = round(bad*1000/total, 3) if total else None
            result[key] = dict(counts, rejects_per_1000=rate)
        summary = dict(context=result, skipped=self.skipped)
        self.bins = {}
        self.skipped = 0
        return summary
