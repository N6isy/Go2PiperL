"""Read-only sensor receive/unique-stamp diagnostics, with bounded state."""
class SensorFeedHealth:
    def __init__(self):
        self.count = 0
        self.last_receive = None
        self.last_unique = None
        self.last_stamp = None
        self.max_gap = 0.
        self.duplicate_or_older = 0
        self.points = 0

    def observe(self, stamp, points, now):
        if self.last_receive is not None:
            self.max_gap = max(self.max_gap, now-self.last_receive)
        self.count += 1
        self.last_receive = now
        self.points = points
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.duplicate_or_older += 1
        else:
            self.last_unique = now
            self.last_stamp = stamp

    def snapshot(self, now):
        def age(value):
            return None if value is None else round(max(0., now-value), 3)
        return {'messages': self.count, 'receive_age_s': age(self.last_receive),
                'unique_age_s': age(self.last_unique), 'max_receive_gap_s': round(self.max_gap, 3),
                'duplicate_or_older': self.duplicate_or_older, 'points': self.points}
