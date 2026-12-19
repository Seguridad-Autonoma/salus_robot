"""Write progress, measured by the bridge independently of recorder liveness."""


class WriteWatch:
    def __init__(self, now):
        self.deadline = now + 10.
        self.alarmed = False

    def update(self, now, progress=None):
        if progress is True:
            self.deadline = now + 5.
        stalled = progress is False or now >= self.deadline
        if stalled == self.alarmed or (self.alarmed and progress is None):
            return None
        self.alarmed = stalled
        return "INCIDENT_WRITE_STALLED" if stalled else "INCIDENT_WRITE_RESUMED"


def notice(code, timestamp_ms):
    failed = code == "INCIDENT_WRITE_STALLED"
    text = ("Grabación de incidentes sin confirmar. Pueden faltar datos de navegación."
            if failed else "El grabador de incidentes volvió a escribir.")
    event = dict(component="incident_recorder", code=code, text=text,
                 level="error" if failed else "info", timestamp=timestamp_ms)
    return dict(op="nav_event", component=event["component"], code=code, message=text,
                severity=2 if failed else 0, details=[], event=event)
