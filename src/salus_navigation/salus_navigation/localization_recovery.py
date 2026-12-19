"""Evidence required to clear a navigation hold after GNSS recovery."""


def guard_values(message):
    for status in message.status:
        if status.name == "salus/gnss_guard":
            return {item.key: item.value for item in status.values}
    return {}


def recovered(values, stamp_ns: int, cleared_ns: int, now_ns: int) -> bool:
    """Only accept a new sample after the falling edge of pause_due."""
    return (
        0 <= cleared_ns < stamp_ns <= now_ns
        and now_ns - stamp_ns <= 500_000_000
        and values.get("mode") == "active"
        and values.get("state") == "TRACKING"
        and values.get("route_ready") == "True"
        and values.get("pause_latched") == "False"
        and values.get("stationary") == "True"
    )
