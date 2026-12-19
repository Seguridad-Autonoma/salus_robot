"""Bounded retries for the SQLite storage plugin in Humble."""


def sqlite_busy(error):
    # rosbag2_py surfaces C++ storage failures as RuntimeError without errno.
    message = str(error).lower()
    return any(token in message for token in (
        "sqlite error (5)", "sqlite error (6)", "database is locked",
        "database table is locked",
    ))


def attempt(operation, wait, warn):
    """Retry only rejected writes on the storage thread. Never retry general I/O."""
    for index, delay in enumerate((.05, .15, .4, None)):
        try:
            operation()
            return True
        except RuntimeError as error:
            if not sqlite_busy(error):
                raise
        if index == 0:
            warn()
        if delay is None or wait(delay):
            return False
