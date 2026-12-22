"""Settings shared by the real and simulated Nav2 launches."""
from math import isfinite


def direct_settings(params):
    """Copy Smac settings and apply only the optional direct search budget."""
    direct = params["GridBased"].copy()
    probe = params.get("DirectCandidate", {})
    if "max_planning_time" in probe:
        budget = probe["max_planning_time"]
        if (type(budget) not in (float, int) or not isfinite(budget)
                or not 0 < budget <= direct["max_planning_time"]):
            raise ValueError("DirectCandidate.max_planning_time must be positive and within GridBased budget")
        direct["max_planning_time"] = float(budget)
    return direct
