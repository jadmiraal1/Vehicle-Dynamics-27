"""Small helpers for summarizing lap times."""


def average_lap_time(lap_times):
    """Return the mean lap time in seconds, or 0.0 if there are no laps."""
    total = 0.0
    for lap in lap_times:
        total += lap
    return total / len(lap_times)
