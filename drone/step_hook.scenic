"""A monitor that lets ordinary Python code run once per simulation step.

Scenic owns the simulation loop, so anything that must happen every step
(logging the drone, checking for a crash) has to be called from inside it.
Both drone scenarios use this one monitor instead of each writing their own.

The callback is a Python function taking the running simulation; when it
returns True the simulation ends.
"""

monitor StepHook(callback):
    while True:
        if callback is not None and callback(simulation()):
            terminate
        wait
