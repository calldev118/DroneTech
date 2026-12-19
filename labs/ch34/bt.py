"""A small behaviour-tree engine (Section 34.2), about the size of a recipe card.

Every node answers a tick with SUCCESS, FAILURE or RUNNING. Leaves do the work:
Condition asks a question of the blackboard (a dict shared by all nodes); Action
starts something and is then polled until it ends. Composites decide which child to
tick:
    Sequence   ticks children in order; stops at the first that does not succeed.
               memory=True resumes at the running child (a list of jobs);
               memory=False starts again from the first child every tick
               ("reactive": its early conditions are checked on every tick).
    Fallback   ticks children in order; stops at the first that does not fail
               (try plan A, else plan B). It can be reactive too.
A reactive node halts the children it no longer ticks, so a running action that
loses its turn is told to stop. Every change of a node's status is logged with the
blackboard's time, which gives the trace of Lab 34.3.
"""
SUCCESS, FAILURE, RUNNING = "SUCCESS", "FAILURE", "RUNNING"


class Node:
    def __init__(self, name):
        self.name, self.status = name, None
        self.log = None

    def tick(self, bb):
        s = self._tick(bb)
        if s != self.status and self.log is not None:
            self.log.append((round(bb.get("t", 0.0), 2), self.name, s))
        self.status = s
        return s

    def halt(self, bb):
        self.status = None

    def attach(self, log):
        self.log = log
        for c in getattr(self, "children", []):
            c.attach(log)
        return self


class Condition(Node):
    def __init__(self, name, fn):
        super().__init__(name)
        self.fn = fn

    def _tick(self, bb):
        return SUCCESS if self.fn(bb) else FAILURE


class Action(Node):
    """Override start(bb) and poll(bb) -> status; stop(bb) is called on halt."""
    def __init__(self, name):
        super().__init__(name)
        self.running = False

    def _tick(self, bb):
        if not self.running:
            self.running = True
            self.start(bb)
        s = self.poll(bb)
        if s != RUNNING:
            self.running = False
        return s

    def halt(self, bb):
        if self.running:
            self.stop(bb)
            self.running = False
        super().halt(bb)

    def start(self, bb):
        pass

    def poll(self, bb):
        return SUCCESS

    def stop(self, bb):
        pass


class _Composite(Node):
    def __init__(self, name, children, memory):
        super().__init__(name)
        self.children, self.memory, self.i = list(children), memory, 0

    def halt(self, bb):
        for c in self.children:
            c.halt(bb)
        self.i = 0
        super().halt(bb)

    def _run(self, bb, stop_on):
        start = self.i if self.memory else 0
        for k in range(start, len(self.children)):
            s = self.children[k].tick(bb)
            if s == RUNNING:
                for c in self.children[k + 1:]:         # a reactive node stops the rest
                    c.halt(bb)
                self.i = k
                return RUNNING
            if s == stop_on:
                for c in self.children[k + 1:]:
                    c.halt(bb)
                self.i = 0
                return s
        self.i = 0
        return FAILURE if stop_on == SUCCESS else SUCCESS


class Sequence(_Composite):
    def __init__(self, name, children, memory=True):
        super().__init__(name, children, memory)

    def _tick(self, bb):
        return self._run(bb, FAILURE)


class Fallback(_Composite):
    def __init__(self, name, children, memory=False):
        super().__init__(name, children, memory)

    def _tick(self, bb):
        return self._run(bb, SUCCESS)
