"""Plans: combining actions, recovering from failures and reacting to fluents.

The Lisp tutorial wrote its plans as functions that performed one designator after the other.
PyCRAM builds a plan as a *tree*: language expressions (sequence, repeat, monitor, ...) are the
inner nodes, designators the leaves. The tree is built first and performed afterwards, and
every node records its status, its result and, when it failed, the reason.

==================================================  ===========================================
Lisp (CRAM plan language)                           Python (PyCRAM)
==================================================  ===========================================
``(seq a b)``, or one ``exe:perform`` after another  ``SequentialPlan(a, b)``
``(loop repeat n do ...)``                          a Python loop (see :func:`shuttle_plan`)
``(pursue (wait-for fluent) plan)``                 ``MonitorPlan(fluent, plan)``
``(with-failure-handling ((failure (e) ...)) ...)``  ``try: ... except PlanFailure:``
``(next-solution designator)`` + ``(retry)``        :func:`perform_next_solution`
==================================================  ===========================================

Note: PyCRAM's ``TryInOrderPlan`` performs *every* child and succeeds if one did, unlike
``try-in-order`` in Lisp, which stops at the first success. For "this, or else that", give the
designator all the alternatives and use :func:`perform_next_solution`.
"""

from pycram.failures import PlanFailure
from pycram.fluent import Fluent
from pycram.language import MonitorPlan, SequentialPlan
from pycram.ros import loginfo

from module11_pycram.action_designators import (DemoAction, GoHomeAction, PickAction,
                                                 PlaceAction)


class NoSolutionLeft(PlanFailure):
    """Every solution of a designator failed."""


def perform_next_solution(plan, failure_type=PlanFailure, max_tries=10):
    """Perform ``plan``; on ``failure_type`` perform it again with the designator's next solution.

    This is the CRAM pattern::

        (with-failure-handling
            ((pose-unreachable (e)
               (declare (ignore e))
               (when (setf ?designator (next-solution ?designator))
                 (retry))))
          (exe:perform ?designator))

    A PyCRAM action node resolves its description anew each time it is performed: the first time
    to the first combination of parameter values, then to the next one.

    :param plan: an action description with several values for a parameter, e.g.
        ``PickAction.description([pose_a, pose_b])``
    :raises NoSolutionLeft: when every solution failed (the last failure is its cause)
    """
    last_failure = None
    for attempt in range(1, max_tries + 1):
        try:
            return plan.perform()
        except StopIteration:
            break
        except failure_type as failure:
            last_failure = failure
            loginfo(f'Attempt {attempt} failed ({failure}); trying the next solution.')
    raise NoSolutionLeft(f'no solution of {plan.root} succeeded') from last_failure


def pick_first_reachable(sources):
    """Pick the first brick of ``sources`` (brick poses) that the arm can reach."""
    return perform_next_solution(PickAction.description(list(sources)))


def pick_and_place_plan(source, destination):
    """The plan of ``PickAndPlaceAction`` written as a sequence: pick, then place."""
    return SequentialPlan(PickAction.description(source), PlaceAction.description(destination))


def shuttle_plan(a, b, times=2):
    """Carry a brick from ``a`` to ``b`` and back, ``times`` times, then go home.

    The repetitions are built in Python, not with ``RepeatPlan``: a repeat performs the *same*
    action node again, and an action node resolves to its *next* solution each time it is
    performed, so with one solution the second round would fail (``StopIteration``).
    ``RepeatPlan`` suits motions and code (``CodePlan``), whose nodes can run again.
    """
    rounds = [description
              for _ in range(times)
              for description in (PickAction.description(a), PlaceAction.description(b),
                                  PickAction.description(b), PlaceAction.description(a))]
    return SequentialPlan(*rounds, GoHomeAction.description())


def interruptible_demo(stop):
    """The demo, stopped as soon as the fluent ``stop`` becomes true (``pursue`` in Lisp).

    :param stop: a :class:`~pycram.fluent.Fluent`, or a function returning True to stop
    :return: the plan; perform it, then look at its root's status (INTERRUPTED or SUCCEEDED)
    """
    if not isinstance(stop, Fluent):
        stop = Fluent(stop)
    return MonitorPlan(stop, DemoAction.description())


def print_plan(plan, node=None, depth=0):
    """Print the plan tree with the status of every node (indented by depth)."""
    node = plan.root if node is None else node
    print(f'{"  " * depth}{node!r}  [{node.status.name}]'
          + (f'  reason: {node.reason}' if getattr(node, 'reason', None) else ''))
    for child in node.children:
        print_plan(plan, child, depth + 1)
