"""Fluents: variables whose changes other threads can wait for.

Python counterpart of the CRAM fluents used by the Lisp tutorial:

==============================================  ============================================
Lisp (cram-language)                            Python (this module)
==============================================  ============================================
``(make-fluent :name :turtle-pose)``            ``Fluent(name='turtle-pose')``
``(setf (value fluent) msg)``                   ``fluent.set(msg)``
``(value fluent)``                              ``fluent.value``
``(fl-funcall #'f fluent)``                     ``fluent.derive(f)``
``(< (fl-funcall ...) threshold)``              ``fluent.derive(lambda v: f(v) < threshold)``
``(wait-for fluent)``                           ``fluent.wait_for()``
==============================================  ============================================

CoraPlex has a fluent class of its own (``coraplex.fluent.Fluent``); this small version keeps
the tutorial independent of the CoraPlex installation, so it runs in the course image.
"""

import threading


class Fluent:
    """A thread-safe value; derived fluents are recomputed whenever it changes."""

    def __init__(self, value=None, name=None):
        self.name = name
        self._value = value
        self._condition = threading.Condition()
        self._children = []

    @property
    def value(self):
        """The current value."""
        with self._condition:
            return self._value

    def set(self, value):
        """Change the value, update the derived fluents and wake up every waiting thread."""
        with self._condition:
            self._value = value
            children = list(self._children)
            self._condition.notify_all()
        for child, function in children:
            child.set(function(value) if value is not None else None)

    def derive(self, function, name=None):
        """A fluent whose value is ``function(value of this fluent)``, kept up to date.

        While this fluent has no value yet (``None``), the derived fluent is ``None`` too.
        """
        child = Fluent(name=name)
        with self._condition:
            self._children.append((child, function))
            current = self._value
        if current is not None:
            child.set(function(current))
        return child

    def release(self, child):
        """Stop updating a fluent made by :meth:`derive`."""
        with self._condition:
            self._children = [(c, f) for c, f in self._children if c is not child]

    def wait_for(self, timeout=None):
        """Block until the value is truthy; return it (``None`` if ``timeout`` expired)."""
        with self._condition:
            self._condition.wait_for(lambda: bool(self._value), timeout=timeout)
            return self._value if self._value else None

    def __repr__(self):
        return f'Fluent({self.name!r}, {self._value!r})'
