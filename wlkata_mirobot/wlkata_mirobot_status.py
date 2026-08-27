"""Data structures describing the state of a WLKATA Mirobot.

Three dataclasses are exported:

* :class:`MirobotAngles` -- the angle of every joint (plus the seventh axis).
* :class:`MirobotCartesians` -- the pose of the tool centre point in Cartesian
  space (position + roll/pitch/yaw).
* :class:`MirobotStatus` -- everything the controller reports in one ``?`` query.

Field names vs. joint numbers
-----------------------------
The controller reports angles in ``Angle(ABCDXYZ)`` order, where the G-code
axis letters map to joints like this::

    G-code X -> joint 1        G-code A -> joint 4
    G-code Y -> joint 2        G-code B -> joint 5
    G-code Z -> joint 3        G-code C -> joint 6
                               G-code D -> joint 7 (linear rail / conveyor)

:class:`MirobotAngles` stores those values in fields named after the *G-code*
letters, so ``MirobotAngles.a`` holds joint 1, not joint 4. Because that is
easy to get wrong, prefer the numbered accessors :attr:`~MirobotAngles.a1` ...
:attr:`~MirobotAngles.a6` (or the equivalent :attr:`~MirobotAngles.joint1` ...
:attr:`~MirobotAngles.joint6`), which are unambiguous::

    status = arm.get_status()
    print(status.angle.joint1)   # angle of joint 1, in degrees

.. note::
    In releases up to 0.1.14 the ``joint1`` ... ``joint6`` properties were
    off by three (``joint1`` returned joint 4's angle, and so on). They now
    agree with ``a1`` ... ``a6``, which were always correct. If your code
    compensated for the old behaviour, remove that workaround.
"""

from __future__ import annotations

import numbers
import operator
from dataclasses import asdict, astuple, dataclass, field, fields
from typing import Any, Callable, Dict, Optional

__all__ = [
    "BasicDataClass",
    "FeaturedDataClass",
    "MirobotAngles",
    "MirobotCartesians",
    "MirobotStatus",
]


class BasicDataClass:
    """Convenience helpers shared by every status dataclass."""

    def asdict(self) -> Dict[str, Any]:
        """Return the instance as a plain (recursively converted) ``dict``."""
        return asdict(self)

    def astuple(self) -> tuple:
        """Return the instance's field values as a tuple, in declaration order."""
        return astuple(self)

    def fields(self) -> tuple:
        """Return this dataclass's :class:`dataclasses.Field` objects."""
        return fields(self)

    @classmethod
    def _new_from_dict(cls, dictionary: Dict[str, Any]):
        """Build a new instance from a ``{field_name: value}`` mapping."""
        return cls(**dictionary)


class FeaturedDataClass(BasicDataClass):
    """Adds element-wise arithmetic and comparison to a status dataclass.

    Instances behave a little like short vectors: they can be added, scaled and
    compared either against another instance of the same type or against a
    plain number, which is applied to every field.

    ``None`` means "unknown" and propagates:

    * in arithmetic, any operand that is ``None`` yields ``None``;
    * in comparisons, a ``None`` on either side is skipped rather than failing.

    Because a comparison can therefore be true for some fields and false for
    others, the ordering operators are *tri-state*: they return ``True`` if
    every comparable field agrees, ``False`` if none does, and ``None`` when the
    fields disagree.

    .. note::
        ``==`` and ``!=`` are **not** tri-state. Subclasses are decorated with
        ``@dataclass``, which generates its own ``__eq__`` performing an exact
        field-by-field comparison, and that generated method takes precedence.
    """

    def _cross_same_type(
        self,
        other: Any,
        operation_function: Callable[[Any, Any], Any],
        single: bool = False,
    ) -> Dict[str, Any]:
        """Apply ``operation_function`` field by field.

        Parameters
        ----------
        other:
            Another instance of the same type, or -- when ``single`` is ``True``
            -- a scalar applied to every field.
        operation_function:
            Callable taking ``(this_value, other_value)``.
        single:
            Whether ``other`` is a scalar rather than a same-typed instance.

        Returns
        -------
        dict
            Mapping of field name to result.
        """
        new_values = {}
        for f in self.fields():
            this_value = getattr(self, f.name)
            other_value = other if single else getattr(other, f.name)
            new_values[f.name] = operation_function(this_value, other_value)
        return new_values

    def _binary_operation(self, other: Any, operation: Callable[[Any, Any], Any]):
        """Run an element-wise arithmetic operation, propagating ``None``."""

        def operation_function(this_value, other_value):
            if None in (this_value, other_value):
                return None
            return operation(this_value, other_value)

        if isinstance(other, type(self)):
            new_values = self._cross_same_type(other, operation_function)
        elif isinstance(other, numbers.Real):
            new_values = self._cross_same_type(other, operation_function, single=True)
        else:
            return NotImplemented

        return self._new_from_dict(new_values)

    def _unary_operation(self, operation_function: Callable[[Any], Any]):
        """Build a new instance by mapping ``operation_function`` over the fields."""
        new_values = {f.name: operation_function(f) for f in self.fields()}
        return self._new_from_dict(new_values)

    def _basic_unary_operation(self, operation: Callable[[Any], Any]):
        """Apply ``operation`` to every non-``None`` field value."""

        def operation_function(f):
            value = getattr(self, f.name)
            return operation(value) if value is not None else None

        return self._unary_operation(operation_function)

    def _comparison_operation(self, other: Any, operation: Callable[[Any, Any], Any]):
        """Run a tri-state element-wise comparison.

        Returns ``True`` when every comparable field satisfies ``operation``,
        ``False`` when none does, and ``None`` when the fields disagree. Fields
        where either side is ``None`` are treated as satisfied.
        """

        def operation_function(this_value, other_value):
            if None in (this_value, other_value):
                return True
            return operation(this_value, other_value)

        if isinstance(other, type(self)):
            new_values = self._cross_same_type(other, operation_function).values()
        elif isinstance(other, numbers.Real):
            new_values = self._cross_same_type(
                other, operation_function, single=True
            ).values()
        else:
            return NotImplemented

        if all(new_values):
            return True
        if not any(new_values):
            return False
        return None

    #: Deprecated misspelling kept so existing subclasses keep working.
    _comparision_operation = _comparison_operation

    def __or__(self, other):
        """Fill this instance's ``None`` fields with ``other``'s values."""

        def operation_function(this_value, other_value):
            return other_value if this_value is None else this_value

        return self._new_from_dict(self._cross_same_type(other, operation_function))

    def __and__(self, other):
        """Keep only the fields that are set on *both* instances."""

        def operation_function(this_value, other_value):
            if None not in (this_value, other_value):
                return this_value
            return None

        return self._new_from_dict(self._cross_same_type(other, operation_function))

    def int(self):
        """Return a copy with every float field truncated to an ``int``."""

        def operation_function(f):
            value = getattr(self, f.name)
            return int(value) if isinstance(value, float) else value

        return self._unary_operation(operation_function)

    def round(self, ndigits: Optional[int] = None):
        """Return a copy with every float field rounded.

        Parameters
        ----------
        ndigits:
            Passed straight to :func:`round`. ``None`` (the default) rounds to
            the nearest integer and returns ``int`` values.
        """

        def operation_function(f):
            value = getattr(self, f.name)
            return round(value, ndigits) if isinstance(value, float) else value

        return self._unary_operation(operation_function)

    # -- arithmetic ---------------------------------------------------------

    def __add__(self, other):
        return self._binary_operation(other, operator.add)

    def __radd__(self, other):
        return self._binary_operation(other, operator.add)

    def __sub__(self, other):
        return self._binary_operation(other, operator.sub)

    def __rsub__(self, other):
        def rsub(dataclass_value, number):
            return operator.sub(number, dataclass_value)

        return self._binary_operation(other, rsub)

    def __mul__(self, other):
        return self._binary_operation(other, operator.mul)

    def __rmul__(self, other):
        return self._binary_operation(other, operator.mul)

    def __truediv__(self, other):
        return self._binary_operation(other, operator.truediv)

    def __rtruediv__(self, other):
        def rtruediv(dataclass_value, number):
            return operator.truediv(number, dataclass_value)

        return self._binary_operation(other, rtruediv)

    def __mod__(self, other):
        return self._binary_operation(other, operator.mod)

    def __abs__(self):
        return self._basic_unary_operation(operator.abs)

    def __pos__(self):
        return self._basic_unary_operation(operator.pos)

    def __neg__(self):
        return self._basic_unary_operation(operator.neg)

    # -- comparisons --------------------------------------------------------

    def __lt__(self, other):
        return self._comparison_operation(other, operator.lt)

    def __le__(self, other):
        return self._comparison_operation(other, operator.le)

    def __ge__(self, other):
        return self._comparison_operation(other, operator.ge)

    def __gt__(self, other):
        return self._comparison_operation(other, operator.gt)


@dataclass
class MirobotAngles(FeaturedDataClass):
    """Joint angles reported by the controller, in degrees.

    The fields are named after G-code axis letters, which do **not** match the
    joint numbers -- see the module docstring. Use :attr:`a1` ... :attr:`a6`
    (or :attr:`joint1` ... :attr:`joint6`) to read a joint by its number.
    """

    #: G-code axis A -- joint 1, in degrees.
    a: Optional[float] = None
    #: G-code axis B -- joint 2, in degrees.
    b: Optional[float] = None
    #: G-code axis C -- joint 3, in degrees.
    c: Optional[float] = None
    #: G-code axis X -- joint 4, in degrees.
    x: Optional[float] = None
    #: G-code axis Y -- joint 5, in degrees.
    y: Optional[float] = None
    #: G-code axis Z -- joint 6, in degrees.
    z: Optional[float] = None
    #: G-code axis D -- joint 7, the linear rail or conveyor, in millimetres.
    d: Optional[float] = None

    @property
    def a1(self) -> Optional[float]:
        """Angle of joint 1, in degrees."""
        return self.a

    @property
    def a2(self) -> Optional[float]:
        """Angle of joint 2, in degrees."""
        return self.b

    @property
    def a3(self) -> Optional[float]:
        """Angle of joint 3, in degrees."""
        return self.c

    @property
    def a4(self) -> Optional[float]:
        """Angle of joint 4, in degrees."""
        return self.x

    @property
    def a5(self) -> Optional[float]:
        """Angle of joint 5, in degrees."""
        return self.y

    @property
    def a6(self) -> Optional[float]:
        """Angle of joint 6, in degrees."""
        return self.z

    @property
    def rail(self) -> Optional[float]:
        """Position of the seventh axis (linear rail), in millimetres."""
        return self.d

    @property
    def joint1(self) -> Optional[float]:
        """Angle of joint 1, in degrees. Alias of :attr:`a1`."""
        return self.a

    @property
    def joint2(self) -> Optional[float]:
        """Angle of joint 2, in degrees. Alias of :attr:`a2`."""
        return self.b

    @property
    def joint3(self) -> Optional[float]:
        """Angle of joint 3, in degrees. Alias of :attr:`a3`."""
        return self.c

    @property
    def joint4(self) -> Optional[float]:
        """Angle of joint 4, in degrees. Alias of :attr:`a4`."""
        return self.x

    @property
    def joint5(self) -> Optional[float]:
        """Angle of joint 5, in degrees. Alias of :attr:`a5`."""
        return self.y

    @property
    def joint6(self) -> Optional[float]:
        """Angle of joint 6, in degrees. Alias of :attr:`a6`."""
        return self.z

    @property
    def joint7(self) -> Optional[float]:
        """Position of joint 7 (rail or conveyor), in mm. Alias of :attr:`rail`."""
        return self.d


@dataclass
class MirobotCartesians(FeaturedDataClass):
    """Tool centre point pose in Cartesian space.

    Position ``(x, y, z)`` is in millimetres; orientation ``(a, b, c)`` is
    roll/pitch/yaw in degrees. The :attr:`roll`/:attr:`pitch`/:attr:`yaw` and
    :attr:`tx`/:attr:`rx` aliases exist for readability.
    """

    #: Tool X coordinate, in millimetres.
    x: Optional[float] = None
    #: Tool Y coordinate, in millimetres.
    y: Optional[float] = None
    #: Tool Z coordinate, in millimetres.
    z: Optional[float] = None
    #: Roll angle, in degrees.
    a: Optional[float] = None
    #: Pitch angle, in degrees.
    b: Optional[float] = None
    #: Yaw angle, in degrees.
    c: Optional[float] = None

    @property
    def tx(self) -> Optional[float]:
        """Tool X coordinate, in millimetres."""
        return self.x

    @property
    def ty(self) -> Optional[float]:
        """Tool Y coordinate, in millimetres."""
        return self.y

    @property
    def tz(self) -> Optional[float]:
        """Tool Z coordinate, in millimetres."""
        return self.z

    @property
    def rx(self) -> Optional[float]:
        """Roll angle, in degrees."""
        return self.a

    @property
    def ry(self) -> Optional[float]:
        """Pitch angle, in degrees."""
        return self.b

    @property
    def rz(self) -> Optional[float]:
        """Yaw angle, in degrees."""
        return self.c

    @property
    def roll(self) -> Optional[float]:
        """Roll angle, in degrees."""
        return self.a

    @property
    def pitch(self) -> Optional[float]:
        """Pitch angle, in degrees."""
        return self.b

    @property
    def yaw(self) -> Optional[float]:
        """Yaw angle, in degrees."""
        return self.c

    def __str__(self) -> str:
        return (
            f"Pose(x={self.x},y={self.y},z={self.z},"
            f"roll={self.roll},pitch={self.pitch},yaw={self.yaw})"
        )


@dataclass
class MirobotStatus(BasicDataClass):
    """A snapshot of everything the controller reports for one ``?`` query."""

    #: Controller state machine string, e.g. ``"Idle"``, ``"Run"``, ``"Alarm"``.
    state: str = ""
    #: Angle of every joint.
    angle: MirobotAngles = field(default_factory=MirobotAngles)
    #: Tool centre point pose in Cartesian space.
    cartesian: MirobotCartesians = field(default_factory=MirobotCartesians)
    #: Current PWM value driving the air pump.
    pump_pwm: Optional[int] = None
    #: Current PWM value driving the valve or the gripper servo.
    valve_pwm: Optional[int] = None
    #: ``False`` for Cartesian motion mode, ``True`` for joint motion mode.
    motion_mode: bool = False
