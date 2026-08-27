"""Tests for the status dataclasses."""

import pytest

from wlkata_mirobot import MirobotAngles, MirobotCartesians, MirobotStatus

# The controller reports angles in ABCDXYZ order; the parser zips them onto the
# dataclass fields in 'xyzdabc' order. These are the values from STATUS_FRAME.
ABCDXYZ = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]


@pytest.fixture
def angles():
    """Angles built exactly the way `WlkataMirobot._parse_status` builds them."""
    return MirobotAngles(**dict(zip("xyzdabc", ABCDXYZ)))


class TestDefaults:
    """A regression guard for the bug that broke the package on Python 3.11+."""

    def test_status_constructs(self):
        # Up to 0.1.14 the class body itself raised ValueError on Python 3.11+
        # because MirobotAngles() was used as a mutable dataclass default.
        status = MirobotStatus()
        assert status.state == ""
        assert status.angle == MirobotAngles()
        assert status.cartesian == MirobotCartesians()

    def test_defaults_are_not_shared(self):
        first, second = MirobotStatus(), MirobotStatus()
        assert first.angle is not second.angle
        first.angle.a = 42.0
        assert second.angle.a is None


class TestJointMapping:
    """`a1`-`a6` and `joint1`-`joint6` must name the same joint."""

    def test_numbered_accessors_agree(self, angles):
        for number in range(1, 7):
            assert getattr(angles, f"a{number}") == getattr(angles, f"joint{number}"), (
                f"a{number} and joint{number} disagree"
            )

    def test_joint_numbers_match_the_gcode_axes(self, angles):
        # G-code X/Y/Z are joints 1-3 and are reported last in ABCDXYZ order.
        assert (angles.joint1, angles.joint2, angles.joint3) == (5.0, 6.0, 7.0)
        # G-code A/B/C are joints 4-6 and are reported first.
        assert (angles.joint4, angles.joint5, angles.joint6) == (1.0, 2.0, 3.0)

    def test_seventh_axis_aliases(self, angles):
        assert angles.rail == angles.joint7 == angles.d == 4.0


class TestArithmetic:
    def test_add_and_subtract(self):
        a = MirobotAngles(1.0, 2.0)
        assert (a + a).a == 2.0
        assert (a - a).b == 0.0
        assert (10 - a).a == 9.0

    def test_scalar_multiply_and_divide(self):
        a = MirobotAngles(2.0, 4.0)
        assert (a * 2).b == 8.0
        assert (a / 2).a == 1.0

    def test_reverse_division_uses_the_right_operand_order(self):
        # Up to 0.1.14 __rtruediv__ passed operator.truediv instead of its own
        # reversed helper, so `2 / angles` computed `angles / 2`.
        assert (2 / MirobotAngles(4.0)).a == 0.5

    def test_none_propagates_through_arithmetic(self):
        assert (MirobotAngles(1.0) + MirobotAngles(1.0)).b is None

    def test_unsupported_operand_is_a_type_error(self):
        with pytest.raises(TypeError):
            MirobotAngles(1.0) + "not a number"

    def test_unary_operations(self):
        a = MirobotAngles(-1.5, 2.5)
        assert abs(a).a == 1.5
        assert (-a).b == -2.5


class TestRounding:
    def test_round_returns_integers_by_default(self):
        assert MirobotAngles(1.4, 1.6).round() == MirobotAngles(1, 2)

    def test_round_accepts_a_precision(self):
        assert MirobotAngles(1.234).round(2).a == 1.23

    def test_int_truncates_floats_and_leaves_the_rest(self):
        result = MirobotAngles(1.9).int()
        assert result.a == 1
        assert result.b is None


class TestCombining:
    def test_or_fills_in_the_missing_fields(self):
        combined = MirobotAngles(1.0) | MirobotAngles(9.0, 9.0)
        assert (combined.a, combined.b) == (1.0, 9.0)

    def test_and_keeps_only_fields_set_on_both(self):
        combined = MirobotAngles(1.0, 2.0) & MirobotAngles(9.0)
        assert (combined.a, combined.b) == (1.0, None)


class TestComparison:
    def test_ordering_is_elementwise(self):
        a = MirobotAngles(*[1.0] * 7)
        assert (a < a + 1) is True
        assert (a > a + 1) is False

    def test_ordering_is_tri_state_when_fields_disagree(self):
        a = MirobotAngles(*[1.0] * 7)
        b = a + 1
        b.a = 0.0
        assert (a < b) is None

    def test_unset_fields_are_skipped(self):
        # A None on either side counts as satisfied, so a partly filled
        # instance can still compare cleanly as long as the set fields agree.
        assert (MirobotAngles(9.0) > MirobotAngles(1.0)) is True
        # But one disagreeing field is enough to make the result undecided.
        assert (MirobotAngles(1.0, 9.0) > MirobotAngles(9.0, 1.0)) is None

    def test_equality_is_an_exact_field_comparison(self):
        # @dataclass generates __eq__, which takes precedence over the
        # tri-state comparison used by the ordering operators.
        assert MirobotAngles(1.0) == MirobotAngles(1.0)
        assert MirobotAngles(1.0) != MirobotAngles(2.0)


class TestConversions:
    def test_asdict_and_astuple(self, angles):
        # Field `a` holds G-code axis X, the fifth value in ABCDXYZ order.
        assert angles.asdict()["a"] == 5.0
        assert angles.astuple()[0] == 5.0
        assert angles.asdict()["d"] == 4.0

    def test_fields_lists_every_axis(self, angles):
        assert [f.name for f in angles.fields()] == list("abcxyzd")

    def test_cartesian_str_is_readable(self):
        pose = MirobotCartesians(1, 2, 3, 4, 5, 6)
        assert str(pose) == "Pose(x=1,y=2,z=3,roll=4,pitch=5,yaw=6)"

    def test_cartesian_aliases(self):
        pose = MirobotCartesians(1, 2, 3, 4, 5, 6)
        assert (pose.tx, pose.ty, pose.tz) == (1, 2, 3)
        assert (pose.roll, pose.pitch, pose.yaw) == (4, 5, 6)
        assert (pose.rx, pose.ry, pose.rz) == (4, 5, 6)
