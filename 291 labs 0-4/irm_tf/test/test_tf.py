"""
Unit tests for irm_tf.tf matrix math functions.

Run with:  colcon test --packages-select irm_tf
           colcon test-result --verbose
"""

import math

from irm_tf import tf
from irm_tf_msgs.msg import TFSequence
import numpy


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def assert_mat(actual, expected, tol=1e-9):
    assert actual.shape == (4, 4), f'Expected 4x4 matrix, got shape {actual.shape}'
    numpy.testing.assert_allclose(actual, expected, atol=tol,
                                  err_msg=f'\nActual:\n{actual}\nExpected:\n{expected}')


def pt(mat, point):
    """Apply a 4x4 homogeneous matrix to a 3D point, return 3D result."""
    h = mat @ numpy.array([*point, 1.0])
    return h[:3]


# ---------------------------------------------------------------------------
# translate
# ---------------------------------------------------------------------------

class TestTranslate:

    def test_zero_is_identity(self):
        assert_mat(tf.translate(0, 0, 0), numpy.identity(4))

    def test_structure(self):
        expected = numpy.array([
            [1, 0, 0, 5],
            [0, 1, 0, -3],
            [0, 0, 1, 7],
            [0, 0, 0, 1],
        ], dtype=float)
        assert_mat(tf.translate(5, -3, 7), expected)

    def test_moves_origin(self):
        numpy.testing.assert_allclose(pt(tf.translate(3, -1, 2), [0, 0, 0]),
                                      [3, -1, 2], atol=1e-9)

    def test_moves_arbitrary_point(self):
        numpy.testing.assert_allclose(pt(tf.translate(1, 2, 3), [4, 5, 6]),
                                      [5, 7, 9], atol=1e-9)

    def test_bottom_row(self):
        numpy.testing.assert_allclose(tf.translate(1, 2, 3)[3, :],
                                      [0, 0, 0, 1], atol=1e-9)

    def test_does_not_affect_rotation_block(self):
        mat = tf.translate(1, 2, 3)
        numpy.testing.assert_allclose(mat[:3, :3], numpy.identity(3), atol=1e-9)


# ---------------------------------------------------------------------------
# rotateX
# ---------------------------------------------------------------------------

class TestRotateX:

    def test_zero_is_identity(self):
        assert_mat(tf.rotateX(0), numpy.identity(4))

    def test_90_y_to_z(self):
        # +Y rotates into +Z
        numpy.testing.assert_allclose(pt(tf.rotateX(math.pi / 2), [0, 1, 0]),
                                      [0, 0, 1], atol=1e-9)

    def test_90_z_to_neg_y(self):
        # +Z rotates into -Y
        numpy.testing.assert_allclose(pt(tf.rotateX(math.pi / 2), [0, 0, 1]),
                                      [0, -1, 0], atol=1e-9)

    def test_180_flips_y(self):
        numpy.testing.assert_allclose(pt(tf.rotateX(math.pi), [0, 1, 0]),
                                      [0, -1, 0], atol=1e-9)

    def test_preserves_x_axis(self):
        numpy.testing.assert_allclose(pt(tf.rotateX(math.pi / 3), [1, 0, 0]),
                                      [1, 0, 0], atol=1e-9)

    def test_is_rotation_matrix(self):
        R = tf.rotateX(0.7)[:3, :3]
        numpy.testing.assert_allclose(R @ R.T, numpy.identity(3), atol=1e-9)
        assert abs(numpy.linalg.det(R) - 1.0) < 1e-9

    def test_bottom_row(self):
        numpy.testing.assert_allclose(tf.rotateX(1.0)[3, :],
                                      [0, 0, 0, 1], atol=1e-9)


# ---------------------------------------------------------------------------
# rotateY
# ---------------------------------------------------------------------------

class TestRotateY:

    def test_zero_is_identity(self):
        assert_mat(tf.rotateY(0), numpy.identity(4))

    def test_90_x_to_neg_z(self):
        # +X rotates into -Z
        numpy.testing.assert_allclose(pt(tf.rotateY(math.pi / 2), [1, 0, 0]),
                                      [0, 0, -1], atol=1e-9)

    def test_90_z_to_x(self):
        # +Z rotates into +X
        numpy.testing.assert_allclose(pt(tf.rotateY(math.pi / 2), [0, 0, 1]),
                                      [1, 0, 0], atol=1e-9)

    def test_180_flips_x(self):
        numpy.testing.assert_allclose(pt(tf.rotateY(math.pi), [1, 0, 0]),
                                      [-1, 0, 0], atol=1e-9)

    def test_preserves_y_axis(self):
        numpy.testing.assert_allclose(pt(tf.rotateY(math.pi / 4), [0, 1, 0]),
                                      [0, 1, 0], atol=1e-9)

    def test_is_rotation_matrix(self):
        R = tf.rotateY(0.7)[:3, :3]
        numpy.testing.assert_allclose(R @ R.T, numpy.identity(3), atol=1e-9)
        assert abs(numpy.linalg.det(R) - 1.0) < 1e-9

    def test_bottom_row(self):
        numpy.testing.assert_allclose(tf.rotateY(1.0)[3, :],
                                      [0, 0, 0, 1], atol=1e-9)


# ---------------------------------------------------------------------------
# rotateZ
# ---------------------------------------------------------------------------

class TestRotateZ:

    def test_zero_is_identity(self):
        assert_mat(tf.rotateZ(0), numpy.identity(4))

    def test_90_x_to_y(self):
        # +X rotates into +Y
        numpy.testing.assert_allclose(pt(tf.rotateZ(math.pi / 2), [1, 0, 0]),
                                      [0, 1, 0], atol=1e-9)

    def test_90_y_to_neg_x(self):
        # +Y rotates into -X
        numpy.testing.assert_allclose(pt(tf.rotateZ(math.pi / 2), [0, 1, 0]),
                                      [-1, 0, 0], atol=1e-9)

    def test_180_flips_x(self):
        numpy.testing.assert_allclose(pt(tf.rotateZ(math.pi), [1, 0, 0]),
                                      [-1, 0, 0], atol=1e-9)

    def test_preserves_z_axis(self):
        numpy.testing.assert_allclose(pt(tf.rotateZ(math.pi / 6), [0, 0, 1]),
                                      [0, 0, 1], atol=1e-9)

    def test_is_rotation_matrix(self):
        R = tf.rotateZ(0.7)[:3, :3]
        numpy.testing.assert_allclose(R @ R.T, numpy.identity(3), atol=1e-9)
        assert abs(numpy.linalg.det(R) - 1.0) < 1e-9

    def test_bottom_row(self):
        numpy.testing.assert_allclose(tf.rotateZ(1.0)[3, :],
                                      [0, 0, 0, 1], atol=1e-9)


# ---------------------------------------------------------------------------
# rotate (combined Rz @ Ry @ Rx)
# ---------------------------------------------------------------------------

class TestRotate:

    def test_zero_is_identity(self):
        assert_mat(tf.rotate(0, 0, 0), numpy.identity(4))

    def test_x_only_matches_rotateX(self):
        a = math.pi / 5
        assert_mat(tf.rotate(a, 0, 0), tf.rotateX(a))

    def test_y_only_matches_rotateY(self):
        a = math.pi / 5
        assert_mat(tf.rotate(0, a, 0), tf.rotateY(a))

    def test_z_only_matches_rotateZ(self):
        a = math.pi / 5
        assert_mat(tf.rotate(0, 0, a), tf.rotateZ(a))

    def test_composition_order_is_z_at_y_at_x(self):
        rx, ry, rz = 0.1, 0.2, 0.3
        expected = tf.rotateZ(rz) @ tf.rotateY(ry) @ tf.rotateX(rx)
        assert_mat(tf.rotate(rx, ry, rz), expected)

    def test_result_is_rotation_matrix(self):
        R = tf.rotate(0.1, 0.2, 0.3)[:3, :3]
        numpy.testing.assert_allclose(R @ R.T, numpy.identity(3), atol=1e-9)
        assert abs(numpy.linalg.det(R) - 1.0) < 1e-9

    def test_noncommutative(self):
        # rotate(rx, ry, 0) != rotate(ry, rx, 0) in general
        a, b = 0.3, 0.7
        assert not numpy.allclose(tf.rotate(a, b, 0), tf.rotate(b, a, 0))


# ---------------------------------------------------------------------------
# transform (translate @ rotate — rotate first, then translate)
# ---------------------------------------------------------------------------

class TestTransform:

    def test_no_rotation_matches_translate(self):
        assert_mat(tf.transform(1, 2, 3, 0, 0, 0), tf.translate(1, 2, 3))

    def test_no_translation_matches_rotate(self):
        rx, ry, rz = 0.1, 0.2, 0.3
        assert_mat(tf.transform(0, 0, 0, rx, ry, rz), tf.rotate(rx, ry, rz))

    def test_equals_translate_at_rotate(self):
        tx, ty, tz = 1.0, 2.0, 3.0
        rx, ry, rz = 0.1, 0.2, 0.3
        expected = tf.translate(tx, ty, tz) @ tf.rotate(rx, ry, rz)
        assert_mat(tf.transform(tx, ty, tz, rx, ry, rz), expected)

    def test_rotate_then_translate_order(self):
        # Rotate origin 90° about Z, then translate +1 on X.
        # Origin stays at origin after rotation, then moves to [1,0,0].
        mat = tf.transform(1, 0, 0, 0, 0, math.pi / 2)
        numpy.testing.assert_allclose(pt(mat, [0, 0, 0]), [1, 0, 0], atol=1e-9)

    def test_rotate_before_translate_not_commutative(self):
        # translate @ rotate  !=  rotate @ translate  for nonzero both
        tx, ty, tz = 1.0, 0.0, 0.0
        rz = math.pi / 2
        mat = tf.transform(tx, ty, tz, 0, 0, rz)
        wrong = tf.rotate(0, 0, rz) @ tf.translate(tx, ty, tz)
        # They differ for a non-origin point
        assert not numpy.allclose(pt(mat, [1, 0, 0]), pt(wrong, [1, 0, 0]))

    def test_bottom_row(self):
        numpy.testing.assert_allclose(
            tf.transform(1, 2, 3, 0.1, 0.2, 0.3)[3, :],
            [0, 0, 0, 1], atol=1e-9)


# ---------------------------------------------------------------------------
# mat_to_msg / msg_to_mat (TFMatrix message bridge)
# ---------------------------------------------------------------------------

class TestMessageBridge:

    def test_mat_msg_roundtrip(self):
        original = tf.transform(1, 2, 3, 0.1, 0.2, 0.3)
        restored = tf.msg_to_mat(tf.mat_to_msg(original, 'demo'))
        numpy.testing.assert_allclose(restored, original, atol=1e-12)

    def test_msg_is_row_major_flat(self):
        mat = tf.translate(5, -3, 7)
        msg = tf.mat_to_msg(mat, 'move')
        # Row-major flatten: element [1, 3] (ty) lands at index 1*4 + 3 = 7
        assert len(msg.matrix) == 16
        assert msg.matrix[7] == -3

    def test_msg_preserves_desc(self):
        msg = tf.mat_to_msg(numpy.identity(4), 'pick up block')
        assert msg.desc == 'pick up block'

    def test_roundtrip_returns_4x4(self):
        restored = tf.msg_to_mat(tf.mat_to_msg(numpy.identity(4), 'id'))
        assert restored.shape == (4, 4)


# ---------------------------------------------------------------------------
# Inverse and sign-error properties
# ---------------------------------------------------------------------------

class TestInverseProperties:

    def test_rotateX_negative_is_transpose(self):
        a = 0.6
        assert_mat(tf.rotateX(-a), tf.rotateX(a).T)

    def test_rotateY_negative_is_transpose(self):
        a = 0.6
        assert_mat(tf.rotateY(-a), tf.rotateY(a).T)

    def test_rotateZ_negative_is_transpose(self):
        a = 0.6
        assert_mat(tf.rotateZ(-a), tf.rotateZ(a).T)

    def test_translate_inverse_is_negation(self):
        forward = tf.translate(2, -4, 6)
        back = tf.translate(-2, 4, -6)
        assert_mat(forward @ back, numpy.identity(4))

    def test_rotate_inverse_reverses_order(self):
        # (Rz @ Ry @ Rx)^-1 == Rx(-rx) @ Ry(-ry) @ Rz(-rz)
        rx, ry, rz = 0.1, 0.2, 0.3
        forward = tf.rotate(rx, ry, rz)
        inverse = tf.rotateX(-rx) @ tf.rotateY(-ry) @ tf.rotateZ(-rz)
        assert_mat(forward @ inverse, numpy.identity(4))


# ---------------------------------------------------------------------------
# TFSequence assembly (chaining motions, as in the deliverable)
# ---------------------------------------------------------------------------

class TestSequence:

    def test_append_and_roundtrip_each(self):
        motions = [
            (tf.translate(1, 0, 0), 'forward'),
            (tf.rotateZ(math.pi / 2), 'turn left'),
            (tf.translate(0, 1, 0), 'strafe'),
        ]
        seq = TFSequence()
        for mat, desc in motions:
            seq.mats.append(tf.mat_to_msg(mat, desc))

        assert len(seq.mats) == 3
        for (mat, desc), msg in zip(motions, seq.mats):
            numpy.testing.assert_allclose(tf.msg_to_mat(msg), mat, atol=1e-12)
            assert msg.desc == desc

    def test_empty_sequence(self):
        seq = TFSequence()
        assert len(seq.mats) == 0
