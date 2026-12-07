import numpy
import numpy as np
import math
from irm_tf_msgs.msg import TFMatrix
"""
numpy.array docs: https://numpy.org/doc/stable/reference/generated/numpy.array.html

I have found the most straight-forward and error-free way to create these objects is
like the following:

m = numpy.array([[1.0, 0.0, 0.0, 0.0],
                 [0.0, 1.0, 0.0, 0.0],
                 [0.0, 0.0, 1.0, 0.0],
                 [0.0, 0.0, 0.0, 1.0]])

and then modify the corresponding cells like below.

m[row, column] = n

You can also embed variables into the arrays like below:

a = 1.0
m = numpy.array([[a, 0.0, 0.0, 0.0],
                 [0.0, a, 0.0, 0.0],
                 [0.0, 0.0, a, 0.0],
                 [0.0, 0.0, 0.0, a]])

Use the @ operator for matrix multiplication instead of *.

Other options are possible though, so feel free to be as sophisticated as you like.
"""

def translate(dx, dy, dz):
    """ Returns a translation matrix for specific distances

    Args:
        dx (double): distance to translate along x-axis
        dy (double): distance to translate along y-axis
        dz (double): distance to translate along z-axis

    Returns:
        numpy.ndarray: translation matrix
    """
    a = 1.0
    m = numpy.array([[a, 0.0, 0.0, dx],
                     [0.0, a, 0.0, dy],
                     [0.0, 0.0, a, dz],
                     [0.0, 0.0, 0.0, a]])

    return m



def rotateX(rad):
    """ Returns a rotation matrix for rotating about the x-axis

    Args:
        rad (double): radian amount to rotate

    Returns:
        numpy.ndarray: rotation matrix
    """
    a = 1.0
    m = numpy.array([[a, 0.0, 0.0, 0.0],
                     [0.0, math.cos(rad), math.sin(-rad), 0.0],
                     [0.0, math.sin(rad), math.cos(rad), 0.0],
                     [0.0, 0.0, 0.0, a]])

    return m



def rotateY(rad):
    """ Returns a rotation matrix for rotating about the y-axis

    Args:
        rad (double): radian amount to rotate

    Returns:
        numpy.ndarray: rotation matrix
    """
    a = 1.0
    m = numpy.array([[math.cos(rad), 0.0, math.sin(rad), 0.0],
                     [0.0, a, 0.0, 0.0],
                     [math.sin(-rad), 0.0, math.cos(rad), 0.0],
                     [0.0, 0.0, 0.0, a]])
    return m



def rotateZ(rad):
    """ Returns a rotation matrix for rotating about the z-axis

    Args:
        rad (double): radian amount to rotate

    Returns:
        numpy.ndarray: rotation matrix
    """
    a = 1.0
    m = numpy.array([[math.cos(rad), math.sin(-rad), 0.0, 0.0],
                     [math.sin(rad), math.cos(rad), 0.0, 0.0],
                     [0.0, 0.0, a, 0.0],
                     [0.0, 0.0, 0.0, a]])
    return m


def rotate(rot_x, rot_y, rot_z):
    """ Returns the matrix product rotateX(rot_x) @ rotateY(rot_y) @ rotateZ(rot_z) 

    Args:
        rot_x (double): radian amount to rotate about the x-axis
        rot_y (double): radian amount to rotate about the y-axis
        rot_z (double): radian amount to rotate about the z-axis

    Returns:
        numpy.ndarray: rotation matrix
    """
    m = rotateZ(rot_z) @ rotateY(rot_y) @ rotateX(rot_x)
    return m


def transform(dx, dy, dz, rot_x, rot_y, rot_z):
    """ Returns a transformation matrix that incorporates both translation and rotation
    The matrix should reflect rotating and then translating by returning matrix product tr @ rot

    Args:
        dx (double): distance to translate along x-axis
        dy (double): distance to translate along y-axis
        dz (double): distance to translate along z-axis
        rot_z (double): radian amount to rotate about the z-axis
        rot_y (double): radian amount to rotate about the y-axis
        rot_x (double): radian amount to rotate about the x-axis

    Returns:
        numpy.ndarray: transformation matrix
    """
    m = translate(dx, dy, dz) @ rotate(rot_x, rot_y, rot_z)
    return m


def mat_to_msg(mat, desc):
    """ Returns a TFMatrix message built from a 4x4 matrix

    Args:
        mat (numpy.ndarray): 4x4 transformation matrix
        desc (str): human-readable description of the matrix

    Returns:
        TFMatrix: message with `matrix` set to the row-major flattening of
            mat, and `desc` set to desc
    """
    msg = TFMatrix()
    msg.desc = desc
    msg.matrix = mat.flatten(order='C').tolist()
    return msg


def msg_to_mat(msg):
    """ Returns the 4x4 matrix encoded in a TFMatrix message

    Args:
        msg (TFMatrix): message whose `matrix` field is a flat, row-major
            4x4 matrix

    Returns:
        numpy.ndarray: the matrix reshaped back to 4x4
    """
    flat_array = np.array(msg.matrix)
    matrix = flat_array.reshape((4, 4), order='C')
    return matrix


def main():
    print("In main")

    print("Exiting normally")


if __name__ == "__main__":
    main()