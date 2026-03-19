""" This module containts the implementation of the denavit
hartenberg equations for robot manipulators.

This algorithm implementation is based on the work presented 
on the book Robotics of John Craig.

"""
import sympy as sp


def get_dh_parameters(dof:int) -> tuple[list, list, list, list]:
    """ 
    Given the number of degrees of freedom (dof) of the robot,
    this function returns the denavit-hartenberg parameters.

    Parameters
    ==========

    dof : int
        The number of degrees of freedom of the robot with rotational joints.

    Returns
    =======

    tuple : (Alphas, As, Ds, Thetas)
        Alphas = refer to the link twist (measured in radians).
        As = refer to the link length (measured in meters).
        Ds = refer to the link offset (measured in meters).
        Thetas = refer to the joint angle (measured in radians).

    """

    #Planar robot (R)  
    if dof == 1: 
        q1,a1 = sp.symbols("theta1,a1")
        Alphas = [0]
        As    = [a1]
        Ds = [0]
        Thetas = [q1]

    # Planar robot (RR)
    elif dof == 2:
        q1, q2, L1, L2 = sp.symbols("theta1,theta2,L1,L2")
        Alphas = [0, 0]
        As    = [0, L1]
        Ds = [0, 0]
        Thetas = [q1, q2]   

    # Anthropomorphic robot (RRR)
    elif dof == 3: 
        q1,q2,q3,L1,L2,L3 = sp.symbols("q1,q2,q3,L1,L2,L3")
        Alphas = [0, sp.pi/2, 0]
        As    = [0, 0, L2]
        Ds = [L1, 0, 0]
        Thetas = [q1, q2, q3]  

    else:
        print("Robot with that dof is not implemented yet.")
        return None

    return As,Alphas,Ds,Thetas


def get_homogeneous_transformation(alpha, a, d, theta) -> sp.Matrix:
    """ Given the 4 denavit-hartenberg parameters that relate the
    reference system {i} with the reference system {i-i} this function
    returns the homogeneous 4x4 transformation matrix T.


    Parameters
    ==========

    alpha : sp.Symbol 
        Refers to the link twist (measured in radians).
    a : sp.Symbol
        Refers to the link length (measured in meters).
    d : sp.Symbol 
        Refers to the link offset (measured in meters).
    theta: sp.Symbol
        Refers to the joint angle (measured in radians).

    Returns
    =======
    
    T : sp. Matrix
        Refers to a  4x4 transformation matrix that express coordinate
        system {i} as "seen" from coordinate system {i-1}.


    """
    r1 = [sp.cos(theta), -sp.sin(theta), 0, a]
    r2 = [sp.sin(theta)*(sp.cos(alpha)), sp.cos(theta)*(sp.cos(alpha)), (-sp.sin(alpha)),( -sp.sin(alpha))*d]
    r3 = [sp.sin(theta)*(sp.sin(alpha)), sp.cos(theta)*(sp.sin(alpha)), (sp.cos(alpha)), (sp.cos(alpha))*d]
    r4 = [0, 0, 0, 1]

    T = sp.Matrix([r1, r2, r3, r4])

    return T

