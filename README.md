# Introduction

Symtics it is a python package used for computing the mathematical equations of
robot manipulators using the Python package Sympy.

The mathematical equations of robots are made up of: 1. kinematic equations 
and 2. dynamic equations. For the kinematic equations the modified 
denavit - hartenberg (DH) convention is used. For the dynamic equations the 
newton - euler method is used.


This python package package has 2 sub-packages:

1. kinematics: Stores functions for defining a set of robots with their denavit
hartenberg parameters and computing the position of the end effector
robot as a function of the joint angles. 
2. dynamics: Stores functions for computing the dynamic equations of
motion using the Newton-Euler method.

# Usage

An example of using the package is shown in the examples folder.

A jupyter notebok is used for convenience to display the symbolic equations
to the user.



# TO DO

1. Improve documentation, code style and classes.
2. Add unit tests.
3. Add drawings to represent the robots being analyzed.
4. Automatically group the dynamic equations into the state space form.
5. Save the kinematic and dynamic equations on a file.
6. Add support for prismatic joints.
7. Add the package to PyPI index.