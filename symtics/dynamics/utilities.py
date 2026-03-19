import sympy as sp

def get_dynamic_values(n:int):
    '''Function that generates the list to store the dynamic values for the 
    dynamic equations using the Newton - Euler algorithm. The kinematic values
    will be stored from reference system 0 to reference system n. 
    
    Parameters 
    ==========
    n : int
        The number of degrees of freedom of the robot with rotational joints.

    Returns
    =======
    tuple : (masses, inertia_tensors, centers_of_mass)
        masses : list
            Stores the mass for each link.
        inertia_tensors : list 
            Stores the inertia tensor of each link.
        centers_of_mass : list
            Stores the center of mass of each link.
    '''
        
    # Initialize empty list for each variable
    masses, inertia_tensors, centers_of_mass= [], [], []


    # Set values for non moving frame (base frame)
    masses.append(0)
    inertia_tensors.append(0)

    
    # Iterate from i = 1 to i = n store the dynamic symbolic values for each
    # link
    for i in range(1, n+1):
        masses.append( sp.symbols("m" + str(i) ) )

        # Inertia tensor is given in center of mass reference frame of each link
        inertia_tensors.append( sp.Matrix([[sp.symbols( "Ixx" + str(i) ),0,0],
                                           [0,sp.symbols( "Iyy" + str(i) ),0],
                                           [0,0,sp.symbols( "Izz" + str(i) )]]) )

    centers_of_mass = _assign_center_of_gravity(n)

    return masses, inertia_tensors, centers_of_mass

def _assign_center_of_gravity(n:int):
    """Function that assigns the center of masses for each link
    given the degrees of freedom (dof) of the robot 'n'.    
    """

    center_of_mass = []

    # 2 dof planar robot
    if n == 2: 
        center_of_mass = [
                               sp.Matrix(  [    0,           0, 0] ),
                               sp.Matrix(  [sp.symbols("Xcm1"), 0, 0] ),
                               sp.Matrix(  [sp.symbols("Xcm2"), 0, 0] ),                             
        ]
                              
    # 3 dof anthropomorphic arm 
    elif n == 3:
        center_of_mass = [
                               sp.Matrix(  [0, 0, 0] ),
                               sp.Matrix(  [0,  0,sp.symbols("Zcm1")] ),
                               sp.Matrix(  [sp.symbols("Xcm2"),0,0] ),
                               sp.Matrix(  [sp.symbols("Xcm3"),0,0] ),                              
        ]

    # 4 dof "antropomorphic arn"
    elif n == 4:
        center_of_mass = [
                               sp.Matrix([0, 0, 0]),
                               sp.Matrix([0, 0, sp.symbols("Zcm1")]),
                               sp.Matrix([sp.symbols("Xcm2"), 0, 0]),
                               sp.Matrix([sp.symbols("Xcm3"), 0, 0]),
                               sp.Matrix([sp.symbols("Xcm4"), 0, 0])                              
        ]

    return center_of_mass