import sympy as sp

def get_kinematic_values(n:int):
    '''Function that generates the list to store the kinematic values for the 
    dynamic equations using the Newton - Euler algorithm. The kinematic values
    will be stored from reference system 0 to reference system n. 
    
    Parameters 
    ==========
    n : int
        The number of degrees of freedom of the robot with rotational joints.

    Returns
    =======
    tuple : (omega, alpha, al, alCM, qd, qdd)
        omegas : list
            Stores the angular velocities for each link.
        alpha : list
            Stores the angular accelerations for each link.
        al : list 
            Stores the linear acceleration for each reference system.
        alCM : list
            Stores the linear acceleration of the center of mass of each link.
        qd : list
            Stores the angular velocity of each joint. 
        qdd : list
            Stores the angular acceleration of each joint. 
    '''
    # Initialize empty list for each variable
    omega, alpha, al, alCM, qd, qdd = [], [], [], [], [], []
    
    # Iterate from i = 0 to i = n store the symbolic values for each reference
    # system
    for i in range(n+1): 
        # i = 0 is the non moving frame of the robot (base frame)
        if i == 0:
            omega.append(sp.Matrix([0, 0, 0]))
            alpha.append(sp.Matrix([0, 0, 0]))    

            if n == 2:
                # Add gravitational acceleration for bidimensional case (2D) 
                al.append(sp.Matrix([0, sp.symbols("g"), 0])) 
            else:
                # Add gravitational acceleration for tridimensional case (2D) 
                al.append(sp.Matrix([0, 0, sp.symbols("g")]))

            alCM.append(sp.Matrix([0, 0, 0]))
                    
        else:
            omega.append(sp.Matrix([0, 0, 0]))
            alpha.append(sp.Matrix([0, 0, 0]))
            al.append(sp.Matrix([0, 0, 0]))
            alCM.append(sp.Matrix([0, 0, 0]))
            qd.append(sp.Matrix([0, 0, sp.symbols("\dot{q}_" + str(i))] ))
            qdd.append(sp.Matrix([0, 0, sp.symbols("\ddot{q}_" + str(i))] ))

    return omega, alpha, al, alCM, qd, qdd      