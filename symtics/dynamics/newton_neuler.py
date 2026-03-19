""" This module containts the implementation of the Newton Euler
Algorithm to compute the dynamics equation of robot manipulators.

This algorithm implementation is based on the work presented 
in the book Robótics of John Craig.

"""


import sympy as sp



def compute_outward_iterations(Rs, Ps, omega, alpha, al, alCM, qd, qdd, m, I, Pcm):
    '''Function that computes the outward iterations. The result is to get
    the forces and torques for each link.
    
    Parameters 
    ==========
        Rs: list
            Stores the rotation matrices that relate reference frame {i-1}
            with reference frame {i}. 
        Ps: list
            Stores the position vector from {i-1} to {i} reference frame. 
        omega : list
            Stores the angular velocities for each link.
        alpha : list
            Stores the angular accelerations for each link.
        al : list 
            Stores the linear acceleration for each reference frame.
        alCM : list
            Stores the linear acceleration of the center of mass of each link.
        qd : list
            Stores the angular velocity of each joint. 
        qdd : list
            Stores the angular acceleration of each joint. 
        m :  list
            Stores the masses for each link of the robot.
        I: list
            Stores the moment of intertia for each link of the robot.
        Pcm: list
            Stores the position of the center of mass of each link i seen from
            reference frame {i}.
        
    Returns
    =======
    tuple : (F, N)
        F : list
            Stores the forces for each link.
        N : list
            Stores the torque about the center of mass for each link.

    '''    
  

    n = len(Rs)-1

    #Crear los arreglos que contendrán a F y a N
    F = [0]
    N = [0]

    # Initialize force and torques
    for i in range(n):
        F.append(0)
        N.append(0)

    for i in range(0, n):
        print(f"Outward iteration {i}")
        
        # Angular velocities 
        print(f"Computing omega {i + 1}")
        omega[i+1] = sp.simplify(Rs[i].T * omega[i] + qd[i])
        
        # Angular accelerations
        print(f"Computing alpha {i + 1}")
        alpha[i+1]  = sp.simplify(Rs[i].T * alpha[i] + (Rs[i].T*omega[i]).cross(qd[i]) + qdd[i]) 
        
        # Linear acceleration of i-th reference frame. 
        print(f"Computing linear acceleration of link {i + 1}")
        al[i+1] =    sp.simplify(Rs[i].T * ( alpha[i].cross(Ps[i]) + omega[i].cross(omega[i].cross(Ps[i])) + al[i] )) 
        
        # Center of mass kinear acceleration of link i. 
        print(f"Computing center of mass linear acceleration of link {i + 1}")
        alCM[i+1]  = sp.simplify(alpha[i+1].cross(Pcm[i+1]) + omega[i+1].cross(omega[i+1].cross(Pcm[i+1])) + al[i+1])
        
        # Forces at center of mass of link i
        print(f"Computing force at center of mass of link {i + 1}")
        F[i+1] = (m[i+1]*alCM[i+1])

        # Torques en el vínculo i+1
        print(f"Computing the torque around an axis that passes through the center of mass of link {i + 1}")
        N[i+1] = I[i+1]*alpha[i+1] + omega[i+1].cross(I[i+1]*omega[i+1])

    return F, N

def compute_inward_iterations(Rs, Ps, Pcm, F, N):
    '''Function that computes the inward iterations. The output of this function 
    are the torques at each joint.
    
    Parameters 
    ==========
        Rs: list
            Stores the rotation matrices that relate reference frame {i-1}
            with reference frame {i}. 
        Ps: list
            Stores the position vector from {i-1} to {i} reference frame. 
        Pcm: list
            Stores the position of the center of mass of each link i seen from
            reference frame {i}.
        F: list
            Stores the position of the force acting at the center of mass of 
            each link i.
        N: list
            Stores the position of the torque around an axis that passes through 
            the center of mass of each link i.
            

    
    Returns
    =======
    tau : list
        Stores the torques for each joint around an axis that pasess through
        the reference system of link {i}.

    '''    

    n = len(Rs)-1
    f = []
    nt = []
    tau = []

    for i in range(n+1):
            f.append(0)
            nt.append(0)
            tau.append(0)

    f.append(sp.Matrix([0,0,0]))
    nt.append(sp.Matrix([0,0,0]))
  

    for i in range(n,0,-1):
        print(f"Inward iteration {i}")

        print(f"Computing force {i}")
        f[i] = sp.simplify(Rs[i] * f[i+1] + F[i]) 

        print(f"Computing the torque for joint {i}")
        nt[i] = sp.simplify(N[i] + Rs[i]*nt[i+1] + Pcm[i].cross(F[i]) + Ps[i].cross(Rs[i]*f[i+1]))

        print(f"Computing the Z - component of torque for joint {i}")
        tau[i] = nt[i][2]
    
    return tau


def compute_dynamic_model():
     compute_outward_iterations()
     compute_inward_iterations()

if __name__=="__main__":
    compute_dynamic_model()