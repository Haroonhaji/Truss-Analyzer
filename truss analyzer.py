import numpy as np

# -----------------------------
# 2D Truss Analyzer
# -----------------------------

def truss_analysis(coords, members, E, A, loads, supports):
    """
    coords   : dict {node: (x, y)} in meters
    members  : list of (node_i, node_j)
    E, A     : Elastic modulus (Pa), Area (m^2)
    loads    : dict {node: (Fx, Fy)} in kN
    supports : dict {node: (ux_fixed, uy_fixed)} -> True/False
    """
    n_nodes = len(coords)
    dof = 2 * n_nodes

    # Convert loads from kN to N internally
    loads_N = {node: (fx * 1000, fy * 1000) for node, (fx, fy) in loads.items()}

    # Global stiffness matrix
    K = np.zeros((dof, dof))

    # Assemble member stiffness
    for (i, j) in members:
        xi, yi = coords[i]
        xj, yj = coords[j]

        L = np.sqrt((xj - xi)**2 + (yj - yi)**2)
        c = (xj - xi) / L
        s = (yj - yi) / L

        k_local = (E * A / L) * np.array([
            [ c*c,  c*s, -c*c, -c*s],
            [ c*s,  s*s, -c*s, -s*s],
            [-c*c, -c*s,  c*c,  c*s],
            [-c*s, -s*s,  c*s,  s*s]
        ])

        # Global DOF indices
        dof_map = [2*i, 2*i+1, 2*j, 2*j+1]

        # Assemble into global K
        for a in range(4):
            for b in range(4):
                K[dof_map[a], dof_map[b]] += k_local[a, b]

    # Load vector in N
    F = np.zeros(dof)
    for node, (fx, fy) in loads_N.items():
        F[2*node] = fx
        F[2*node+1] = fy

    # Apply supports (boundary conditions)
    free_dof = []
    fixed_dof = []
    for node in range(n_nodes):
        ux_fixed, uy_fixed = supports.get(node, (False, False))
        if not ux_fixed:
            free_dof.append(2*node)
        else:
            fixed_dof.append(2*node)
        if not uy_fixed:
            free_dof.append(2*node+1)
        else:
            fixed_dof.append(2*node+1)

    # Partition matrices
    Kff = K[np.ix_(free_dof, free_dof)]
    Ff = F[free_dof]

    # Solve for displacements
    Uf = np.linalg.solve(Kff, Ff)

    # Build full displacement vector
    U = np.zeros(dof)
    U[free_dof] = Uf

    # Reactions in N
    R = K @ U - F

    # Member forces in N
    member_forces = []
    for (i, j) in members:
        xi, yi = coords[i]
        xj, yj = coords[j]
        L = np.sqrt((xj - xi)**2 + (yj - yi)**2)
        c = (xj - xi) / L
        s = (yj - yi) / L
        u_local = np.array([
            U[2*i], U[2*i+1], U[2*j], U[2*j+1]
        ])
        T = (E * A / L) * np.array([-c, -s, c, s]) @ u_local
        member_forces.append(((i, j), T))

    # Convert reaction and member forces back to kN for output
    R_kN = R / 1000
    member_forces_kN = [(m, f / 1000) for m, f in member_forces]

    return U, R_kN, member_forces_kN


# -----------------------------
# User Input Section
# -----------------------------

def get_bool_input(prompt):
    while True:
        val = input(prompt + " (1 for True, 0 for False): ")
        if val in ['0', '1']:
            return bool(int(val))
        print("Invalid input. Please enter 1 or 0. - truss analyzer adv.py:112")

def main():
    print("=== 2D Truss Analyzer === - truss analyzer adv.py:115")

    n_nodes = int(input("Enter the number of nodes: "))
    coords = {}
    for i in range(n_nodes):
        x, y = map(float, input(f"Enter coordinates of node {i} in meters (x y): ").split())
        coords[i] = (x, y)

    n_members = int(input("Enter the number of members: "))
    members = []
    for _ in range(n_members):
        i, j = map(int, input("Enter member node indices (i j): ").split())
        if i not in coords or j not in coords:
            print("Invalid node index. Please enter valid node numbers. - truss analyzer adv.py:128")
            return
        members.append((i, j))

    E = float(input("Enter Elastic Modulus E (Pa): "))
    A = float(input("Enter Cross-sectional Area A (m^2): "))

    n_loads = int(input("Enter the number of loads: "))
    loads = {}
    for _ in range(n_loads):
        node, fx, fy = input("Enter load (node Fx Fy) in kN: ").split()
        node = int(node)
        if node not in coords:
            print("Invalid node index for load. Please enter a valid node number. - truss analyzer adv.py:141")
            return
        loads[node] = (float(fx), float(fy))

    n_supports = int(input("Enter the number of supports: "))
    supports = {}
    for _ in range(n_supports):
        node = int(input("Enter support node index: "))
        if node not in coords:
            print("Invalid node index for support. Please enter a valid node number. - truss analyzer adv.py:150")
            return
        ux = get_bool_input(f"Is x displacement fixed at node {node}?")
        uy = get_bool_input(f"Is y displacement fixed at node {node}?")
        supports[node] = (ux, uy)

    # Run analysis
    try:
        U, R, member_forces = truss_analysis(coords, members, E, A, loads, supports)
    except np.linalg.LinAlgError:
        print("Error: Singular matrix encountered. Please check your supports and boundary conditions. - truss analyzer adv.py:160")
        return

    print("\nNodal Displacements (m): 8 - truss analyzer adv.py:163")
    for i in range(n_nodes):
        print(f"Node {i}: Ux = {U[2*i]:.6e}, Uy = {U[2*i+1]:.6e} - truss analyzer adv.py:165")

    print("\nReactions (kN): - truss analyzer adv.py:167")
    for i in range(n_nodes):
        print(f"Node {i}: Rx = {R[2*i]:.2f}, Ry = {R[2*i+1]:.2f} - truss analyzer adv.py:169")

    print("\nMember Forces (kN): - truss analyzer adv.py:171")
    for m, f in member_forces:
        print(f"Member {m}: Force = {f:.2f} - truss analyzer adv.py:173")

if __name__ == "__main__":
    main()
