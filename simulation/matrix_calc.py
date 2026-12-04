import numpy as np

class Matrix:
    def __init__(self, dim: tuple):
        self.dim = dim
        self.data = None

    def fill_from_input(self):
        m, n = self.dim
        print(f"Enter the {m}×{n} matrix values row by row:")
        rows = []
        for i in range(m):
            row = [float(x) for x in input(f"Row {i+1}: ").split()]
            while len(row) != n:
                print(f"❌ Enter exactly {n} numbers.")
                row = [float(x) for x in input(f"Row {i+1}: ").split()]
            rows.append(row)
        self.data = np.array(rows)

    def __str__(self):
        return str(self.data)


# ----------------------- OPERATIONS ON MULTIPLE MATRICES -----------------------

def add_all(matrices):
    result = matrices[0].data.copy()
    for M in matrices[1:]:
        if M.data.shape != result.shape:
            print("❌ Cannot add matrices of different dimensions.")
            return None
        result += M.data
    return result


def subtract_all(matrices):
    result = matrices[0].data.copy()
    for M in matrices[1:]:
        if M.data.shape != result.shape:
            print("❌ Cannot subtract matrices of different dimensions.")
            return None
        result -= M.data
    return result


def multiply_all(matrices):
    result = matrices[0].data.copy()
    for M in matrices[1:]:
        if result.shape[1] != M.data.shape[0]:
            print("❌ Cannot multiply (dimension mismatch).")
            return None
        result = result @ M.data
    return result


def transpose_all(matrices):
    return [M.data.T for M in matrices]


def inverse_all(matrices):
    results = []
    for M in matrices:
        if M.data.shape[0] != M.data.shape[1]:
            print("❌ Only square matrices can be inverted.")
            return None
        try:
            results.append(np.linalg.inv(M.data))
        except np.linalg.LinAlgError:
            print("❌ One of the matrices is not invertible.")
            return None
    return results


# -------------------------- MAIN PROGRAM --------------------------

def display_menu():
    print("""
Choose an operation:
1. Add ALL matrices
2. Subtract ALL matrices
3. Multiply ALL matrices
4. Transpose EACH matrix
5. Inverse EACH matrix
6. Quit
""")


# INPUT MATRICES
num_matrices = int(input("How many matrices do you want? "))

dimension = tuple(
    int(d) for d in input("Give the dimension of your matrices (m x n): ").split("x")
)

matrices = []

for i in range(num_matrices):
    print(f"\n--- Matrix {i+1} ---")
    M = Matrix(dimension)
    M.fill_from_input()
    matrices.append(M)

# MENU LOOP
while True:
    display_menu()
    choice = input("Select an operation: ")

    if choice == "6":
        print("Goodbye!")
        break

    # EXECUTE OPERATION
    result = None

    if choice == "1":
        result = add_all(matrices)
    elif choice == "2":
        result = subtract_all(matrices)
    elif choice == "3":
        result = multiply_all(matrices)
    elif choice == "4":
        result = transpose_all(matrices)
    elif choice == "5":
        result = inverse_all(matrices)

    # SHOW RESULT
    if result is not None:
        print("\nResult:")
        if isinstance(result, list):
            for i, r in enumerate(result, start=1):
                print(f"\nMatrix {i}:")
                print(r)
        else:
            print(result)
