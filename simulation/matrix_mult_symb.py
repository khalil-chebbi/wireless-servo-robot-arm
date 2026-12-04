import sympy as sp

def input_matrix(index):
    print(f"\n--- Enter matrix {index+1} ---")
    rows = int(input("Number of rows: "))
    cols = int(input("Number of columns: "))

    print("Enter each row using space-separated symbolic entries.")
    print("Example: a b c   or   L1*cos(th1) L2*sin(th2) 0")

    matrix_entries = []
    for r in range(rows):
        row_input = input(f"Row {r+1}: ").split()
        if len(row_input) != cols:
            raise ValueError("Number of columns does not match input.")
        symbolic_row = [sp.sympify(x) for x in row_input]
        matrix_entries.append(symbolic_row)

    return sp.Matrix(matrix_entries)

def main():
    print("=== Symbolic Matrix Multiplication Tool ===")
    n = int(input("How many matrices do you want to multiply? "))

    if n < 2:
        print("You must multiply at least 2 matrices.")
        return

    matrices = []
    for i in range(n):
        matrices.append(input_matrix(i))

    # Multiply all matrices
    result = matrices[0]
    for i in range(1, n):
        print(f"\nMultiplying matrix {i} ...")
        result = result * matrices[i]

    print("\n=== Final Result ===")
    sp.pprint(result, use_unicode=True)

    print("\n=== Result (Python format) ===")
    print(result)

if __name__ == "__main__":
    main()
