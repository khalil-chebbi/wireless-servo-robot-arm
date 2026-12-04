# dh_full_product.py
import sympy as sp

# Symbols
l0, l1, l2, l3 = sp.symbols('l0 l1 l2 l3', real=True)
theta1, theta2, theta3, theta4, theta5 = sp.symbols('theta1 theta2 theta3 theta4 theta5', real=True)

def dh_transform(a, alpha, d, theta):
    return sp.Matrix([
        [sp.cos(theta), -sp.sin(theta)*sp.cos(alpha),  sp.sin(theta)*sp.sin(alpha), a*sp.cos(theta)],
        [sp.sin(theta),  sp.cos(theta)*sp.cos(alpha), -sp.cos(theta)*sp.sin(alpha), a*sp.sin(theta)],
        [0,              sp.sin(alpha),                sp.cos(alpha),               d],
        [0,              0,                            0,                           1]
    ])

# DH parameters from your table  // change this to get the parameters you want 
T1 = dh_transform(0, 0, 0, theta1)
T2 = dh_transform(l1, 0 , 0, theta2)
T3 = dh_transform(l2, 0,  0, theta3)
#T4 = dh_transform(0, l3, 0, theta4)
#T5 = dh_transform(l3, 0, 0, theta5)

sp.init_printing(use_unicode=True)

print("T1 =")
sp.pprint(sp.simplify(T1))
print("\nT2 =")
sp.pprint(sp.simplify(T2))
print("\nT3 =")
sp.pprint(sp.simplify(T3))
print("\nT4 =")
#sp.pprint(sp.simplify(T4))
#print("\nT5 =")
#sp.pprint(sp.simplify(T5))

T_full = sp.simplify(T1 * T2 * T3 )#* T4 * T5)
print("\nT0^4 (full transform) =")
sp.pprint(T_full)

# Optional: get LaTeX
latex_Tfull = sp.latex(T_full)
print("\nLaTeX for T0^5:\n", latex_Tfull)
