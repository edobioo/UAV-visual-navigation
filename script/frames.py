import numpy as np
import scipy
import matplotlib.pyplot as plt
import pandas as pd

def draw_frame(origin, basis, labels, color=tuple(["r", "g", "b"])):
    for direction, label, color in zip(basis.T, labels, color):
        ax.quiver(*origin, *direction, color=color, arrow_length_ratio=0.15)
        ax.text(*(origin + 1.08 * direction), label, color=color)

# ENU frame
x_ENU = np.array([1, 0, 0])
y_ENU = np.array([0, 1, 0])
z_ENU = np.array([0, 0, 1])
basis_ENU = np.vstack((x_ENU, y_ENU, z_ENU))
origin_ENU = np.zeros(3)

# Body frame
x_b = np.array([1, 0, 0])
y_b = np.array([0, 1, 0])
z_b = np.array([0, 0, 1])
basis_b = np.vstack((x_b, y_b, z_b))
# Origin wrt ENU frame
origin_b = np.array([15, -3, 45])
# Body frame attitude wrt ENU (DCM from ENU to body)
psi = np.deg2rad(30)
R_ENU_b = np.array([[np.cos(psi), 0, -np.sin(psi)],
                   [0, 1, 0],
                   [np.sin(psi), 0, np.cos(psi)]])

# Camera frame
x_c = np.array([1, 0, 0])
y_c = np.array([0, 1, 0])
z_c = np.array([0, 0, 1])
# Camera mounting point in body frame
origin_c = np.array([0.01, 0, -0.05])
# Mounting matrix (DCM wrt body frame)
# First rotation along y_b (from body to intermediate)
th = np.deg2rad(135)
R_b_int = np.array([[np.cos(th), 0, -np.sin(th)], 
                   [0, 1, 0], 
                   [np.sin(th), 0, np.cos(th)]])
# Second rotation about current z_c (from intermediate to camera)
phi = np.deg2rad(-90)
R_int_c = np.array([[np.cos(phi), np.sin(phi), 0],
                   [-np.sin(phi), np.cos(phi), 0],
                   [0, 0, 1]])
# Overall mounting DCM (R_b_c = R_b_int * R_int_c)
R_b_c = R_int_c @ R_b_int

print("Mounting point in Body Frame:\n", origin_c)
print("Mountiing matrix wrt Body Frame:\n", R_b_c)

print(np.sqrt(2) / 2)

# Apply rotations
# ENU -> body
x_b = R_ENU_b @ x_b
y_b = R_ENU_b @ y_b
z_b = R_ENU_b @ z_b
basis_b = np.vstack((x_b, y_b, z_b))

# body -> camera
x_c = R_b_c @ x_b
y_c = R_b_c @ y_b
z_c = R_b_c @ z_b
basis_c = np.vstack((x_c, y_c, z_c))

# Plot
fig = plt.figure()
ax = fig.add_subplot(projection='3d')

arr_size = 5
draw_frame(np.zeros(3), arr_size * basis_ENU, ("East", "North", "Up"))
draw_frame(origin_b, arr_size * basis_b, ("x_B", "y_B", "z_B"), tuple(["k", "k", "k"]))
draw_frame(origin_b + origin_c, arr_size * basis_c, ("x_C", "y_C", "z_C"), tuple(["m", "m", "m"]))
ax.set(xlabel="East [m]", ylabel="North [m]", zlabel="Up [m]",
       xlim=(-5, 50), ylim=(-5, 50), zlim=(-5, 50))
ax.set_box_aspect((1, 1, 1))
plt.show()